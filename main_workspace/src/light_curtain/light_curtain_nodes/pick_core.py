"""Pick verification and quantity instructions for the shelf. NON-SAFETY."""
from __future__ import annotations

import random
import re
from collections.abc import Callable
from dataclasses import dataclass
from time import monotonic

from .shelf_core import CellKey, MapResult, Visit

OK, ERROR, VERIFY, IDLE, PICKING = 'OK', 'ERROR', 'VERIFY', 'IDLE', 'PICKING'
_CELL = re.compile(r'^R(\d+)C(\d+)$')


def cell_name(cell: CellKey) -> str:
    row, col = cell
    return f'R{row}C{col}' if row and col else f'R{row or "?"}C{col or "?"}(outside)'


def option_name(option: frozenset[CellKey]) -> str:
    return '+'.join(cell_name(c) for c in sorted(option))


def parse_cells(text: str) -> list[CellKey]:
    """'R1C1, R1C3 R2C3' -> [(1, 1), (1, 3), (2, 3)]."""
    cells = []
    for token in re.split(r'[\s,;]+', text.strip().upper()):
        if not token:
            continue
        m = _CELL.match(token)
        if not m:
            raise ValueError(f'bad cell name {token!r} (use R1C1)')
        cells.append((int(m.group(1)), int(m.group(2))))
    return cells


@dataclass(frozen=True)
class Requirement:
    cell: CellKey
    quantity: int
    per_reach: int

    def __post_init__(self) -> None:
        if not 1 <= self.per_reach <= self.quantity:
            raise ValueError('quantity and pieces per reach must be positive')


def make_pick_sets(rows: int, cols: int, seed: int = 20261218) -> list[list[Requirement]]:
    """Ten random sets with 2–3 multi-piece cells and single-piece remaining cells."""
    rng = random.Random(seed)
    cells = [(r, c) for r in range(1, rows + 1) for c in range(1, cols + 1)]
    rng.shuffle(cells)
    split = max(1, len(cells) // 2)
    large, small = cells[:split], cells[split:]
    sets = []
    for _ in range(10):
        selected = [rng.choice(large)]
        if small:
            selected.append(rng.choice(small))
        count = rng.randint(min(3, len(cells)), min(5, len(cells)))
        selected += rng.sample([c for c in cells if c not in selected], count - len(selected))
        # The first two cells exercise both part sizes. Optionally include one
        # additional multi-piece cell, keeping at least one single-piece cell
        # when the shelf has room.
        multi_count = rng.randint(min(2, count), min(3, max(2, count - 1), count))
        multi = set(selected[:multi_count])
        quantities = {c: rng.randint(2, 4 if c in large else 5) if c in multi else 1
                      for c in selected}
        sets.append([Requirement(c, quantities[c], 1 if c in large else quantities[c])
                     for c in sorted(selected)])
    return sets


@dataclass(frozen=True)
class Progress:
    requirement: Requirement
    picked: int

    @property
    def remaining(self) -> int:
        return self.requirement.quantity - self.picked

    @property
    def next_quantity(self) -> int:
        return min(self.remaining, self.requirement.per_reach)

    @property
    def reaches(self) -> int:
        q = self.requirement.per_reach
        return (self.requirement.quantity + q - 1) // q

    @property
    def reaches_done(self) -> int:
        q = self.requirement.per_reach
        return (self.picked + q - 1) // q


@dataclass
class Judged:
    visit: Visit
    verdict: str
    note: str


@dataclass
class PickReport:
    state: str
    judged: list[Judged]
    done: list[CellKey]
    wrong: list[CellKey]
    doubt: list[CellKey]
    progress: list[Progress]
    active: list[Judged]
    shortage_alert: bool


class ReachTracker:
    """One visit from the first blocked axis until both healthy curtains clear.

    A held hand, even if its beam group moves, cannot earn multiple picks.
    Temporary sensor loss or a second hand invalidates the entire reach.
    """

    def __init__(self) -> None:
        self.active: Visit | None = None
        self._next_id = 1

    def observe(self, result: MapResult, blocked: bool, valid: bool,
                live_options: list[frozenset[CellKey]] | None = None) -> Visit | None:
        previous = self.active
        if previous is None:
            if not (blocked or result.visits or result.multiple_hands):
                return None
            previous = Visit(self._next_id, [], final=False)
            self._next_id = self._next_id % 1_000_000 + 1

        options = list(previous.options)
        error = previous.error
        for visit in result.visits:
            if len(options) == len(visit.options) == 1 and options != visit.options:
                error = error or 'hand entered more than one cell in a single reach'
            options.extend(o for o in visit.options if o not in options)
            error = error or visit.error
        if live_options:
            if len(options) == len(live_options) == 1 and options != live_options:
                error = error or 'hand entered more than one cell in a single reach'
            options.extend(o for o in live_options if o not in options)
        if result.multiple_hands:
            error = 'multiple hands detected'
        elif not valid:
            error = error or 'curtain data lost during reach'
        if len(options) > 1 and all(len(o) == 1 for o in options):
            # Keep every observed possible cell. No quantity is credited when the
            # entry spans a boundary or moves into another cell before withdrawal.
            note = 'reach covers multiple possible cells'
        else:
            note = ''
        final = valid and not blocked and not result.multiple_hands
        if final and not options and not error:
            error = 'reach ended without a confirmed cell'
        current = Visit(previous.visit_id, options, final=final, note=note, error=error)
        changed = current != self.active
        self.active = None if final else current
        return current if changed else None


class PickChecker:
    def __init__(self, keep: int = 30, alert_seconds: float = 1.0,
                 clock: Callable[[], float] = monotonic) -> None:
        self.expected: set[CellKey] = set()
        self.order: list[CellKey] = []
        self.requirements: dict[CellKey, Requirement] = {}
        self.visits: dict[int, Visit] = {}
        self.updated_at: dict[int, float] = {}
        self.keep = keep
        self.alert_seconds = alert_seconds
        self.clock = clock
        self.set_number = 0
        self.finish_requested = False
        self.finished_at: float | None = None
        self.shortage_finishes = 0

    def set_list(self, cells: list[CellKey]) -> None:
        self.set_plan([Requirement(c, 1, 1) for c in dict.fromkeys(cells)])

    def set_plan(self, requirements: list[Requirement], set_number: int = 0) -> None:
        """Start a new set, clearing the previous set's counts and errors."""
        by_cell = {r.cell: r for r in requirements}
        if len(by_cell) != len(requirements):
            raise ValueError('duplicate cell in pick set')
        self.requirements = by_cell
        self.order = list(self.requirements)
        self.expected = set(self.order)
        self.visits = {}
        self.updated_at = {}
        self.set_number = set_number
        self.finish_requested = False
        self.finished_at = None
        self.shortage_finishes = 0

    def add(self, visit: Visit) -> None:
        if self.expected and self.visits.get(visit.visit_id) != visit:
            # Keep complete history and quantities. The alert for a completed
            # erroneous reach expires independently of its recorded verdict.
            self.visits[visit.visit_id] = visit
            self.updated_at[visit.visit_id] = self.clock()

    def finish(self) -> None:
        self.finish_requested = True
        self.finished_at = self.clock()
        if any(p.remaining for p in self.report().progress):
            self.shortage_finishes += 1

    def judge(self, visit: Visit, remaining: dict[CellKey, int] | None = None) -> Judged:
        if visit.error:
            return Judged(visit, ERROR, visit.error)
        if not visit.options:
            return Judged(visit, VERIFY if visit.final else PICKING, 'waiting for a confirmed cell')
        if remaining is None:
            remaining = {c: r.quantity for c, r in self.requirements.items()}
        available = {c for c, qty in remaining.items() if qty > 0}
        inside = [opt <= available for opt in visit.options]
        if len(visit.options) == 1:
            option = visit.options[0]
            outside = option - self.expected
            completed = (option & self.expected) - available
            if outside:
                return Judged(visit, ERROR, 'wrong cell: ' + ', '.join(map(cell_name, sorted(outside))))
            if completed:
                return Judged(visit, ERROR, 'extra reach to completed cell: ' + ', '.join(map(cell_name, sorted(completed))))
            if not visit.final:
                return Judged(visit, PICKING, 'withdraw hand to complete this reach')
            credited = sum(min(self.requirements[c].per_reach, remaining[c]) for c in option)
            return Judged(visit, OK, f'planned pieces credited: {credited}')
        if not any(inside):
            return Judged(visit, ERROR, 'every possibility includes a wrong or completed cell')
        return Judged(visit, VERIFY, visit.note or 'cell is uncertain; no quantity credited')

    def report(self) -> PickReport:
        now = self.clock()
        remaining = {c: req.quantity for c, req in self.requirements.items()}
        judged, wrong, doubt = [], set(), set()
        active = []
        for visit in self.visits.values():
            verdict = self.judge(visit, remaining)
            judged.append(verdict)
            visible = not visit.final or now - self.updated_at[visit.visit_id] < self.alert_seconds
            if visible and verdict.verdict != OK:
                active.append(verdict)
            if len(visit.options) == 1:
                option = visit.options[0]
                if verdict.verdict == ERROR and visible:
                    wrong.update(c for c in option if c not in remaining or remaining[c] == 0)
                elif verdict.verdict == OK and visit.final:
                    for c in option:
                        remaining[c] -= min(remaining[c], self.requirements[c].per_reach)
            elif len(visit.options) > 1 and visible:
                doubt.update(c for o in visit.options for c in o)
        progress = [Progress(self.requirements[c], self.requirements[c].quantity - remaining[c])
                    for c in self.order]
        done = [c for c in self.order if remaining[c] == 0]
        verdicts = {j.verdict for j in active}
        shortage_alert = (self.finished_at is not None and now - self.finished_at < self.alert_seconds
                          and any(remaining.values()))
        if not self.expected:
            state = IDLE
        elif ERROR in verdicts or shortage_alert:
            state = ERROR
        elif VERIFY in verdicts:
            state = VERIFY
        elif PICKING in verdicts:
            state = PICKING
        elif all(qty == 0 for qty in remaining.values()):
            state = OK
        else:
            state = PICKING
        return PickReport(state, judged, sorted(done), sorted(wrong), sorted(doubt), progress,
                          active, shortage_alert)

    def status(self) -> tuple[str, list[Judged], list[CellKey], list[CellKey], list[CellKey]]:
        report = self.report()
        return report.state, report.judged, report.done, report.wrong, report.doubt
