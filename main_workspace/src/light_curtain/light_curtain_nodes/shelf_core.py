"""Shelf cell mapping for two crossed light curtains, without ROS.

X curtain (GL-R) beams run along the rows, Y curtain (GL-V) beams along the
columns. A hand blocks a group of X beams (its row) and a group of Y beams (its
column). With two hands in different rows and columns there are two X groups and
two Y groups, which fit two real cells or the two "ghost" cells on the other
diagonal. Geometry alone cannot tell them apart.

This module uses time instead: hands rarely enter at exactly the same moment.
Each beam group keeps the time it first appeared, and the X group and Y group
that appeared together belong to the same hand. A pairing, once made, is kept
for as long as both groups exist. Only when two hands enter within
`min_separation_s` of each other, so their order cannot be trusted, is the
result reported as ambiguous with all candidate cells.

Axes have different latencies (GL-R Modbus poll vs GL-V ESP8266 serial). The
order within each axis does not depend on a constant offset, but the check that
paired X and Y entries happened within `pair_window_s` of each other does. The
mapper measures `y_minus_x_delay` from single, unambiguous hand entries and
subtracts it from Y appearance times before that check.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from itertools import product
from statistics import median


@dataclass
class Blob:
    """Contiguous blocked beams in display order (0 = top / left)."""
    first: int
    last: int
    appeared: float = 0.0
    blob_id: int = 0

    @property
    def center(self) -> float:
        return (self.first + self.last) / 2.0


def find_blobs(blocked: list[bool], max_gap: int = 1, min_beams: int = 1) -> list[Blob]:
    """Group blocked beams; gaps of up to `max_gap` clear beams stay in one group."""
    blobs: list[Blob] = []
    start = last = None
    for i, b in enumerate(blocked):
        if not b:
            continue
        if start is not None and i - last - 1 <= max_gap:
            last = i
            continue
        if start is not None and last - start + 1 >= min_beams:
            blobs.append(Blob(start, last))
        start = last = i
    if start is not None and last - start + 1 >= min_beams:
        blobs.append(Blob(start, last))
    return blobs


class AxisTracker:
    """Keeps blob identity and first-appearance time across updates of one axis."""

    def __init__(self, match_distance: float = 3.0) -> None:
        self.match_distance = match_distance
        self.blobs: list[Blob] = []
        self._next_id = 1

    def update(self, found: list[Blob], stamp: float) -> list[Blob]:
        matches = []
        for i, blob in enumerate(found):
            for j, old in enumerate(self.blobs):
                overlap = min(blob.last, old.last) - max(blob.first, old.first) + 1
                distance = abs(old.center - blob.center)
                if overlap >= 0 or distance <= self.match_distance:
                    matches.append((-overlap, distance, i, j))
        used = set()
        for _, _, i, j in sorted(matches):
            blob, old = found[i], self.blobs[j]
            if blob.blob_id == 0 and j not in used:
                blob.blob_id, blob.appeared = old.blob_id, old.appeared
                used.add(j)
        for blob in found:
            if blob.blob_id == 0:
                blob.blob_id, blob.appeared = self._next_id, stamp
                self._next_id += 1
        self.blobs = found
        return found

    def clear(self) -> None:
        self.blobs = []


@dataclass
class Cell:
    hand_id: int
    row: int
    col: int
    x: Blob | None
    y: Blob | None


CellKey = tuple[int, int]   # (row, col), 1-based; 0 = outside the shelf


@dataclass
class Visit:
    """One hand entering the shelf, or two hands crossing that could not be paired.

    `options` holds every set of cells that fits the beams: one set for a single
    hand, two diagonals for a crossing. `final` is False while a crossing may still
    be resolved by the order in which the hands leave. A visit with the same
    `visit_id` replaces the earlier report.
    """
    visit_id: int
    options: list[frozenset[CellKey]]
    final: bool = True
    note: str = ''
    error: str = ''


@dataclass
class Crossing:
    visit_id: int
    xids: list[int]
    yids: list[int]
    cells: dict[tuple[int, int], list[frozenset[CellKey]]]
    prior_options: list[frozenset[CellKey]] = field(default_factory=list)
    gone: dict[tuple[str, int], float] = field(default_factory=dict)

    def diagonal(self, x1: int, y1: int, x2: int, y2: int) -> list[frozenset[CellKey]]:
        return list(dict.fromkeys(a | b for a, b in
                                  product(self.cells[(x1, y1)], self.cells[(x2, y2)])))

    def options(self) -> list[frozenset[CellKey]]:
        (a, b), (c, d) = self.xids, self.yids
        return list(dict.fromkeys(self.diagonal(a, c, b, d) + self.diagonal(a, d, b, c)
                                  + self.prior_options))


@dataclass
class MapResult:
    hands: list[Cell] = field(default_factory=list)
    candidates: list[Cell] = field(default_factory=list)
    ambiguous: bool = False
    detail: str = ''
    visits: list[Visit] = field(default_factory=list)   # new or changed visits this call
    multiple_hands: bool = False


class ShelfMapper:
    def __init__(self, rows: int = 5, cols: int = 5, x_beams: int = 52, y_beams: int = 40,
                 x_edges: list[float] | None = None, y_edges: list[float] | None = None,
                 max_hands: int = 1, pair_window_s: float = 0.25,
                 min_separation_s: float = 0.06, max_gap: int = 1, min_beams: int = 1,
                 initial_delay_s: float = 0.0, exit_separation_s: float = 0.2,
                 min_overlap_beams: int = 2) -> None:
        self.rows, self.cols, self.max_hands = rows, cols, max_hands
        self.x_edges = x_edges or [x_beams * i / rows for i in range(rows + 1)]
        self.y_edges = y_edges or [y_beams * i / cols for i in range(cols + 1)]
        if len(self.x_edges) != rows + 1 or len(self.y_edges) != cols + 1:
            raise ValueError('edges need rows + 1 / cols + 1 values')
        self.pair_window = pair_window_s
        self.min_separation = min_separation_s
        self.max_gap, self.min_beams = max_gap, min_beams
        self.x = AxisTracker()
        self.y = AxisTracker()
        self.pairs: list[tuple[int, int, int]] = []   # (x id, y id, hand id)
        self.multiple_hands = False
        self.shared: set[int] = set()        # hand ids paired by sharing a row/column
        self.freed: dict[tuple[str, int], float] = {}   # group left alone when its partner went
        self._next_hand = 1
        self.exit_separation = exit_separation_s
        self.min_overlap = min_overlap_beams
        self.crossing: Crossing | None = None
        self.pending_single: tuple[Blob, Blob] | None = None
        self.shared_visit: Visit | None = None
        self.visit_of: dict[int, int] = {}          # hand id -> visit id
        self._next_visit = 1
        self.delays: list[float] = []
        self.initial_delay = initial_delay_s
        self.learn_limit = 0.5   # s; larger gaps are separate events, not latency

    # ------------------------------------------------------------ geometry
    @staticmethod
    def _index(edges: list[float], position: float) -> int:
        for i in range(len(edges) - 1):
            if edges[i] <= position < edges[i + 1]:
                return i + 1
        return 0   # outside the shelf

    def row_of(self, blob: Blob | None) -> int:
        return 0 if blob is None else self._index(self.x_edges, blob.center + 0.5)

    def col_of(self, blob: Blob | None) -> int:
        return 0 if blob is None else self._index(self.y_edges, blob.center + 0.5)

    def _spans(self, edges: list[float], blob: Blob) -> list[int]:
        """Every cell index the group covers by at least `min_overlap` beams.

        A hand on a cell boundary, or two hands in neighbouring cells that block one
        continuous group of beams, can be in any of them: all are reported.
        """
        need = min(self.min_overlap, blob.last - blob.first + 1)
        out = []
        for i in range(len(edges) - 1):
            overlap = min(blob.last + 1, edges[i + 1]) - max(blob.first, edges[i])
            if overlap >= need - 1e-9:
                out.append(i + 1)
        center = self._index(edges, blob.center + 0.5)
        return sorted(set(out) | {center})

    def options_of(self, xb: Blob, yb: Blob) -> list[frozenset[CellKey]]:
        """Possible cells of one hand: every row x column its groups cover."""
        return [frozenset({(r, c)}) for r in self._spans(self.x_edges, xb)
                for c in self._spans(self.y_edges, yb)]

    # ------------------------------------------------------------ latency
    @property
    def y_minus_x_delay(self) -> float:
        return median(self.delays) if self.delays else self.initial_delay

    @property
    def jitter(self) -> float:
        """Spread of the measured delay (median absolute deviation), 0 until 5 samples."""
        if len(self.delays) < 5:
            return 0.0
        m = median(self.delays)
        return median(abs(d - m) for d in self.delays)

    @property
    def separation(self) -> float:
        """Minimum gap between two entries whose order can be trusted."""
        return max(self.min_separation, 3.0 * self.jitter)

    def _wait(self, axis: str) -> float:
        """How long a group on one curtain waits for the other curtain."""
        d = self.y_minus_x_delay
        late = max(0.0, d) if axis == 'x' else max(0.0, -d)
        return self.pair_window + late + 3.0 * self.jitter

    def _learn_delay(self, xb: Blob, yb: Blob) -> None:
        dt = yb.appeared - xb.appeared
        if abs(dt) <= self.learn_limit:
            self.delays = (self.delays + [dt])[-25:]

    # ------------------------------------------------------------ updates
    def update_x(self, blocked: list[bool], stamp: float) -> None:
        self.x.update(find_blobs(blocked, self.max_gap, self.min_beams), stamp)

    def update_y(self, blocked: list[bool], stamp: float) -> None:
        self.y.update(find_blobs(blocked, self.max_gap, self.min_beams), stamp)

    def reset(self) -> Visit | None:
        unresolved = None
        if self.crossing is not None:
            unresolved = Visit(self.crossing.visit_id, self.crossing.options(), final=True,
                               note='curtain data lost before the crossing was resolved')
        self.x.clear()
        self.y.clear()
        self.pairs = []
        self.shared = set()
        self.freed = {}
        self.crossing = None
        self.pending_single = None
        self.shared_visit = None
        self.visit_of.clear()
        return unresolved

    def _cell(self, hand_id: int, xb: Blob | None, yb: Blob | None) -> Cell:
        return Cell(hand_id, self.row_of(xb), self.col_of(yb), xb, yb)

    def check_multiple_hands(self, clear_allowed: bool = True) -> MapResult | None:
        # One hand produces one group on each curtain. Either axis alone can
        # reveal multiple groups, even when the other axis is still delayed.
        # Keep the error latched until both curtains are clear.
        if self.max_hands != 1:
            return None
        if len(self.x.blobs) > 1 or len(self.y.blobs) > 1:
            result = MapResult(multiple_hands=True,
                               detail='ERROR: multiple hands detected; remove all hands')
            if not self.multiple_hands:
                vid = self.visit_of.get(self.pairs[0][2]) if self.pairs else None
                if vid is None:
                    vid = self._next_visit
                    self._next_visit = self._next_visit % 1_000_000 + 1
                result.visits.append(Visit(vid, [], error='multiple hands detected'))
                self.pairs.clear()
                self.pending_single = None
                self.freed.clear()
                self.visit_of.clear()
                self.multiple_hands = True
            return result
        if self.multiple_hands:
            if not clear_allowed or self.x.blobs or self.y.blobs:
                return MapResult(multiple_hands=True,
                                 detail='ERROR: multiple hands detected; remove all hands')
            self.multiple_hands = False
            return MapResult(detail='0 hand(s)')
        return None

    def resolve(self, now: float) -> MapResult:
        error = self.check_multiple_hands()
        if error is not None:
            return error
        xs = {b.blob_id: b for b in self.x.blobs}
        ys = {b.blob_id: b for b in self.y.blobs}
        delay = self.y_minus_x_delay

        # Drop pairings whose group vanished. The partner left behind is usually the
        # same hand leaving on the slower curtain: it must not be re-paired at once.
        kept = []
        for x, y, h in self.pairs:
            if x in xs and y in ys:
                kept.append((x, y, h))
                continue
            self.shared.discard(h)
            self.visit_of.pop(h, None)
            if x in xs:
                self.freed[('x', x)] = now
            if y in ys:
                self.freed[('y', y)] = now
        self.pairs = kept
        if self.shared_visit is not None and len(kept) < 2:
            self.shared_visit = None
        self.freed = {k: t for k, t in self.freed.items()
                      if (xs if k[0] == 'x' else ys).get(k[1]) is not None}

        def t_y(b: Blob) -> float:          # Y entry time on the X clock
            return b.appeared - delay

        def together(xb: Blob, yb: Blob) -> bool:
            return abs(xb.appeared - t_y(yb)) <= self.pair_window + 3.0 * self.jitter

        def settled(b: Blob, axis: str) -> bool:
            since = max(b.appeared, self.freed.get((axis, b.blob_id), b.appeared))
            return now - since >= self._wait(axis)

        result = MapResult()

        def new_visit() -> int:
            v = self._next_visit
            self._next_visit = self._next_visit % 1_000_000 + 1
            return v

        def add(xb: Blob, yb: Blob, learn: bool = False, shared: bool = False,
                visit: bool = True) -> None:
            if learn:
                self._learn_delay(xb, yb)
            if visit:
                vid = new_visit()
                self.visit_of[self._next_hand] = vid
                options = self.options_of(xb, yb)
                note = 'shares a row/column with another hand' if shared else ''
                if len(options) > 1:
                    note = ((note + '; ') if note else '') + 'group covers more than one cell'
                result.visits.append(Visit(vid, options, note=note))
            self.pairs.append((xb.blob_id, yb.blob_id, self._next_hand))
            if shared:
                self.shared.add(self._next_hand)
            self.freed.pop(('x', xb.blob_id), None)
            self.freed.pop(('y', yb.blob_id), None)
            self._next_hand = self._next_hand % 255 + 1

        def free() -> tuple[list[Blob], list[Blob]]:
            used_x = {p[0] for p in self.pairs}
            used_y = {p[1] for p in self.pairs}
            return (sorted((b for b in xs.values() if b.blob_id not in used_x), key=lambda b: b.appeared),
                    sorted((b for b in ys.values() if b.blob_id not in used_y), key=lambda b: b.appeared))

        def start_crossing(free_x: list[Blob], free_y: list[Blob],
                           previous: Visit | None = None) -> None:
            self.crossing = Crossing(
                previous.visit_id if previous else new_visit(),
                [b.blob_id for b in free_x], [b.blob_id for b in free_y],
                {(xb.blob_id, yb.blob_id): self.options_of(xb, yb)
                 for xb in free_x for yb in free_y},
                prior_options=previous.options if previous else [])
            result.visits.append(Visit(self.crossing.visit_id, self.crossing.options(), final=False,
                                       note='two hands entered together: wait for one to leave'))
            self._crossing(xs, ys, now, result, add)

        # A single X/Y match is initially provisional. Another group can arrive in
        # the next sample, on either axis. Preserve a short single-hand visit even
        # if the hand clears before the observation window expires.
        if self.pending_single is not None:
            xb, yb = self.pending_single
            new_x = [b for b in xs.values() if b.blob_id != xb.blob_id]
            new_y = [b for b in ys.values() if b.blob_id != yb.blob_id]
            if (new_x or new_y) and (
                    now - max(xb.appeared, yb.appeared) < self.separation
                    or any(b.appeared - xb.appeared < self.separation for b in new_x)
                    or any(b.appeared - yb.appeared < self.separation for b in new_y)):
                self.pending_single = None
            elif xb.blob_id not in xs or yb.blob_id not in ys:
                result.visits.append(Visit(new_visit(), self.options_of(xb, yb)))
                self._learn_delay(xb, yb)
                if xb.blob_id in xs:
                    self.freed[('x', xb.blob_id)] = now
                if yb.blob_id in ys:
                    self.freed[('y', yb.blob_id)] = now
                self.pending_single = None
            elif now - max(xb.appeared, yb.appeared) >= self.separation:
                add(xs[xb.blob_id], ys[yb.blob_id], learn=True)
                self.pending_single = None

        def corrected(h: int, xb: Blob, yb: Blob, before: list | None = None) -> None:
            if h not in self.visit_of:
                return
            if before is None:
                result.visits.append(Visit(self.visit_of[h], self.options_of(xb, yb),
                                           note='corrected: own column/row arrived late'))
            else:
                # Too late to be sure it belongs to this hand: keep both possibilities.
                options = list(dict.fromkeys(before + self.options_of(xb, yb)))
                result.visits.append(Visit(self.visit_of[h], options,
                                           note='a group arrived late after sharing: cannot tell which cell'))

        # Two hands that crossed too close together: wait for them to leave.
        if self.crossing is not None:
            done = self._crossing(xs, ys, now, result, add)
            if not done:
                result.hands = [self._cell(h, xs[x], ys[y]) for x, y, h in self.pairs]
                return result

        # Both initial hands shared one projection. If the other group arrived
        # after the wait, neither hand owns the new group with certainty.
        if self.shared_visit is not None and len(xs) == len(ys) == 2:
            previous = self.shared_visit
            self.shared_visit = None
            self.pairs.clear()
            self.shared.clear()
            self.visit_of.clear()
            start_crossing(list(xs.values()), list(ys.values()), previous)
            return result

        # A hand paired by sharing a row/column with another hand may really have had
        # its own group on the slower curtain, which only arrived now: move it there.
        free_x, free_y = free()
        for i, (x, y, h) in enumerate(list(self.pairs)):
            if h not in self.shared:
                continue
            if free_y and not free_x:
                match = [yb for yb in free_y if together(xs[x], yb)]
                before = None
                if not match and len(free_y) == 1 and len(self.pairs) >= self.max_hands:
                    # Every hand is inside, yet a new column appeared: most likely this
                    # hand's own column, very late. Not certain (the other hand may have moved).
                    match, before = free_y, self.options_of(xs[x], ys[y])
                if len(match) == 1:
                    self.pairs[i] = (x, match[0].blob_id, h)
                    self.shared.discard(h)
                    free_x, free_y = free()
                    corrected(h, xs[x], match[0], before)
            elif free_x and not free_y:
                match = [xb for xb in free_x if together(xb, ys[y])]
                before = None
                if not match and len(free_x) == 1 and len(self.pairs) >= self.max_hands:
                    match, before = free_x, self.options_of(xs[x], ys[y])
                if len(match) == 1:
                    self.pairs[i] = (match[0].blob_id, y, h)
                    self.shared.discard(h)
                    free_x, free_y = free()
                    corrected(h, match[0], ys[y], before)

        room = self.max_hands - len(self.pairs)
        if room > 0 and free_x and free_y:
            if len(free_x) == 1 and len(free_y) == 1:
                xb, yb = free_x[0], free_y[0]
                orphan = ('x', xb.blob_id) in self.freed or ('y', yb.blob_id) in self.freed
                alone = (not self.pairs and not orphan
                         and abs(yb.appeared - xb.appeared) <= self.learn_limit)
                # A hand that moved to a new row or column: the partner was left alone
                # by the same event (raw times, both from one curtain).
                ex = self.freed.get(('x', xb.blob_id), xb.appeared)
                ey = self.freed.get(('y', yb.blob_id), yb.appeared)
                moved = orphan and abs(ex - ey) <= self.pair_window
                if together(xb, yb) or alone or moved:
                    if not self.pairs and not orphan and now - max(xb.appeared, yb.appeared) < self.separation:
                        self.pending_single = (xb, yb)
                        result.detail = 'waiting for possible second hand'
                        result.candidates = [self._cell(0, xb, yb)]
                    else:
                        self.pending_single = None
                        add(xb, yb, learn=alone)
                elif settled(xb, 'x') and settled(yb, 'y'):
                    add(xb, yb)           # same hand, moved to a new row or column
                else:
                    result.detail = 'waiting for the other curtain'
                    result.candidates = [self._cell(0, xb, yb)]
            elif len(free_x) == len(free_y) <= room and self._ordered(free_x, free_y, t_y, together):
                for xb, yb in zip(free_x, free_y):
                    add(xb, yb)
            elif not self.pairs and min(len(free_x), len(free_y)) == 1 \
                    and max(len(free_x), len(free_y)) <= room:
                # A 2x1 or 1x2 snapshot often occurs during a crossing. The missing
                # group may still be in transit, so wait before assuming sharing.
                if all(settled(b, 'x') for b in free_x) and all(settled(b, 'y') for b in free_y):
                    options = [self.options_of(xb, yb) for xb in free_x for yb in free_y]
                    combined = list(dict.fromkeys(frozenset().union(*p) for p in product(*options)))
                    visit = Visit(new_visit(), combined, note='hands share a row/column')
                    result.visits.append(visit)
                    if len(options) == 2:
                        self.shared_visit = visit
                    for xb in free_x:
                        for yb in free_y:
                            add(xb, yb, visit=False)
                else:
                    result.detail = 'waiting for possible second group on the other curtain'
                    result.candidates = [self._cell(0, xb, yb) for xb in free_x for yb in free_y]
            else:
                result.ambiguous = True
                result.detail = (f'{len(free_x)} rows x {len(free_y)} columns entered too close '
                                 f'together to pair (< {self.separation * 1000:.0f} ms)')
                result.candidates = [self._cell(0, xb, yb) for xb in free_x for yb in free_y]
                if len(free_x) == 2 and len(free_y) == 2 and not self.pairs:
                    # Remember the crossing: the order in which the hands leave pairs them.
                    start_crossing(free_x, free_y)
        elif room > 0 and (free_x or free_y):
            # A new group on one curtain only: the other curtain is late, or the hand
            # shares a row/column with another hand.
            axis = 'x' if free_x else 'y'
            lone, other = (free_x, ys) if free_x else (free_y, xs)
            waiting = [b for b in lone if not settled(b, axis)]
            ready = [b for b in lone if b not in waiting and (axis, b.blob_id) not in self.freed]
            if ready and len(other) == 1 and len(ready) <= room:
                (only,) = other.values()
                for b in ready:
                    if free_x:
                        add(b, only, shared=True)
                    else:
                        add(only, b, shared=True)
            elif ready:
                result.ambiguous = len(other) > 1
                result.detail = ('new group shares a row/column with more than one hand'
                                 if result.ambiguous else 'waiting for the other curtain')
                for b in ready:
                    for o in list(other.values()) or [None]:
                        result.candidates.append(
                            self._cell(0, b, o) if free_x else self._cell(0, o, b))
            # A group whose partner just vanished is a hand leaving: not a candidate.
            waiting = [b for b in waiting if (axis, b.blob_id) not in self.freed]
            if waiting:
                result.detail = result.detail or 'waiting for the other curtain'
                for b in waiting:
                    result.candidates.append(
                        self._cell(0, b, None) if free_x else self._cell(0, None, b))
        elif free_x or free_y:
            result.detail = f'more than {self.max_hands} hands'

        for x, y, h in self.pairs:
            xb, yb = xs[x], ys[y]
            shared = any(other != h and (x == ox or y == oy) for ox, oy, other in self.pairs)
            options = self.options_of(xb, yb) if shared else []
            if len(options) > 1:
                result.ambiguous = True
                result.detail = 'hands share a beam group spanning multiple cells'
                result.candidates.extend(Cell(0, r, c, xb, yb)
                                         for option in options for r, c in option)
            else:
                result.hands.append(self._cell(h, xb, yb))
        if not result.detail:
            result.detail = f'{len(result.hands)} hand(s)'
        return result

    def _crossing(self, xs: dict, ys: dict, now: float, result: MapResult, add) -> bool:
        """Follow an unresolved crossing. Returns True once it is finished."""
        c = self.crossing
        for axis, ids, present in (('x', c.xids, xs), ('y', c.yids, ys)):
            for i in ids:
                if i not in present:
                    c.gone.setdefault((axis, i), now)

        def first_out(axis: str, ids: list[int]):
            """The group that left first, None while unknown, False if both left together."""
            out = sorted((c.gone[(axis, i)], i) for i in ids if (axis, i) in c.gone)
            if not out:
                return None
            if len(out) == 2:
                return out[0][1] if out[1][0] - out[0][0] >= self.exit_separation else False
            return out[0][1] if now - out[0][0] >= self.exit_separation else None

        ox, oy = first_out('x', c.xids), first_out('y', c.yids)
        unresolved_exit = ox is False or oy is False
        if unresolved_exit and all(('x', i) in c.gone for i in c.xids) \
                and all(('y', i) in c.gone for i in c.yids):
            result.visits.append(Visit(c.visit_id, c.options(), final=True,
                                       note='both hands left together: cells not resolved'))
            self.crossing = None
            return True
        if unresolved_exit or ox is None or oy is None:
            result.ambiguous = True
            result.detail = 'two hands crossed: waiting for one to leave first'
            result.candidates = [self._cell(0, xs[x], ys[y])
                                 for x in c.xids if x in xs for y in c.yids if y in ys]
            return False
        rx = next(i for i in c.xids if i != ox)
        ry = next(i for i in c.yids if i != oy)
        chosen = list(dict.fromkeys(c.diagonal(ox, oy, rx, ry) + c.prior_options))
        result.visits.append(Visit(c.visit_id, chosen, final=True,
                                   note='resolved by the order the hands left'))
        self.crossing = None
        if rx in xs and ry in ys:   # the hand still inside keeps its cell
            add(xs[rx], ys[ry], visit=False)
        else:
            if rx in xs:
                self.freed[('x', rx)] = now
            if ry in ys:
                self.freed[('y', ry)] = now
        return True

    def _ordered(self, free_x: list[Blob], free_y: list[Blob], t_y, together) -> bool:
        """True when X and Y groups entered in a clear, matching order."""
        tx = [b.appeared for b in free_x]
        ty = [t_y(b) for b in free_y]
        if any(b - a < self.separation for a, b in zip(tx, tx[1:])):
            return False
        if any(b - a < self.separation for a, b in zip(ty, ty[1:])):
            return False
        return all(together(xb, yb) for xb, yb in zip(free_x, free_y))
