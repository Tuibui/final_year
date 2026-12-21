"""Latency measurement between the two light curtains (pure Python, no ROS).

NON-SAFETY demo code. Times are host times in seconds, as stamped by the drivers
when a sample reached the host.

Events: a curtain goes from no beam blocked to some beam blocked (entry), or from
blocked to clear (exit). An X event and a Y event of the same kind within
`match_window_s` are one hand: the difference Y - X is how much later GL-V reports
it than GL-R. Only the first hand in and the last hand out count, so two hands
cannot be mixed up.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field


def percentile(values: list[float], q: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    pos = (len(ordered) - 1) * q
    low = int(pos)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (pos - low)


@dataclass
class Event:
    kind: str          # 'entry' or 'exit'
    x_time: float
    y_time: float

    @property
    def delta_ms(self) -> float:
        return (self.y_time - self.x_time) * 1000.0


@dataclass
class Series:
    values: deque = field(default_factory=lambda: deque(maxlen=500))

    def add(self, value: float) -> None:
        self.values.append(value)

    def stats(self) -> tuple[int, float, float, float, float, float]:
        """count, median, p95, min, max, last."""
        v = list(self.values)
        if not v:
            return 0, 0.0, 0.0, 0.0, 0.0, 0.0
        return len(v), percentile(v, 0.5), percentile(v, 0.95), min(v), max(v), v[-1]


class LatencyMeter:
    def __init__(self, match_window_s: float = 0.5, samples: int = 500) -> None:
        self.match_window = match_window_s
        self.entry = Series(deque(maxlen=samples))
        self.exit = Series(deque(maxlen=samples))
        self.timing = {axis: {k: Series(deque(maxlen=samples)) for k in ('period', 'read', 'transport')}
                       for axis in ('x', 'y')}
        self.blocked = {'x': None, 'y': None}       # last known "any beam blocked"
        self.pending: dict[tuple[str, str], float] = {}   # (axis, kind) -> time, waiting for partner

    def reset(self) -> None:
        self.__init__(self.match_window, self.entry.values.maxlen)

    def add_timing(self, axis: str, period_ms: float, read_ms: float, transport_ms: float) -> None:
        t = self.timing[axis]
        if period_ms > 0:
            t['period'].add(period_ms)
        t['read'].add(read_ms)
        t['transport'].add(transport_ms)

    def update(self, axis: str, any_blocked: bool, stamp: float) -> Event | None:
        """Feed one curtain sample. Returns a matched event, if this sample completed one."""
        before = self.blocked[axis]
        self.blocked[axis] = any_blocked
        if before is None or before == any_blocked:
            return None
        kind = 'entry' if any_blocked else 'exit'
        other = 'y' if axis == 'x' else 'x'
        # Drop partners that are too old to belong to this event.
        self.pending = {k: t for k, t in self.pending.items() if stamp - t <= self.match_window}
        partner = self.pending.pop((other, kind), None)
        if partner is None:
            self.pending[(axis, kind)] = stamp
            return None
        x_time, y_time = (stamp, partner) if axis == 'x' else (partner, stamp)
        event = Event(kind, x_time, y_time)
        (self.entry if kind == 'entry' else self.exit).add(event.delta_ms)
        return event

    def pipeline_ms(self, axis: str) -> float:
        """Host-side latency estimate: on average half a sample period waiting for the
        next sample, plus the read (GL-R) or the sample age and USB transfer (GL-V)."""
        t = self.timing[axis]
        return (t['period'].stats()[1] / 2.0 + t['read'].stats()[1] + t['transport'].stats()[1])
