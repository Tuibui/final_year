"""Map GL-R (X, rows) and GL-V (Y, columns) beams to shelf cells.

Subscribes to two CurtainStatus topics and publishes ShelfHands on shelf/hands
whenever either curtain updates. The default mode enforces one hand per pick.
NON-SAFETY: monitoring data only.
"""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles

from std_msgs.msg import String

from light_curtain.msg import BeamStatus, CurtainStatus, HandCell, PickProgress, PickStatus, PickVisit, ShelfHands
from light_curtain_nodes.pick_core import PickChecker, ReachTracker, cell_name, make_pick_sets, option_name, parse_cells
from light_curtain_nodes.shelf_core import Cell, MapResult, ShelfMapper


def _stamp(msg: CurtainStatus) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class ShelfMapperNode(Node):
    def __init__(self) -> None:
        super().__init__('shelf_mapper')
        p = self.declare_parameter
        p('x_topic', '/gl_r/status')
        p('y_topic', '/gl_v/status')
        p('rows', 5)
        p('cols', 4)
        p('x_beams', 52)
        p('y_beams', 40)
        # Display order as drawn by LightCurtainMonitor: X beam 52 at the top (reverse),
        # Y beam 1 at the left.
        p('x_reverse', True)
        p('y_reverse', False)
        # Optional cell edges in display-order beam units (rows + 1 / cols + 1 values).
        # Empty = equal split over all beams.
        p('x_edges', [0.0])
        p('y_edges', [0.0])
        p('max_hands', 1)
        p('pair_window_s', 0.25)
        p('min_separation_s', 0.06)
        p('max_gap', 1)
        p('min_beams', 1)
        p('initial_y_minus_x_delay_s', 0.0)
        p('stale_timeout_s', 1.5)
        # After one crossed hand leaves, wait this long to be sure the other did not
        # leave too (GL-V exit lag varies about +-60 ms).
        p('exit_separation_s', 0.2)
        # A group covering a cell by at least this many beams makes that cell possible.
        p('min_overlap_beams', 2)

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.x_beams, self.y_beams = int(g('x_beams')), int(g('y_beams'))
        self.x_reverse, self.y_reverse = bool(g('x_reverse')), bool(g('y_reverse'))
        x_edges = [float(v) for v in g('x_edges')]
        y_edges = [float(v) for v in g('y_edges')]
        self.stale = float(g('stale_timeout_s'))
        self.mapper = ShelfMapper(
            rows=int(g('rows')), cols=int(g('cols')), x_beams=self.x_beams, y_beams=self.y_beams,
            x_edges=x_edges if len(x_edges) > 1 else None,
            y_edges=y_edges if len(y_edges) > 1 else None,
            max_hands=int(g('max_hands')), pair_window_s=float(g('pair_window_s')),
            min_separation_s=float(g('min_separation_s')), max_gap=int(g('max_gap')),
            min_beams=int(g('min_beams')), initial_delay_s=float(g('initial_y_minus_x_delay_s')),
            exit_separation_s=float(g('exit_separation_s')),
            min_overlap_beams=int(g('min_overlap_beams')))
        self.last_multiple_hands = False
        self.picks = PickChecker()
        self.reaches = ReachTracker()
        self.pick_sets = make_pick_sets(self.mapper.rows, self.mapper.cols)
        self.command_notice = ''
        self.pick_detail = 'no pick list (publish e.g. "R1C1,R2C3" on /shelf/pick_list)'
        self.pick_pub = self.create_publisher(PickStatus, 'shelf/pick_status', 10)
        self.create_subscription(String, 'shelf/pick_list', self._on_pick_list, 10)
        self.create_timer(0.2, self._publish_picks)
        self.ok = {'x': False, 'y': False}
        self.seen = {'x': 0.0, 'y': 0.0}
        self.last_stamp = {'x': None, 'y': None}
        self.mapping_valid = False
        qos = QoSPresetProfiles.SENSOR_DATA.value
        self.pub = self.create_publisher(ShelfHands, 'shelf/hands', 10)
        self.create_subscription(CurtainStatus, str(g('x_topic')), lambda m: self._on(m, 'x'), qos)
        self.create_subscription(CurtainStatus, str(g('y_topic')), lambda m: self._on(m, 'y'), qos)
        self.create_timer(0.2, self._watchdog)
        self.get_logger().info(
            f"Mapping {g('x_topic')} ({self.x_beams} beams -> {g('rows')} rows) x "
            f"{g('y_topic')} ({self.y_beams} beams -> {g('cols')} cols), max {g('max_hands')} hands")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on(self, msg: CurtainStatus, axis: str) -> None:
        count = self.x_beams if axis == 'x' else self.y_beams
        reverse = self.x_reverse if axis == 'x' else self.y_reverse
        stamp = _stamp(msg)
        if self.last_stamp[axis] is not None and stamp < self.last_stamp[axis]:
            return
        self.last_stamp[axis] = stamp
        healthy = (len(msg.beams) == count
                   and {b.index for b in msg.beams} == set(range(count))
                   and all(b.health == BeamStatus.HEALTH_OK for b in msg.beams))
        self.ok[axis] = healthy
        self.seen[axis] = self._now()
        if healthy:
            blocked = [False] * count
            for b in msg.beams:
                if 0 <= b.index < count:
                    blocked[b.index] = b.blocked
            if reverse:
                blocked.reverse()
            (self.mapper.update_x if axis == 'x' else self.mapper.update_y)(blocked, stamp)
        else:
            (self.mapper.x if axis == 'x' else self.mapper.y).clear()
        # Source timestamps track group appearances; elapsed waits use the
        # current clock, which cannot jump backwards on repeated old samples.
        self._publish(self._now())

    def _on_pick_list(self, msg: String) -> None:
        command = msg.data.strip().upper()
        try:
            if self.reaches.active or self.mapper.x.blobs or self.mapper.y.blobs or self.mapper.multiple_hands:
                raise ValueError('remove all hands before starting or finishing a set')
            if command == 'FINISH':
                if not self.picks.expected:
                    raise ValueError('start a pick set first')
                self.picks.finish()
                report = self.picks.report()
                errors = sum(j.verdict == 'ERROR' for j in report.judged) + self.picks.shortage_finishes
                self.get_logger().info(f'Set {self.picks.set_number:02d} finish: {report.state}, {errors} recorded errors')
            elif command.startswith('SET '):
                number = int(command[4:])
                if not 1 <= number <= len(self.pick_sets):
                    raise ValueError('set number must be 1-10')
                if (self.picks.set_number and not self.picks.finish_requested
                        and self.picks.report().state != 'OK'):
                    raise ValueError('complete the current set or press Finish first')
                self.picks.set_plan(self.pick_sets[number - 1], set_number=number)
                self.pick_detail = f'Set {number:02d} ready'
            else:
                cells = parse_cells(msg.data)
                if any(not (1 <= r <= self.mapper.rows and 1 <= c <= self.mapper.cols) for r, c in cells):
                    raise ValueError('cell outside the shelf')
                self.picks.set_list(cells)
                self.pick_detail = (f'pick list: {", ".join(map(cell_name, cells))}' if cells
                                    else 'no pick list')
        except ValueError as error:
            self.command_notice = f'pick command rejected: {error}'
            self.get_logger().warning(self.command_notice)
        else:
            self.command_notice = ''
            self.get_logger().info(f'pick command: {command or "clear"}')
        self._publish_picks()

    def _publish_picks(self) -> None:
        report = self.picks.report()
        out = PickStatus()
        out.header.stamp = self.get_clock().now().to_msg()
        out.state = report.state
        out.set_number = self.picks.set_number
        out.finish_requested = self.picks.finish_requested
        out.progress = [PickProgress(cell=cell_name(p.requirement.cell), quantity=p.requirement.quantity,
                                     picked=p.picked, per_reach=p.requirement.per_reach,
                                     next_quantity=p.next_quantity, reaches=p.reaches,
                                     reaches_done=p.reaches_done) for p in report.progress]
        out.expected = [cell_name(c) for c in self.picks.order]
        out.done = [cell_name(c) for c in report.done]
        out.wrong = [cell_name(c) for c in report.wrong]
        out.doubt = [cell_name(c) for c in report.doubt]
        out.visits = [PickVisit(visit_id=j.visit.visit_id, verdict=j.verdict, final=j.visit.final,
                                options=[option_name(o) for o in j.visit.options], note=j.note)
                      for j in report.judged[-self.picks.keep:]]
        last = next((j for j in reversed(report.active) if j.verdict == report.state), None)
        if last is None and report.judged and report.judged[-1].verdict == 'OK':
            last = report.judged[-1]
        out.detail = (f'{" or ".join(map(option_name, last.visit.options))}: {last.note}'
                      if last and last.visit.options else last.note if last else self.pick_detail)
        missing = [p for p in report.progress if p.remaining]
        if report.shortage_alert:
            shortage = ', '.join(f'{cell_name(p.requirement.cell)}: {p.remaining}' for p in missing)
            out.detail = f'Shortage (planned pieces remaining): {shortage}'
        elif report.state == 'OK':
            out.detail = 'Set complete'
        elif report.state == 'PICKING' and last is None and report.judged:
            out.detail = 'Continue picking green cells'
        errors = sum(j.verdict == 'ERROR' for j in report.judged) + self.picks.shortage_finishes
        if errors and report.state != 'ERROR':
            out.detail += f' · {errors} recorded error(s)'
        if self.command_notice:
            out.detail = self.command_notice
        if self.mapper.multiple_hands:
            out.state = 'ERROR'
            out.detail = 'Multiple hands detected. Remove all hands before picking again.'
        self.pick_pub.publish(out)

    def _watchdog(self) -> None:
        now = self._now()
        for axis in ('x', 'y'):
            if now - self.seen[axis] > self.stale:
                self.ok[axis] = False
                self.last_stamp[axis] = None
                (self.mapper.x if axis == 'x' else self.mapper.y).clear()
        if not all(self.ok.values()):
            self._publish(now)

    def _beam(self, display: int, count: int, reverse: bool) -> int:
        return (count - display if reverse else display + 1)

    def _cell_msg(self, c: Cell) -> HandCell:
        m = HandCell(hand_id=c.hand_id, row=c.row, col=c.col)
        if c.x is not None:
            a = self._beam(c.x.first, self.x_beams, self.x_reverse)
            b = self._beam(c.x.last, self.x_beams, self.x_reverse)
            m.x_first, m.x_last = min(a, b), max(a, b)
        if c.y is not None:
            a = self._beam(c.y.first, self.y_beams, self.y_reverse)
            b = self._beam(c.y.last, self.y_beams, self.y_reverse)
            m.y_first, m.y_last = min(a, b), max(a, b)
        return m

    def _record_result(self, result: MapResult, valid: bool = True) -> None:
        error_changed = result.multiple_hands != self.last_multiple_hands
        self.last_multiple_hands = result.multiple_hands
        visits = result.visits
        if self.mapper.max_hands == 1:
            options = [o for c in result.hands if c.x is not None and c.y is not None
                       for o in self.mapper.options_of(c.x, c.y)]
            visit = self.reaches.observe(result, bool(self.mapper.x.blobs or self.mapper.y.blobs),
                                         valid, options)
            visits = [visit] if visit is not None else []
        for visit in visits:
            self.picks.add(visit)
            if visit.final and self.picks.expected:
                judgment = next((j for j in self.picks.report().judged
                                 if j.visit.visit_id == visit.visit_id), None)
                if judgment is not None and judgment.verdict == 'ERROR':
                    self.get_logger().warning(f'Set {self.picks.set_number:02d}, reach {visit.visit_id}: {judgment.note}')
        if visits:
            self.command_notice = ''
        if error_changed or (visits and self.picks.expected):
            self._publish_picks()

    def _publish(self, stamp: float) -> None:
        out = ShelfHands()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'shelf'
        if not all(self.ok.values()):
            error = self.mapper.check_multiple_hands(clear_allowed=False)
            self._record_result(error or MapResult(), valid=False)
            if self.mapping_valid:
                visit = self.mapper.reset()
                if visit is not None:
                    self.picks.add(visit)
                    self._publish_picks()
                self.mapping_valid = False
                # Both trackers were cleared, so require a fresh frame from each.
                self.ok = {'x': False, 'y': False}
            bad = [n for n, a in (('GL-R (X)', 'x'), ('GL-V (Y)', 'y')) if not self.ok[a]]
            out.valid = False
            out.multiple_hands = self.mapper.multiple_hands
            out.y_minus_x_delay_s = float(self.mapper.y_minus_x_delay)
            out.detail = error.detail if error is not None else 'unavailable: ' + ', '.join(bad)
            self.pub.publish(out)
            return
        result = self.mapper.resolve(stamp)
        self._record_result(result)
        self.mapping_valid = True
        out.y_minus_x_delay_s = float(self.mapper.y_minus_x_delay)
        out.valid = True
        out.ambiguous = result.ambiguous
        out.multiple_hands = result.multiple_hands
        out.hands = [self._cell_msg(c) for c in result.hands]
        out.hand_count = len(out.hands)
        out.candidates = [self._cell_msg(c) for c in result.candidates]
        out.detail = result.detail
        self.pub.publish(out)


def main(argv: list[str] | None = None) -> None:
    rclpy.init(args=argv)
    node = ShelfMapperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
