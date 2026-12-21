"""latency_probe: measure how much later GL-V reports a hand than GL-R. NON-SAFETY.

Subscribes /gl_r/status, /gl_v/status and the drivers' /gl_r/timing, /gl_v/timing.
Publishes light_curtain/msg/LatencyStats on /latency/stats (2 Hz) and writes CSV:

  <log_dir>/latency_<time>_events.csv   one row per matched hand entry/exit
  <log_dir>/latency_<time>_timing.csv   one row per driver timing sample

Publish std_msgs/Empty on /latency/reset to clear the statistics and start new files.
"""
from __future__ import annotations

import csv
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from std_msgs.msg import Empty

from light_curtain.msg import AxisTiming, CurtainStatus, LatencyStats

from .latency_core import LatencyMeter


def stamp_s(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class LatencyProbe(Node):
    def __init__(self) -> None:
        super().__init__('latency_probe')
        self.declare_parameter('x_topic', '/gl_r/status')
        self.declare_parameter('y_topic', '/gl_v/status')
        self.declare_parameter('x_timing_topic', '/gl_r/timing')
        self.declare_parameter('y_timing_topic', '/gl_v/timing')
        self.declare_parameter('match_window_s', 0.5)
        self.declare_parameter('samples', 500)
        self.declare_parameter('log_dir', os.path.expanduser('~/kosen/runtime/light_curtain/latency'))
        self.declare_parameter('log_timing', True)
        p = lambda n: self.get_parameter(n).value   # noqa: E731

        self.meter = LatencyMeter(p('match_window_s'), p('samples'))
        self.log_dir = p('log_dir')
        self.log_timing = p('log_timing')
        self.events_file = self.timing_file = None
        self.events_csv = self.timing_csv = None
        self._open_logs()

        sensor = QoSPresetProfiles.SENSOR_DATA.value
        self.create_subscription(CurtainStatus, p('x_topic'), lambda m: self._status('x', m), sensor)
        self.create_subscription(CurtainStatus, p('y_topic'), lambda m: self._status('y', m), sensor)
        self.create_subscription(AxisTiming, p('x_timing_topic'), lambda m: self._timing('x', m), 10)
        self.create_subscription(AxisTiming, p('y_timing_topic'), lambda m: self._timing('y', m), 10)
        self.create_subscription(Empty, '/latency/reset', self._reset, 10)
        self.pub = self.create_publisher(LatencyStats, 'latency/stats', 10)
        self.last_event = ''
        self.create_timer(0.5, self._publish)
        self.get_logger().info(f'Measuring {p("x_topic")} vs {p("y_topic")}, CSV in {self.log_dir}')

    # ------------------------------------------------------------------ logs
    def _open_logs(self) -> None:
        for f in (self.events_file, self.timing_file):
            if f:
                f.close()
        os.makedirs(self.log_dir, exist_ok=True)
        tag = time.strftime('%Y%m%d_%H%M%S')
        self.events_path = os.path.join(self.log_dir, f'latency_{tag}_events.csv')
        self.events_file = open(self.events_path, 'w', newline='')
        self.events_csv = csv.writer(self.events_file)
        self.events_csv.writerow(['kind', 'x_time_s', 'y_time_s', 'y_minus_x_ms'])
        self.events_file.flush()
        self.timing_file = self.timing_csv = None
        if self.log_timing:
            self.timing_file = open(os.path.join(self.log_dir, f'latency_{tag}_timing.csv'), 'w', newline='')
            self.timing_csv = csv.writer(self.timing_file)
            self.timing_csv.writerow(['axis', 'host_time_s', 'period_ms', 'read_ms', 'transport_ms'])

    def destroy_node(self) -> None:
        for f in (self.events_file, self.timing_file):
            if f:
                f.close()
        super().destroy_node()

    # ------------------------------------------------------------- callbacks
    def _status(self, axis: str, msg: CurtainStatus) -> None:
        if any(b.health != 0 for b in msg.beams):   # only count fully healthy samples
            return
        event = self.meter.update(axis, msg.blocked_count > 0, stamp_s(msg))
        if event:
            self.events_csv.writerow([event.kind, f'{event.x_time:.6f}', f'{event.y_time:.6f}',
                                      f'{event.delta_ms:.2f}'])
            self.events_file.flush()
            self.last_event = f'last {event.kind}: GL-V {event.delta_ms:+.0f} ms vs GL-R'

    def _timing(self, axis: str, msg: AxisTiming) -> None:
        self.meter.add_timing(axis, msg.period_ms, msg.read_ms, msg.transport_ms)
        if self.timing_csv:
            self.timing_csv.writerow([axis, f'{stamp_s(msg):.6f}', f'{msg.period_ms:.2f}',
                                      f'{msg.read_ms:.2f}', f'{msg.transport_ms:.2f}'])

    def _reset(self, _msg: Empty) -> None:
        self.meter.reset()
        self.last_event = 'reset'
        self._open_logs()
        self.get_logger().info(f'Statistics reset, new CSV {self.events_path}')

    def _publish(self) -> None:
        m = self.meter
        out = LatencyStats()
        out.header.stamp = self.get_clock().now().to_msg()
        (out.entry_count, out.entry_median_ms, out.entry_p95_ms, out.entry_min_ms,
         out.entry_max_ms, out.entry_last_ms) = m.entry.stats()
        (out.exit_count, out.exit_median_ms, out.exit_p95_ms, out.exit_min_ms,
         out.exit_max_ms, out.exit_last_ms) = m.exit.stats()
        for axis in ('x', 'y'):
            t = m.timing[axis]
            period, read = t['period'].stats(), t['read'].stats()
            setattr(out, f'{axis}_period_ms', period[1])
            setattr(out, f'{axis}_period_p95_ms', period[2])
            setattr(out, f'{axis}_read_ms', read[1])
            setattr(out, f'{axis}_read_p95_ms', read[2])
            setattr(out, f'{axis}_pipeline_ms', m.pipeline_ms(axis))
        out.y_transport_ms = m.timing['y']['transport'].stats()[1]
        out.csv_path = self.events_path
        out.detail = self.last_event or 'waiting: put one hand in and take it out'
        if self.timing_file:
            self.timing_file.flush()
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = LatencyProbe()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
