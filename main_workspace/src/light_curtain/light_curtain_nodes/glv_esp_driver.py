"""Keyence GL-V driver: reads per-beam status from the ESP8266 IO-Link demo master
(io_link_custom/Demo_Rev3/glv_iolink_operate) over USB serial and publishes
CurtainStatus on gl_v/status.

The ESP prints one line per change and at least once per second:

    [BEAM] 01 |....##..................................| 40  blocked  2  beams 5-6  OSSD OFF

'#' = blocked, '.' = light received. With the ESP's flipped view the line starts
with 40 instead of 01; the order is restored here. ROS index 0 = beam 1 (cable end).
`[OP] STOP ...` lines mean the IO-Link link failed: all beams are published as FAULT.

NON-SAFETY demo data: never use it in place of the GL-V OSSD outputs.
"""
from __future__ import annotations

import math
import re
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles

from light_curtain.msg import AxisTiming, BeamStatus, CurtainStatus

try:
    import serial
except ImportError:  # reported in GlvEspDriver.__init__
    serial = None

BEAM_RE = re.compile(r'\[BEAM\] (\d+) \|([.#]+)\| (\d+).*OSSD (ON|OFF)')
TIMING_RE = re.compile(r'rt_us=(\d+) age_us=(\d+)')


def parse_beam_line(line: str) -> tuple[list[bool], bool] | None:
    """Return (blocked per beam, beam 1 first; OSSD on) or None for other lines."""
    match = BEAM_RE.search(line)
    if not match:
        return None
    blocked = [c == '#' for c in match.group(2)]
    if int(match.group(1)) != 1:
        blocked.reverse()
    return blocked, match.group(4) == 'ON'


class GlvEspDriver(Node):
    def __init__(self) -> None:
        super().__init__('keyence_glv_driver')
        self.declare_parameter(
            'serial_port', '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('beam_count', 40)
        self.declare_parameter('publish_hz', 20.0)
        self.declare_parameter('frame_id', 'gl_v')
        # The ESP repeats an unchanged line once per second.
        self.declare_parameter('stale_timeout_s', 1.5)
        self.declare_parameter('reconnect_delay_s', 1.0)

        self.port = str(self.get_parameter('serial_port').value)
        self.baud = int(self.get_parameter('baud').value)
        self.beam_count = int(self.get_parameter('beam_count').value)
        publish_hz = float(self.get_parameter('publish_hz').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.stale_timeout = float(self.get_parameter('stale_timeout_s').value)
        self.reconnect_delay = float(self.get_parameter('reconnect_delay_s').value)
        if (not self.port or self.baud <= 0 or not 1 <= self.beam_count <= 240
                or not all(math.isfinite(v) and v > 0
                           for v in (publish_hz, self.stale_timeout, self.reconnect_delay))):
            raise ValueError('Invalid serial port, baud, beam count, rate, or timeout')
        if serial is None:
            self.get_logger().fatal('pyserial is missing: pip3 install --user pyserial')
            raise SystemExit(1)

        self.pub = self.create_publisher(
            CurtainStatus, 'gl_v/status', QoSPresetProfiles.SENSOR_DATA.value)
        self.timing_pub = self.create_publisher(AxisTiming, 'gl_v/timing', 10)
        self.lock = threading.Lock()
        self.blocked: list[bool] | None = None
        self.ossd = False
        self.last_line_t = 0.0
        self.line_stamp = None   # ROS time when the newest beam line arrived
        self.fault: str | None = None
        self.running = True
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()
        self.timer = self.create_timer(1.0 / publish_hz, self._tick)
        self.get_logger().info(
            f'Reading GL-V from {self.port} @ {self.baud} ({self.beam_count} beams, {publish_hz} Hz)')

    def _read_loop(self) -> None:
        while self.running:
            try:
                port = serial.Serial(None, self.baud, timeout=0.5)
                port.port = self.port
                port.dtr = port.rts = False
                port.open()
            except (serial.SerialException, OSError) as exc:
                self._set_fault(f'serial open failed: {exc}')
                time.sleep(self.reconnect_delay)
                continue
            self.get_logger().info(f'Serial port {self.port} open')
            buffer = b''
            try:
                while self.running:
                    # Take what has arrived. A fixed size would wait for the timeout
                    # on a single line and delay its timestamp by up to 0.5 s.
                    buffer += port.read(max(1, port.in_waiting))
                    *lines, buffer = buffer.split(b'\n')
                    for raw in lines:
                        self._handle(raw.decode(errors='replace').strip())
                    if len(buffer) > 4096:
                        buffer = b''
            except (serial.SerialException, OSError) as exc:
                self._set_fault(f'serial read failed: {exc}')
            finally:
                port.close()
            time.sleep(self.reconnect_delay)

    def _set_fault(self, reason: str) -> None:
        with self.lock:
            changed = reason != self.fault
            self.fault = reason
        if changed:
            self.get_logger().warn(reason)

    def _handle(self, line: str) -> None:
        parsed = parse_beam_line(line)
        if parsed is not None:
            blocked, ossd = parsed
            if len(blocked) != self.beam_count:
                self._set_fault(f'ESP sent {len(blocked)} beams, expected {self.beam_count}')
                return
            with self.lock:
                changed = (blocked, ossd) != (self.blocked, self.ossd)
                self.blocked, self.ossd = blocked, ossd
                self.last_line_t = time.monotonic()
                self.line_stamp = self.get_clock().now().to_msg()
                recovered = self.fault is not None
                self.fault = None
            if recovered:
                self.get_logger().info('GL-V beam data live')
            if changed:
                self._tick()   # publish a change at once; the timer only repeats it
            timing = TIMING_RE.search(line)
            if timing:         # firmware with latency fields (rt_us, age_us)
                msg = AxisTiming()
                msg.header.stamp = self.line_stamp
                msg.header.frame_id = self.frame_id
                msg.period_ms = int(timing.group(1)) / 1000.0
                msg.read_ms = int(timing.group(2)) / 1000.0
                msg.transport_ms = (len(line) + 2) * 10 * 1000.0 / self.baud   # 8N1 bytes on USB
                self.timing_pub.publish(msg)
        elif '[OP] STOP' in line:
            self._set_fault(f'ESP: {line}')

    def _tick(self) -> None:
        with self.lock:
            blocked, ossd, fault = self.blocked, self.ossd, self.fault
            age = time.monotonic() - self.last_line_t
            line_stamp = self.line_stamp
        msg = CurtainStatus()
        # Stamp = arrival of the beam line (acquisition time + serial latency), not timer time,
        # so the shelf mapper can compare entry times with the GL-R curtain.
        msg.header.stamp = line_stamp or self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.beam_count = self.beam_count
        if blocked is None or fault is not None or age > self.stale_timeout:
            health = BeamStatus.HEALTH_FAULT if fault else BeamStatus.HEALTH_STALE
            msg.beams = [BeamStatus(index=i, blocked=False, health=health)
                         for i in range(self.beam_count)]
            self.pub.publish(msg)
            return
        msg.beams = [BeamStatus(index=i, blocked=b, health=BeamStatus.HEALTH_OK)
                     for i, b in enumerate(blocked)]
        msg.blocked_count = sum(blocked)
        msg.any_blocked = msg.blocked_count > 0
        # GL-V PDin bit 240 "OSSD monitor output" (one value for the unit).
        msg.ossd_a = msg.ossd_b = ossd
        self.pub.publish(msg)

    def stop(self) -> None:
        self.running = False
        self.reader.join(timeout=2.0)


def main(argv: list[str] | None = None) -> None:
    rclpy.init(args=argv)
    node = GlvEspDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
