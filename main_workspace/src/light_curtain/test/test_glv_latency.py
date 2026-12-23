"""GL-V serial delay on a pseudoterminal, with the real driver node and no hardware."""
import os
import pty
import statistics
import threading
import time
import tty
import unittest

import rclpy
from rclpy.parameter import Parameter

from light_curtain_nodes import glv_esp_driver


def beam_line(first: int) -> bytes:
    beams = ''.join('#' if first <= i < first + 4 else '.' for i in range(40))
    return (f'[BEAM] 01 |{beams}| 40  blocked  4  beams {first + 1}-{first + 4}'
            '  OSSD OFF  rt_us=20000 age_us=300\r\n').encode()


@unittest.skipIf(glv_esp_driver.serial is None, 'pyserial is not installed')
class SerialDelayTest(unittest.TestCase):
    def setUp(self):
        self.master, slave = pty.openpty()
        self.addCleanup(os.close, self.master)
        self.addCleanup(os.close, slave)
        tty.setraw(slave)
        context = rclpy.Context()
        rclpy.init(context=context)
        self.addCleanup(rclpy.try_shutdown, context=context)
        port = Parameter('serial_port', value=os.ttyname(slave))
        original = rclpy.node.Node.__init__

        def isolated(node, name, **kwargs):
            original(node, name, context=context, parameter_overrides=[port], **kwargs)

        rclpy.node.Node.__init__ = isolated
        try:
            self.node = glv_esp_driver.GlvEspDriver()
        finally:
            rclpy.node.Node.__init__ = original
        self.addCleanup(self.node.destroy_node)
        self.addCleanup(self.node.stop)
        self.arrived = threading.Event()
        handle = self.node._handle

        def record(line):
            handle(line)
            self.at = time.monotonic()
            self.arrived.set()

        self.node._handle = record
        time.sleep(0.2)

    def delay_ms(self, *chunks):
        self.arrived.clear()
        for chunk in chunks:
            os.write(self.master, chunk)
            sent = time.monotonic()
            if chunk is not chunks[-1]:
                time.sleep(0.02)
        self.assertTrue(self.arrived.wait(2.0), 'line never reached the parser')
        return (self.at - sent) * 1000

    def test_single_line_is_handled_on_arrival(self):
        delays = []
        for i in range(12):
            time.sleep(0.03 + 0.037 * (i % 5))
            delays.append(self.delay_ms(beam_line(i)))
        print(f'\nGL-V serial delay: median {statistics.median(delays):.1f} ms, max {max(delays):.1f} ms')
        self.assertLess(statistics.median(delays), 50)

    def test_split_line_keeps_its_content(self):
        line = beam_line(7)
        self.delay_ms(line[:30], line[30:])
        self.assertEqual([i for i, b in enumerate(self.node.blocked) if b], [7, 8, 9, 10])


if __name__ == '__main__':
    unittest.main()
