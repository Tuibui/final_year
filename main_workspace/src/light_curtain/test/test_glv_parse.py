"""Validate GL-V ESP line parsing without a ROS node or serial port."""

import unittest

from light_curtain_nodes.glv_esp_driver import parse_beam_line

CLEAR = '[BEAM] 01 |........................................| 40  blocked  0  OSSD ON '
BLOCKED = '[BEAM] 01 |...........#..........#.................| 40  blocked  2  beams 12-23  OSSD OFF'
FLIPPED = '[BEAM] 40 |#.......................................| 01  blocked  1  beams 40-40  OSSD OFF'


class ParseTest(unittest.TestCase):
    def test_clear(self):
        blocked, ossd = parse_beam_line(CLEAR)
        self.assertEqual(len(blocked), 40)
        self.assertFalse(any(blocked))
        self.assertTrue(ossd)

    def test_blocked_positions(self):
        blocked, ossd = parse_beam_line(BLOCKED)
        self.assertEqual([i + 1 for i, b in enumerate(blocked) if b], [12, 23])
        self.assertFalse(ossd)

    def test_flipped_view_restores_beam_order(self):
        blocked, _ = parse_beam_line(FLIPPED)
        self.assertTrue(blocked[39])
        self.assertEqual(sum(blocked), 1)

    def test_other_lines_ignored(self):
        self.assertIsNone(parse_beam_line('[OP] STOP at STARTUP: no answer (-1)'))
        self.assertIsNone(parse_beam_line('garbage [BEAM] 01 |..'))


if __name__ == '__main__':
    unittest.main()
