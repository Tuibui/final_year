import unittest

from light_curtain_nodes.latency_core import LatencyMeter, percentile


class LatencyCoreTest(unittest.TestCase):
    def test_entry_and_exit_delta(self):
        m = LatencyMeter()
        for axis in 'xy':
            m.update(axis, False, 0.0)
        self.assertIsNone(m.update('x', True, 1.000))
        e = m.update('y', True, 1.105)
        self.assertEqual(e.kind, 'entry')
        self.assertAlmostEqual(e.delta_ms, 105.0)
        m.update('x', False, 2.000)
        e = m.update('y', False, 2.090)
        self.assertEqual(e.kind, 'exit')
        self.assertAlmostEqual(e.delta_ms, 90.0)
        self.assertEqual(m.entry.stats()[0], 1)
        self.assertEqual(m.exit.stats()[0], 1)

    def test_y_first_gives_negative(self):
        m = LatencyMeter()
        for axis in 'xy':
            m.update(axis, False, 0.0)
        m.update('y', True, 1.00)
        e = m.update('x', True, 1.02)
        self.assertAlmostEqual(e.delta_ms, -20.0)

    def test_too_far_apart_is_not_matched(self):
        m = LatencyMeter(match_window_s=0.5)
        for axis in 'xy':
            m.update(axis, False, 0.0)
        m.update('x', True, 1.0)
        self.assertIsNone(m.update('y', True, 1.8))
        self.assertEqual(m.entry.stats()[0], 0)

    def test_second_hand_is_not_an_event(self):
        m = LatencyMeter()
        for axis in 'xy':
            m.update(axis, False, 0.0)
        m.update('x', True, 1.0)
        m.update('y', True, 1.1)
        # more beams blocked on both curtains: still "blocked", no new event
        self.assertIsNone(m.update('x', True, 2.0))
        self.assertIsNone(m.update('y', True, 2.1))
        self.assertEqual(m.entry.stats()[0], 1)

    def test_first_sample_sets_state_only(self):
        m = LatencyMeter()
        self.assertIsNone(m.update('x', True, 0.0))
        self.assertIsNone(m.update('y', True, 0.1))
        self.assertEqual(m.entry.stats()[0], 0)

    def test_pipeline_and_percentile(self):
        m = LatencyMeter()
        for _ in range(10):
            m.add_timing('x', 20.0, 3.0, 0.0)
            m.add_timing('y', 25.0, 12.0, 7.0)
        self.assertAlmostEqual(m.pipeline_ms('x'), 13.0)
        self.assertAlmostEqual(m.pipeline_ms('y'), 31.5)
        self.assertAlmostEqual(percentile([1, 2, 3, 4, 5], 0.5), 3)


if __name__ == '__main__':
    unittest.main()
