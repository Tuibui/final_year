"""Regression checks for the composed USD, without Isaac Sim, ROS or a GPU."""

import unittest

import numpy as np
from human import CYCLE, FRAMES, HUMAN, TRIALS, joints
from human_truth import hits, samples
from pxr import Usd
from rack import SCENE


class OperatorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.stage = Usd.Stage.Open(str(HUMAN))
        cls.rows = list(samples(cls.stage))

    def hold(self, name):
        return next(r for r in self.rows if r["trial"] == name and r["step"] == 43)

    def test_layer_isolation(self):
        self.assertFalse(self.stage.GetPrimAtPath("/World/Hand").IsActive())
        rack = Usd.Stage.Open(str(SCENE))
        self.assertTrue(rack.GetPrimAtPath("/World/Hand").IsActive())
        self.assertEqual(len(self.rows), FRAMES)

    def test_finite_ray(self):
        # A ray ending before the sphere must not count as a hit.
        segments = [[[0, 0, -3], [0, 0, -2]], [[0, 0, -3], [0, 0, 2]], [[2, 0, -3], [2, 0, 2]]]
        self.assertEqual(hits(segments, np.eye(4)[None]).tolist(), [False, True, False])

    def test_motion_and_clearance(self):
        poses = np.array([[joints(i, side) for side in range(2)] for i in range(FRAMES + 1)])
        np.testing.assert_allclose(poses[0], poses[-1])
        self.assertLess(np.linalg.norm(np.diff(poses, axis=0), axis=-1).max(), 0.05)
        # Sample both upper and lower arm centrelines. This is a clearance
        # regression check, not a general mesh collision detector.
        t = np.linspace(0, 1, 24)[None, None, :, None]
        points = np.concatenate(
            [poses[:, :, i, None] * (1 - t) + poses[:, :, i + 1, None] * t for i in (0, 1)], axis=2
        )
        delta = points[:, 0, :, None] - points[:, 1, None, :]
        self.assertGreater(np.linalg.norm(delta, axis=-1).min(), 0.115)

    def test_trials_and_raw_masks(self):
        for index, (name, left, right) in enumerate(TRIALS):
            rows = self.rows[index * CYCLE : (index + 1) * CYCLE]
            self.assertEqual(rows[0]["hands_breaking_beams"], 0)
            self.assertEqual(rows[-1]["hands_breaking_beams"], 0)
            hold = self.hold(name)
            self.assertEqual(hold["hands_breaking_beams"], sum(bool(t) for t in (left, right)))
            for axis, count in (("gl_r", 52), ("gl_v", 40)):
                for row in rows:
                    union = row[axis + "_bits"]
                    self.assertEqual(len(union), count)
                    self.assertEqual(
                        int(union, 2), int(row["left_" + axis], 2) | int(row["right_" + axis], 2)
                    )
        same, cross = self.hold("simultaneous"), self.hold("crossed")
        self.assertNotEqual(same["left_gl_v"], cross["left_gl_v"])
        for axis in ("gl_r_bits", "gl_v_bits"):
            self.assertEqual(same[axis], cross[axis])
        self.assertEqual(self.hold("same_row")["left_gl_r"], self.hold("same_row")["right_gl_r"])
        overlap = self.hold("occlusion")
        self.assertEqual(overlap["left_gl_v"], overlap["right_gl_v"])
        self.assertTrue(overlap["right_palm_occluded_by_glove"])
        self.assertFalse(overlap["left_palm_occluded_by_glove"])
        staggered = [r for r in self.rows if r["trial"] == "staggered"]
        starts = [
            next(r["step"] for r in staggered if "1" in r[key]) for key in ("left_gl_v", "right_gl_v")
        ]
        self.assertEqual(starts[1] - starts[0], 9)


if __name__ == "__main__":
    unittest.main()
