"""Checks for the fusion episodes, the AND rule and the reward. CPU only."""

import unittest

import numpy as np
import torch
from fusion_env import (DT, FEATURES, HISTORY, NOMINAL, STEPS, Camera, Episodes, FusionEnv, Sensors, allowed,
                        observe, rule)

CLEAN = Sensors(curtain_loss=0.0, recall=(1.0, 1.0), false_rate=(0.0, 0.0), distractor=0.0)


def scenario(kind, count=2000, sensors=CLEAN):
    return Episodes("cpu", sensors, 7).make(count, scenario=torch.full((count,), kind))


class FusionTests(unittest.TestCase):
    def test_projection_matches_fit(self):
        from fit_camera import PROFILE, SIZE, project
        import json

        profile = json.loads(PROFILE.read_text())
        points = np.random.default_rng(0).uniform([-.5, -.15, .3], [.4, .06, 1.25], (50, 3))
        expected = project(points, [*profile["rotation_xyz_deg"], profile["k1"]]) / SIZE
        np.testing.assert_allclose(Camera("cpu")(torch.tensor(points, dtype=torch.float32)), expected, atol=1e-4)

    def test_beam_geometry_matches_usd(self):
        from pxr import Usd
        from rack import SCENE

        stage, episodes = Usd.Stage.Open(str(SCENE)), Episodes("cpu")
        points = {n: np.asarray(stage.GetPrimAtPath("/World/Beams/" + n).GetAttribute("points").Get()) for n in ("GLR", "GLV")}
        np.testing.assert_allclose(np.sort(points["GLR"][::2, 2]), np.sort(episodes.beam_z), atol=1e-3)
        np.testing.assert_allclose(points["GLV"][::2, 0], episodes.beam_x, atol=1e-3)

    def test_curtain_evidence_by_scenario(self):
        self.assertGreater(scenario(0)["match"].any(1).float().mean(), .97)
        self.assertLess(scenario(1)["match"].any(1).float().mean(), .03)
        self.assertFalse(scenario(3)["match"].any())
        self.assertFalse(scenario(2)["hand"].any())

    def test_no_evidence_before_it_happens(self):
        data = scenario(0)
        first = torch.where(data["match"].any(1), data["match"].float().argmax(1), STEPS) * DT
        self.assertTrue((first >= data["start"]).all())

    def test_rule(self):
        self.assertGreater((rule(scenario(0), .3) < STEPS).float().mean(), .97)
        for kind in (2, 3):
            self.assertTrue((rule(scenario(kind), 1.0) == STEPS).all())
        self.assertLess((rule(scenario(4), .1) < STEPS).float().mean(), .02)

    def test_environment_outcomes(self):
        env = FusionEnv(512, "cpu", NOMINAL, 3)
        self.assertEqual(env.get_observations()["policy"].shape, (512, HISTORY * FEATURES + 3))
        for _ in range(STEPS - 1):
            _, reward, done, _ = env.step(torch.zeros(512, 1))
            self.assertFalse(done.any() or reward.any())
        good = env.data["should_confirm"].clone()
        _, reward, done, _ = env.step(torch.zeros(512, 1))
        self.assertTrue(done.all())
        torch.testing.assert_close(reward, torch.where(good, -1.0, 1.0))
        # Always asking to confirm ends an episode only where the hard limit permits it.
        for _ in range(STEPS - 1):
            permitted = env.data["allowed"][env.ids, env.episode_length_buf]
            good, delay = env.data["should_confirm"].clone(), env.episode_length_buf * DT - env.data["start"]
            _, reward, done, _ = env.step(torch.full((512, 1), 2.0))
            torch.testing.assert_close(done.bool(), permitted | (env.episode_length_buf == 0) & done.bool())
            expected = torch.where(good, 1 - .2 * delay, -5.0)
            torch.testing.assert_close(reward[permitted], expected[permitted])

    def test_shield(self):
        data = scenario(0, sensors=Sensors(curtain_loss=1.0))
        self.assertFalse((allowed(data) & ~data["healthy"]).any())
        self.assertFalse(allowed(scenario(3)).any())

    def test_observation_has_no_future(self):
        data = scenario(0, 8)
        before = observe(data, torch.full((8,), 20))
        data["features"][:, 21:] = 99
        torch.testing.assert_close(observe(data, torch.full((8,), 20)), before)


if __name__ == "__main__":
    unittest.main()
