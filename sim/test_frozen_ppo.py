import tempfile
import unittest
from pathlib import Path

import numpy as np

from frozen_ppo import eligibility, make_env


MODEL = Path(__file__).with_name("cm530-v10-robotis.xml")
CASE = {"case": ("straight", 741, False)}


class FrozenPPOTests(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.TemporaryDirectory()
        self.addCleanup(self.root.cleanup)
        self.models = Path(self.root.name)
        (self.models / "nominal.xml").write_bytes(MODEL.read_bytes())

    def test_navigation_critics_get_identical_actor_inputs_and_actions(self):
        e9 = make_env("e9", self.models, "nominal")
        e15 = make_env("e15", self.models, "nominal")
        x, _ = e9.reset(options=CASE)
        y, _ = e15.reset(options=CASE)
        self.assertGreater(len(y), len(x))
        np.testing.assert_array_equal(x, y[:len(x)])
        action = np.array([.5, -.15], np.float32)
        x, other_reward, *_ = e9.step(action)
        y, reward, *_ = e15.step(action)
        np.testing.assert_array_equal(x, y[:len(x)])
        np.testing.assert_array_equal(e9.trial.env.data.qpos, e15.trial.env.data.qpos)
        self.assertEqual(reward, other_reward)

    def test_residual_hands_control_back_on_reacquisition(self):
        baseline = make_env("v16", self.models, "nominal")
        residual = make_env("residual", self.models, "nominal")
        for env in (baseline, residual):
            env.reset(options=CASE)
            env.trial.readings = np.array([40, 41])
            env.trial.controller.corner_steps = 1
        baseline.step(np.array([0], np.float32))
        residual.step(np.array([1], np.float32))
        np.testing.assert_array_equal(baseline.trial.landed_target, residual.trial.landed_target)
        self.assertEqual(residual.trial.events["follow"], 1)

    def test_promotion_requires_retaining_recovery(self):
        base = [{"condition": "forced-loss", "track": "hairpin", "seed": 741,
                 "outcome": "finished", "finish_seconds": 10., "stop_phase": None,
                 "disturbance_applied": True, "recovery_after_disturbance_half_steps": 3,
                 "max_progress_m": 1., "track_length_m": 1., "mean_lateral_error_m": .015}]
        contender = [{**base[0], "finish_seconds": 9.}]
        self.assertTrue(eligibility(base, contender)["screen_pass"])
        contender[0]["recovery_after_disturbance_half_steps"] = None
        self.assertFalse(eligibility(base, contender)["screen_pass"])


if __name__ == "__main__":
    unittest.main()
