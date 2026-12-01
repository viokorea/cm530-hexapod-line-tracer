"""Check delayed command behavior in the robustness study."""

from pathlib import Path
import unittest

import numpy as np

from robust_study import BoundedTrackEnv, domain_for
from train import MODEL


class RobustStudyTests(unittest.TestCase):
    def test_delay_and_bounds_across_short_calls(self):
        env = BoundedTrackEnv(model_path=Path(MODEL), delay_ms=16)
        env.reset(seed=42)
        env.target_rate[:] = 1000
        target = np.ones(12)
        env._advance(target, 0.008)
        np.testing.assert_allclose(env.data.ctrl, 0)
        env._advance(target, 0.008)
        np.testing.assert_allclose(env.data.ctrl, 0)
        env._advance(target, 0.004)
        np.testing.assert_allclose(env.data.ctrl, env.limit_high)
        env.reset(seed=42)
        self.assertFalse(env.pending)
        np.testing.assert_allclose(env.data.ctrl, 0)

    def test_phase_check_waits_twice_then_stops(self):
        env = BoundedTrackEnv(model_path=Path(MODEL), delay_ms=0, feedback_gate=True)
        env.reset(seed=42)
        env.target_rate[:] = 0
        target = np.zeros(12)
        target[1] = env.limit_low[1]
        before = env.data.time
        self.assertFalse(env._check_phase("lift", 0, target))
        self.assertEqual(env.failed_phase, "lift")
        self.assertEqual(env.feedback_retries, 2)
        self.assertAlmostEqual(env.data.time - before, 0.040)

    def test_stress_reflects_slow_side(self):
        left = domain_for("combined", 311)
        right = domain_for("combined", 310)
        self.assertEqual(left.rates, right.rates[::-1])
        self.assertEqual(left.delay_ms, right.delay_ms)
        self.assertEqual(domain_for("train", 126), domain_for("train", 126))


if __name__ == "__main__":
    unittest.main()
