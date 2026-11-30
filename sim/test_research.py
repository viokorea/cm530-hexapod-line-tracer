import unittest
from unittest.mock import patch

import numpy as np
import torch

from asymmetric_gait import PhaseTrial, decode
from navigation import NavigationEnv, PRIVILEGED, SplitCritic, VISIBLE
from track import Track, courses
from train import Gait, TICK


class ResearchTests(unittest.TestCase):
    def test_actor_ignores_privileged_inputs(self):
        policy = SplitCritic(VISIBLE + PRIVILEGED)
        a = torch.zeros((3, VISIBLE + PRIVILEGED))
        b = a.clone()
        b[:, VISIBLE:] = 1
        torch.testing.assert_close(policy.forward_actor(a), policy.forward_actor(b), rtol=0, atol=0)
        self.assertFalse(torch.allclose(policy.forward_critic(a), policy.forward_critic(b)))

    def test_navigation_uses_signed_motion_without_fsm(self):
        world = NavigationEnv()
        world.reset(seed=42)
        with patch.object(world.trial.controller, "decide", side_effect=AssertionError("FSM called")), \
                patch.object(world.trial, "move", wraps=world.trial.move) as motion:
            world.step(np.array([-1, 1], np.float32))
        self.assertEqual(motion.call_args.args[1], (-10, -42))

    def test_phase_profile_respects_hip_limit_and_measures_contacts(self):
        profile = decode(np.ones(30), "e13")
        trial = PhaseTrial(Track(courses()["straight"]), Gait(), 42, profile)
        trial.move(0, (42, 42), cpg=True)
        self.assertLessEqual(float(np.max(np.abs(trial.landed_target[::2]))), 65 * TICK)
        self.assertGreater(trial.samples, 0)
        self.assertGreater(trial.result()["mean_mid_swing_clearance_m"], 0)


if __name__ == "__main__":
    unittest.main()
