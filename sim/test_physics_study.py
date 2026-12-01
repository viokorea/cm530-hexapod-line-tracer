import tempfile
import unittest
from pathlib import Path

import mujoco
import numpy as np

from physics_study import InstrumentedEnv, Physics, candidate, contact_rows
from robust_study import BoundedTrackEnv
from train import Gait, MODEL


class NonInstrumentedEnv(InstrumentedEnv):
    _half_cycle = BoundedTrackEnv._half_cycle


class PhysicsStudyTests(unittest.TestCase):
    def test_explicit_contact_pair_changes_effective_coefficient_and_dimension(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "model.xml"
            path.write_text(candidate(MODEL, Physics(sliding=0.12, dim=4)), encoding="utf-8")
            env = InstrumentedEnv(Physics(), model_path=path, gate=False)
            env.reset(seed=531)
            mujoco.mj_forward(env.model, env.data)
            feet = [r for r in contact_rows(env) if r["foot"]]
            self.assertTrue(feet)
            for row in feet:
                self.assertEqual(row["dim"], 4)
                self.assertAlmostEqual(row["friction"][0], 0.12)

    def test_phase_sampler_does_not_change_integration(self):
        for gate in (False, True):
            env = InstrumentedEnv(Physics(delay_ms=24), model_path=MODEL, gate=gate)
            reference = NonInstrumentedEnv(Physics(delay_ms=24), model_path=MODEL, gate=gate)
            for variant in (env, reference):
                variant.reset(seed=531)
                variant._half_cycle(0, np.full(6, 30), Gait(), None, sample_wait=0)
            self.assertTrue(env.phase_rows)
            np.testing.assert_array_equal(env.data.qpos, reference.data.qpos)
            self.assertEqual(env.data.time, reference.data.time)
            self.assertEqual(env.failed_phase, reference.failed_phase)


if __name__ == "__main__":
    unittest.main()
