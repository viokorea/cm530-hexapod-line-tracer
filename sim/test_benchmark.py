import unittest
from dataclasses import replace
from unittest.mock import patch

import numpy as np

from benchmark import FINISH_HALF_WIDTH, Trial
from controller import DARK, WHITE, LineController, SweepHint, filtered_darkness
from fit_servo import fit, synthetic
from track import Track, courses
from train import Gait


class TrackTests(unittest.TestCase):
    def test_return_lane_does_not_skip_a_segment(self):
        track = Track([(0, 0), (1, 0), (1, 0.2), (0, 0.2)])
        position = np.array([0.1, 0.2])
        self.assertAlmostEqual(track.darkness_distance(position)[0], 0)
        segment, progress, error = track.progress(position, 0)
        self.assertEqual(segment, 0)
        self.assertAlmostEqual(progress, 0.1)
        self.assertAlmostEqual(error, 0.2)

    def test_gate_requires_forward_crossing_on_the_final_segment(self):
        track = Track(courses()["corner"])
        before = np.array([0.80, 0.82])
        after = np.array([0.80, 0.88])
        self.assertTrue(track.crossed_finish(before, after, 1, FINISH_HALF_WIDTH))
        self.assertFalse(track.crossed_finish(before, after, 0, FINISH_HALF_WIDTH))
        self.assertFalse(track.crossed_finish(after, before, 1, FINISH_HALF_WIDTH))
        self.assertFalse(track.crossed_finish(before + [0.10, 0], after + [0.10, 0], 1, FINISH_HALF_WIDTH))
        self.assertAlmostEqual(track.darkness_distance(after)[0], 0)


class ControllerTests(unittest.TestCase):
    def test_filter_and_sweep_hint_use_left_iv_right_i(self):
        right_edge = np.array([WHITE[0], DARK[1]])
        samples = [right_edge] * 6 + [np.array([0, 1023])]
        np.testing.assert_array_equal(filtered_darkness(samples), [0, 100])
        hint = SweepHint()
        for _ in range(7):
            hint.observe(right_edge)
        self.assertEqual(hint.direction, 0)
        hint.observe(right_edge)
        self.assertEqual(hint.direction, 1)

    def test_corner_repeats_and_recovery_uses_previous_direction(self):
        controller = LineController(30)
        self.assertEqual(controller.decide(0, 75), ("follow", (36, 12)))
        self.assertEqual(controller.decide(0, 75), ("corner", (56, -56)))
        for state in ["backtrack"] * 2 + ["search_pivot"] * 3 + ["search_arc"] * 4:
            self.assertEqual(controller.decide(10, 0)[0], state)
        self.assertEqual(controller.decide(22, 0), ("recovery_exhausted", None))
        self.assertEqual(controller.decide(23, 23), ("follow", (30, 30)))
        self.assertEqual(LineController(30).decide(0, 0), ("no_direction", None))


class BenchmarkTests(unittest.TestCase):
    def test_half_step_benchmark_finishes_a_short_straight(self):
        trial = Trial(Track([(0, 0), (0.25, 0)]), Gait(), seed=100, contact_metrics=True)
        result = trial.run(time_limit=20)
        self.assertEqual(result["outcome"], "finished")
        self.assertGreater(result["half_steps"], 1)
        self.assertGreater(result["finish_seconds"], 0)
        self.assertAlmostEqual(result["progress_m"], 0.25)
        self.assertAlmostEqual(sum(result["phase_seconds"].values()), result["sim_seconds"])
        self.assertGreater(result["sweep_slip_per_contact_sample_m"], 0)

    def test_adaptive_action_leaves_recovery_targets_and_gait_unchanged(self):
        gait = Gait()
        trial = Trial(Track(courses()["straight"]), gait, seed=100, cpg=True)
        trial.follow_gait = replace(gait, lift_wait=.060)
        trial.readings = np.array([0, 0])
        trial.controller.last_direction = 1
        with patch.object(trial, "move", wraps=trial.move) as move:
            trial.step(20, adjustment=(8, 5, 0.88))
            move.assert_called_once_with(0, (-30, -30), gait, cpg=False)

    def test_follow_limits_residual_and_corner_uses_separate_timing(self):
        gait = Gait(stride=32)
        trial = Trial(Track(courses()["straight"]), gait, seed=100)
        trial.follow_gait = replace(gait, lift_wait=.060, land_wait=.065, sweep_settle=.015)
        trial.controller.correction_limit = 12
        trial.controller.corner_ticks = 48
        with patch.object(trial, "move") as move, patch.object(trial, "record_motion"):
            trial.readings = np.array([0, 45])
            trial.step(20, adjustment=(4, 0, 1))
            move.assert_called_once_with(0, (38, 14), trial.follow_gait, cpg=False)
            move.reset_mock()
            trial.readings = np.array([0, 45])
            trial.step(20)
            move.assert_called_once_with(0, (48, -48), gait, cpg=False)


class ServoFitTests(unittest.TestCase):
    def test_noisy_synthetic_responses_recover_grid_values(self):
        traces, expected = synthetic()
        for joint, rows in traces.items():
            result = fit(rows)
            actual = (result["command_delay_ms"], result["rate_scale"], result["position_lag_ms"])
            np.testing.assert_allclose(actual, expected[joint])
            self.assertLess(result["rmse_ticks"], 1)


if __name__ == "__main__":
    unittest.main()
