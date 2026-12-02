import tempfile
import unittest
from pathlib import Path

from field_candidates import camera_proxy, trial_run
from field_replay import logged_commands
from physics_study import Physics, candidate


MODEL = Path(__file__).with_name("cm530-v10-robotis.xml")


class FieldCandidateTests(unittest.TestCase):
    def test_isolated_landing_write_and_bounded_recovery(self):
        with tempfile.TemporaryDirectory() as root:
            model = Path(root) / "candidate.xml"
            model.write_text(candidate(MODEL, Physics(sliding=.48)), encoding="utf-8")
            stock, _ = trial_run(model, "v16", "landing-write-drop", "straight", 641)
            sweep, _ = trial_run(model, "v16-sweep", "landing-write-drop", "straight", 641)
            recover, _ = trial_run(model, "v16-land-retry", "landing-write-drop", "straight", 641)
            self.assertEqual((stock["stop_phase"], sweep["stop_phase"]), ("land", "land"))
            self.assertEqual((recover["land_resends"], recover["land_resend_passes"]), (1, 1))
            self.assertEqual(recover["outcome"], "finished")

    def test_command_parser_rejects_unmapped_state(self):
        start = "Line demo started.\nTRACK ADC "
        stop = "\nqLine demo stopped."
        first = "stride L/R=30/30\nFAST hip actual/goal\nTRACK ADC "
        second = "CORNER: pivot LEFT 1/8\nFAST hip actual/goal\nTRACK ADC "
        self.assertEqual(logged_commands(start+first+second+"CORNER: pivot RIGHT 1/8"+stop),
                         [(30,30), (-56,56)])
        with self.assertRaises(ValueError):
            logged_commands(start+"LOST: backtrack\nFAST hip actual/goal"+stop)

    def test_camera_proxy_handles_wrap_and_missing_body(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "clip-tags.csv"
            path.write_text("frame,tag,tag_angle_deg\n0,0,178\n0,5,-177\n1,0,-177\n1,5,-172\n2,5,20\n")
            legs = camera_proxy([path])[0]["legs"]
            self.assertEqual(legs["LF"], {"n": 2, "half_span_deg": 0.0})


if __name__ == "__main__":
    unittest.main()
