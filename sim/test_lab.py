import csv
import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np

from fit_servo import fit, synthetic
from lab_collect import Capture, encode_command
from lab_video import analyze, tag_points


class CollectorTests(unittest.TestCase):
    def test_dropped_packet_invalid_position_and_raw_bytes(self):
        lines = (b"CM530 lab-cal protocol 1\r\n", b"@L,0,100,R,2,0\r\n",
                 b"@L,2,120,C,0,3,16,550,300\r\n", b"@L,3,122,S,16,550,510,300,1\r\n",
                 b"@L,4,142,S,16,550,-1,300,0\r\n", b"@L,5,160,R,2,3\r\n",
                 b"@L,5,160,R,2,3\r\n", b"@L,6,161,X,1\r\n", b"@L,7,170,I,453,464\r\n")
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            capture = Capture(root, {"offset_mm": -10})
            for index, line in enumerate(lines):
                capture.handle(line, index)
            capture.close()
            self.assertEqual((root / "serial_raw.log").read_bytes(), b"".join(lines))
            with (root / "servo_response.csv").open(newline="") as stream:
                samples = list(csv.DictReader(stream))
            self.assertEqual(samples[0]["joint"], "LF_hip")
            self.assertEqual(samples[0]["goal_sent_ms"], "120")
            self.assertEqual(samples[1]["present_ticks"], "")
            metadata = json.loads((root / "metadata.yaml").read_text())
            self.assertEqual(metadata["serial"]["missing_packets"], 2)
            self.assertEqual(metadata["serial"]["malformed_packets"], 1)
            self.assertEqual(metadata["serial"]["duplicate_or_out_of_order"], 1)
            self.assertEqual(metadata["jobs"][0]["duration_ms"], 60)

    def test_servo_fit_with_collector_schema(self):
        traces, expected = synthetic()
        rows = traces["LF_hip"]
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            capture = Capture(root, {})
            old_goal = rows[0][1]
            sequence = 0
            for ms, goal, present, speed in rows:
                if goal != old_goal:
                    capture.handle(f"@L,{sequence},{ms},C,0,3,16,{goal},{speed}\n".encode(), sequence)
                    old_goal = goal
                    sequence += 1
                capture.handle(f"@L,{sequence},{ms},S,16,{goal},{int(present)},{speed},1\n".encode(), sequence)
                sequence += 1
            capture.close()
            with (root / "servo_response.csv").open(newline="") as stream:
                samples = list(csv.DictReader(stream))
            columns = ("time_ms", "goal_ticks", "present_ticks", "speed", "goal_sent_ms")
            fit_rows = [tuple(float(row[column] or "nan") for column in columns) for row in samples]
            result = fit(fit_rows)
            np.testing.assert_allclose([result[key] for key in ("command_delay_ms", "rate_scale", "position_lag_ms")],
                                       expected["LF_hip"])

    def test_motion_protocol_needs_explicit_line(self):
        self.assertEqual(encode_command("servo 16 -15 300", "lab-cal"), b"!servo 16 -15 300\n")
        self.assertEqual(encode_command("q", "lab-cal"), b"q")
        with self.assertRaises(ValueError):
            encode_command("g", "lab-cal")


class VideoTests(unittest.TestCase):
    def test_decode_real_dictionary_pattern_and_two_flash_clock(self):
        config = json.loads(Path(__file__).with_name("lab-camera.example.json").read_text())
        matrix = np.asarray(config["camera_matrix"], float)
        camera = np.diag([1.0, -1.0, -1.0])
        yaw = 0.35
        rotation_world = cv2.Rodrigues(np.array([0.04, 0.06, yaw]))[0]
        rotation = cv2.Rodrigues(camera @ rotation_world)[0]
        center = np.array([0.14, -0.06, 0.16])
        translation = camera @ center + [0, 0, 1]
        corners = cv2.projectPoints(tag_points(config["tag_black_border_m"]), rotation, translation,
                                    matrix, None)[0].astype(np.float32).reshape(4, 2)
        family = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        tag = cv2.aruco.generateImageMarker(family, 0, 80)
        warp = cv2.getPerspectiveTransform(np.float32([[0, 0], [79, 0], [79, 79], [0, 79]]), corners)
        backdrop = cv2.warpPerspective(tag, warp, (640, 480), borderValue=255)
        fps = 50
        flash_frames = [[25, 40, 55], [150, 165, 180]]
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            video = root / "overhead.avi"
            writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"MJPG"), fps, (640, 480))
            self.assertTrue(writer.isOpened())
            try:
                for i in range(210):
                    frame = backdrop.copy()
                    on = any(edge <= i < edge + 8 for group in flash_frames for edge in group)
                    frame[10:24, 10:24] = 245 if on else 10
                    writer.write(cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR))
            finally:
                writer.release()
            sync = root / "sync_events.csv"
            with sync.open("w", newline="") as stream:
                csv_writer = csv.writer(stream)
                csv_writer.writerow(("event_id", "time_ms", "led_state", "boot_index"))
                for index, group in enumerate(flash_frames, start=1):
                    for edge in group:
                        csv_writer.writerow((index, 2100 + round(edge / fps * 1001), 1, 0))
            output = root / "pose.csv"
            phases = root / "phase_events.csv"
            phases.write_text("boot_index,halfstep,time_ms,phase,event\n0,7,2800,0,1\n0,7,3300,2,0\n")
            report = analyze(video, config, output, sync, phase_csv=phases)
            self.assertGreater(report["valid_poses"], 200)
            self.assertLess(report["clock"]["max_edge_error_ms"], 2)
            with output.open(newline="") as stream:
                pose = next(csv.DictReader(stream))
            np.testing.assert_allclose([float(pose[k]) for k in ("x_m", "y_m", "z_m")], center, atol=0.018)
            self.assertAlmostEqual(float(pose["yaw_rad"]), yaw, delta=0.06)
            self.assertAlmostEqual(float(pose["mcu_time_ms"]), 2100, delta=2)
            with (root / "pose-halfsteps.csv").open(newline="") as stream:
                halfstep = next(csv.DictReader(stream))
            self.assertEqual(halfstep["valid"], "1")
            self.assertEqual(halfstep["duration_ms"], "500")
            self.assertAlmostEqual(float(halfstep["body_dx_m"]), 0, delta=.002)


if __name__ == "__main__":
    unittest.main()
