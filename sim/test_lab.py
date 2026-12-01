import csv
import json
from pathlib import Path
import tempfile
import unittest

import cv2
import mujoco
import numpy as np
import yaml

from fit_servo import fit, synthetic
from lab_collect import Capture, encode_command
from lab_video import analyze, tag_points
from lab_joint_angle import relative_yaw, synchronized_samples
from live_pose import MODEL, RAD_PER_TICK, STALE_NS, PoseState, angle, calibration, capture_pose, frames_for_capture


class CollectorTests(unittest.TestCase):
    def test_single_key_ir_is_recorded_left_right(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            capture = Capture(root, {"surface": "white"})
            capture.handle(b"IR I=500 IV=479\r\n", 123)
            capture.close()
            with (root / "host_ir.csv").open(newline="") as stream:
                row = next(csv.DictReader(stream))
            self.assertEqual((row["left_adc"], row["right_adc"], row["surface"]), ("479", "500", "white"))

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
        self.assertEqual(encode_command("v", "lab-cal"), b"v")
        self.assertEqual(encode_command("R", "lab-cal"), b"R")
        self.assertEqual(encode_command("I", "lab-cal"), b"I")
        self.assertEqual(encode_command("K", "lab-cal"), b"K")
        with self.assertRaises(ValueError):
            encode_command("v", "lab-readonly")
        self.assertEqual(encode_command("monitor 100 100", "lab-cal"), b"!monitor 100 100\n")
        with self.assertRaises(ValueError):
            encode_command("g", "lab-cal")
        with self.assertRaises(ValueError):
            encode_command("release 16 5300", "lab-cal")
        self.assertEqual(encode_command("monitor 1 100", "lab-readonly"), b"!monitor 1 100\n")
        for command in ("o", "home", "w", "g", "servo 16 15 300", "gait 30 30 1 0", "track 15", "release 16 5300"):
            with self.assertRaises(ValueError):
                encode_command(command, "lab-readonly")


class PoseTests(unittest.TestCase):
    def test_monitor_snapshot_roundtrip_missing_sample_and_mapped_pose(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            capture = Capture(root, {"run_id": "r1"})
            entries = calibration(None)
            capture.handle(b"@L,0,50,R,7,0\n", 2)
            for index, joint in enumerate(entries, start=1):
                capture.handle(f"@L,{index},{50+index},M,0,{joint},550,1,1,0\n".encode(), index * 2)
            capture.handle(b"@L,13,200,R,7,1\n", 27)
            capture.close()
            with (root / "pose_stream.csv").open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(frames_for_capture(rows)), 12)
            self.assertEqual(rows[0]["monitor_index"], "1")
            with self.assertRaises(ValueError):
                frames_for_capture(rows[:-1])
            output = root / "reference_poses.csv"
            capture_pose(rows, output, "neutral", "fixture")
            self.assertEqual(len(output.read_text().splitlines()), 13)
            entries[16].update(sign=-1, neutral_ticks=500, q_ref_rad=0.1)
            path = root / "joint_calibration.yaml"
            path.write_text(yaml.safe_dump({"joints": list(entries.values())}), encoding="utf-8")
            state = PoseState(mujoco.MjModel.from_xml_path(str(MODEL)), calibration(path))
            for row in rows:
                state.update(row)
            state.project(40)
            self.assertAlmostEqual(angle(entries[16], 550), 0.1 - 50 * RAD_PER_TICK)
            self.assertAlmostEqual(state.data.qpos[state.addresses[16]], 0.1 - 50 * RAD_PER_TICK)
            self.assertIn("500/5.7", state.table(40))
            self.assertIn("unmapped", state.table(40))
            self.assertIn("stale", state.table(STALE_NS + 41))
            state.table(STALE_NS + 41).encode("cp949")


class VideoTests(unittest.TestCase):
    def test_relative_link_angle_and_encoder_alignment(self):
        body = np.float32([[0, 0], [100, 0], [100, 100], [0, 100]])
        rotation = np.array([[0, -1], [1, 0]])
        link = (body - 50) @ rotation + [130, 110]
        self.assertAlmostEqual(relative_yaw(body, link), np.pi / 2)
        ms = np.arange(0, 201, 20)
        ticks = np.where(ms < 100, 0, 15)
        poses = np.column_stack((ms / 1000, np.radians(ticks * -0.3)))
        clock = dict(mcu_ms_per_video_s=1000, offset_ms=0, boot_index=0)
        paired = synchronized_samples(poses, np.column_stack((ms, ticks)), 100, clock, 0)
        np.testing.assert_allclose(paired[:, 4], ticks * -0.3)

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
