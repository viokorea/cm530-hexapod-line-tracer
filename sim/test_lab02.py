import json
from pathlib import Path
import shutil
import tempfile
import unittest

import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from lab02_analyze import execute, TABLES
from lab02_compare import score
from lab02_twin import IDS, Twin, fit_axis, interpolate, link_angle, telemetry
from lab02_vision import solve_tag, transform
from lab_collect import Capture, JOINTS, encode_command
from lab_video import tag_points
from train import MODEL


def entries():
    return {j: {"joint_id": j, "mjcf_joint": name, "neutral_ticks": 512, "sign": 1, "q_ref_rad": 0}
            for j, name in JOINTS.items()}


class Lab02Tests(unittest.TestCase):
    def test_axis_and_wrap(self):
        axis = np.array([.10, .20, .974679434])
        home = transform(np.eye(3), [.07, .02, .01])
        entry = {"body_from_tag_home": home.tolist(), "axis_body": axis.tolist(), "axis_source": "prior"}
        center = np.array([.025, -.01, 0])
        values = []
        for angle in np.linspace(-.25, .25, 60):
            basis = Rotation.from_rotvec(axis * angle).as_matrix()
            values.append(transform(basis, center + basis @ (home[:3, 3]-center)))
        result = fit_axis(values, entry)
        np.testing.assert_allclose(result["axis_body"], axis, atol=1e-8)
        self.assertLess(result["center_rms_mm"], 1e-6)
        self.assertNotIn("center_body_m", fit_axis(values[29:39], entry))
        rotation = Rotation.from_rotvec(axis * np.deg2rad(185)).as_matrix()
        self.assertAlmostEqual(np.rad2deg(link_angle(transform(rotation, [0,0,0]), entry)), -175, places=6)

    def test_loss_reordering_and_overflow(self):
        self.assertIsNone(interpolate([0, 1000], [1, 4], 500, 120))
        self.assertIsNone(interpolate([0, 20, 40], [1, None, 4], 30, 120))
        self.assertEqual(interpolate([0, 20], [10, 20], 8, 120), 14)
        self.assertEqual(encode_command("fixed 30 30 1 0", "lab02"), b"!fixed 30 30 1 0\n")
        with self.assertRaises(ValueError):
            encode_command("fixed 30 30 1 0", "lab-readonly")
        with tempfile.TemporaryDirectory() as root:
            capture = Capture(Path(root), {})
            for packet in (b"@L,0,1000,D,16,512,10,1044,118,2\n", b"@L,2,1002,O,900,2,900\n",
                           b"@L,1,1001,Q,0,0,1,16,0,1\n", b"@L,0,10,U,400,-1\n"):
                capture.handle(packet, 0)
            capture.close()
            self.assertEqual(capture.stats["missing_packets"], 1)
            self.assertEqual(capture.stats["duplicate_or_out_of_order"], 1)
            self.assertEqual(capture.stats["resets"], 1)
            self.assertIn("900,2,900", (Path(root)/"buffer_events.csv").read_text())
        tables = {name: [] for name in TABLES}
        tables["commands"] = [{"time_ms": str(t), "boot_index": "0", "joint_id": "16",
                               "goal_ticks": "512", "speed": "420"} for t in (10, 5)]
        with self.assertRaisesRegex(ValueError, "out-of-order"):
            telemetry(tables, 0)

    def test_free_replay_and_virtual_tag(self):
        twin = Twin(mujoco.MjModel.from_xml_path(str(MODEL)), entries())
        body = twin.body()
        initial = dict.fromkeys(IDS, 512)
        goal = {j: (512 if j != 16 else 555, 420) for j in IDS}
        records = list(twin.replay(body, initial, {1000: goal}, [(0,1000),(1,1150),(2,1300)], {}))
        self.assertEqual(records[0][3][16], 0)
        self.assertGreater(abs(records[-1][3][16]), .05)
        self.assertFalse(np.array_equal(records[0][2], records[-1][2]))
        desired = transform(np.eye(3), [.10,.06,.02])
        mounts = twin.tag_mounts({"5":{"body_from_tag_home":desired.tolist()}})
        np.testing.assert_allclose(np.linalg.inv(twin.body()) @ twin.predict_tag(mounts[5]), desired, atol=1e-7)

    def test_wrong_size_changes_depth(self):
        camera = np.array([[720,0,320],[0,720,240],[0,0,1.0]])
        distortion = np.zeros(5)
        basis = np.diag([1.,-1.,-1.])
        origin = np.array([0.,0.,.55])
        r = Rotation.from_euler("xyz", [.15,-.22,.16]).as_matrix()
        p = np.array([.04,.06,.13])
        corners = cv2.projectPoints(tag_points(.015), cv2.Rodrigues(basis @ r)[0], basis @ p+origin,
                                    camera, distortion)[0].reshape(4,2)
        pose, _, _, _ = solve_tag(corners,.015,camera,distortion,(basis,origin,0), transform(r,p))
        wrong, _, _, _ = solve_tag(corners,.018,camera,distortion,(basis,origin,0), transform(r,p))
        np.testing.assert_allclose(pose[:3,3], p, atol=1e-6)
        self.assertGreater(abs(wrong[2,3]-p[2]), .07)

    def test_no_validation_role_leakage(self):
        with self.assertRaisesRegex(ValueError, "role"):
            score([{"role": "validation"}], {"roles":["development"], "measurement_scales": {"xy_rms_m": .005}})

    @unittest.skipUnless(shutil.which("ffprobe"), "ffprobe required for real PTS integration test")
    def test_single_entrypoint_mixed_size_and_led(self):
        from argparse import Namespace

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            raw, output = root/"raw", root/"derived"
            raw.mkdir()
            camera = np.array([[720,0,320],[0,720,240],[0,0,1.0]])
            distortion = np.zeros(5)
            basis = np.diag([1.,-1.,-1.])
            origin = np.array([0.,0.,.56])
            rot = Rotation.from_euler("xyz",[.13,-.27,.15]).as_matrix()
            layout = {0:(.05,[0,0,.13]), 5:(.016,[.08,.04,.12]), 10:(.015,[.08,-.05,.12])}
            dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
            images = {}
            for tag,(size,position) in layout.items():
                frame = cv2.aruco.generateImageMarker(dictionary, tag, 100)
                corners = cv2.projectPoints(tag_points(size), cv2.Rodrigues(basis @ rot)[0],
                                            basis@position+origin, camera, distortion)[0].reshape(4,2)
                warp = cv2.getPerspectiveTransform(np.array([[0,0],[99,0],[99,99],[0,99]],np.float32),
                                                   corners.astype(np.float32))
                images[tag] = cv2.warpPerspective(frame,warp,(640,480),flags=cv2.INTER_NEAREST,borderValue=255)
            video = raw/"overhead.mp4"
            writer=cv2.VideoWriter(str(video),cv2.VideoWriter_fourcc(*"mp4v"),25,(640,480))
            self.assertTrue(writer.isOpened())
            pulses = [(10,18,26),(90,98,106)]
            all_edges = tuple(i for group in pulses for i in group)
            for i in range(120):
                mono = np.minimum(images[0], images[5]) if i < 55 else images[0].copy()
                mono=np.minimum(mono,images[10])
                mono[20:34,20:34] = 245 if any(start<=i<start+4 for start in all_edges) else 20
                writer.write(cv2.cvtColor(mono,cv2.COLOR_GRAY2BGR))
            writer.release()
            xy=np.array([[-.16,.1],[.16,.1],[.16,-.1],[-.16,-.1]])
            px=cv2.projectPoints(np.column_stack((xy,np.zeros(4))),cv2.Rodrigues(basis)[0],origin,camera,
                                 distortion)[0].reshape(4,2)
            config = {"image_size":[640,480],"camera_matrix":camera.tolist(),"distortion":distortion.tolist(),
                      "ground_xy_m":xy.tolist(),"ground_pixels":px.tolist(),
                      "led_windows":[{"event_id":1,"video_start_s":.2,"video_end_s":1.3,"roi":[20,20,14,14]},
                                     {"event_id":2,"video_start_s":3.4,"video_end_s":4.6,"roi":[20,20,14,14]}]}
            config_path, tags_path, joints_path=root/"camera.json",root/"tags.yaml",root/"joints.yaml"
            config_path.write_text(json.dumps(config))
            tags_path.write_text(yaml.safe_dump({"family":"tag36h11","tags":{
                key: {"actual_black_size_m": layout[key][0] if key in layout else None,
                      "tag_from_body": np.eye(4).tolist() if key==0 else None,
                      "normal_in_body_tag": [0,0,1] if key in (5,10) else None} for key in range(11)}}))
            joints_path.write_text(yaml.safe_dump({"joints":list(entries().values())}))
            fixture = Capture(raw,{"run_id":"synthetic","role":"development","condition":"fixed","firmware_profile":"lab02"})
            events=[]
            for group,starts in enumerate(pulses,1):
                events.extend((int(1000+40.02*i),f"Y,{group},1") for i in starts)
            events.extend((2400+i,f"M,0,{j},512,1,1,0") for i,j in enumerate(IDS))
            events += [(2500,"R,3,0"),(2550,"P,0,0,1,0"),(2710,"P,0,0,0,0"),
                       (2910,"P,0,2,0,0"),(2920,"O,45,0,900"),(2920,"R,3,1")]
            events.extend((stamp,f"C,0,{phase},{j},{525 if j==16 and phase==1 else 512},420")
                          for phase,stamp in enumerate((2560,2710,2820)) for j in IDS)
            for seq,(stamp,value) in enumerate(sorted(events)):
                fixture.handle(f"@L,{seq},{stamp},{value}\n".encode(),0)
            fixture.close()
            track_path = root/"track.json"
            track_path.write_text(json.dumps({"xy_m": [[-.1, 0], [1, 0]]}))
            args=Namespace(run=raw,calibration=config_path,tags=tags_path,output=output,video=None,
                           mode="all",model=MODEL,candidate=None,joints=joints_path,home_axis=None,home_window=None,
                           fit_axis=None,actuator=None,fit_servo=False,max_gap_ms=120,no_overlay=False,track=track_path)
            execute(args)
            report=json.loads((output/"report.json").read_text())
            clock=json.loads((output/"sync_quality.json").read_text())["clock"]
            self.assertAlmostEqual(clock["mcu_ms_per_video_s"],1000.5,delta=1)
            self.assertGreater(report["valid_counts"]["5"]["missing"],40)
            self.assertGreater(report["valid_counts"]["10"].get("ok_normal_prior",0),80,report["valid_counts"])
            self.assertGreater(report["command_replay"]["as-supplied"]["matched_body_frames"],5)
            self.assertIn("as-supplied", report["autonomous_v16"])
            self.assertTrue((output/"skeleton-overlay.mp4").is_file())


if __name__ == "__main__":
    unittest.main()
