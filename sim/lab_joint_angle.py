"""Compare an AX-12A step with independent video rotation of a tagged hip link."""

import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from lab_video import fit_clock


DEG_PER_TICK = 300 / 1023
BODY_PLANE = np.float32([[-1, 1], [1, 1], [1, -1], [-1, -1]])


def relative_yaw(body, link):
    transform = cv2.getPerspectiveTransform(np.float32(body), BODY_PLANE)
    corners = cv2.perspectiveTransform(np.float32(link).reshape(1, 4, 2), transform)[0]
    forward = (corners[1] - corners[0]) + (corners[2] - corners[3])
    return float(np.arctan2(forward[1], forward[0]))


def read_servo(path, joint_id):
    with path.open(newline="", encoding="utf-8") as stream:
        rows = [row for row in csv.DictReader(stream) if int(row["joint_id"]) == joint_id]
    if any(row["valid"] != "1" for row in rows):
        raise ValueError("servo capture has invalid readings; repeat the step")
    if len(rows) < 10 or len({row["boot_index"] for row in rows}) != 1:
        raise ValueError("one servo step job on a single MCU boot is required")
    samples = np.array([(float(row["time_ms"]), float(row["present_ticks"])) for row in rows])
    transition = [float(row["goal_sent_ms"]) for row in rows if row.get("goal_sent_ms")]
    if not transition or np.any(np.diff(samples[:, 0]) <= 0):
        raise ValueError("servo capture requires ordered timestamps and a recorded goal change")
    before = samples[samples[:, 0] < min(transition), 1]
    if len(before) < 3:
        raise ValueError("servo capture needs three pre-step samples")
    samples[:, 1] -= np.median(before)
    return samples, min(transition), int(rows[0]["boot_index"])


def synchronized_samples(frames, samples, first_goal, clock, boot):
    if clock["boot_index"] != boot:
        raise ValueError("video flashes and servo step must share one MCU boot")
    times = frames[:, 0] * clock["mcu_ms_per_video_s"] + clock["offset_ms"]
    keep = (times >= samples[0, 0]) & (times <= samples[-1, 0])
    times, frames = times[keep], frames[keep]
    before = frames[times < first_goal, 1]
    if len(before) < 3:
        raise ValueError("need three visible pre-step frames with both tags")
    positions = np.searchsorted(samples[:, 0], times, side="right").clip(1, len(samples) - 1)
    keep = samples[positions, 0] - samples[positions - 1, 0] <= 60
    ticks = np.interp(times[keep], samples[:, 0], samples[:, 1])
    measured = np.degrees(frames[keep, 1] - np.median(before))
    return np.column_stack((frames[keep, 0], times[keep], ticks, ticks * DEG_PER_TICK, measured))


def analyze(video, config, servo, sync, joint_id, link_id, output):
    camera = cv2.VideoCapture(str(video))
    fps = camera.get(cv2.CAP_PROP_FPS)
    if not camera.isOpened() or not np.isfinite(fps) or fps <= 0:
        camera.release()
        raise ValueError("could not read video")
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    finder = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), parameters)
    windows = config["led_windows"]
    brightness = [([], []) for _ in windows]
    frames = []
    previous = -np.inf
    try:
        while True:
            ok, frame = camera.read()
            if not ok:
                break
            time = camera.get(cv2.CAP_PROP_POS_MSEC) / 1000
            if not np.isfinite(time) or time <= previous:
                raise ValueError("video timestamps must be strictly increasing")
            previous = time
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            for window, (times, scores) in zip(windows, brightness):
                if window["time_s"][0] <= time <= window["time_s"][1]:
                    x, y, w, h = window["roi_px"]
                    if min(x, y) < 0 or min(w, h) <= 0 or x + w > gray.shape[1] or y + h > gray.shape[0]:
                        raise ValueError("LED ROI outside video")
                    times.append(time)
                    scores.append(float(np.percentile(gray[y:y + h, x:x + w], 85)))
            corners, ids, _ = finder.detectMarkers(gray)
            if ids is not None:
                ids = list(ids.ravel())
                if ids.count(0) == 1 and ids.count(link_id) == 1:
                    frames.append((time, relative_yaw(corners[ids.index(0)][0], corners[ids.index(link_id)][0])))
    finally:
        camera.release()
    if not frames:
        raise ValueError("no frame contains both the chassis and link tags")
    poses = np.array(frames)
    poses[:, 1] = np.unwrap(poses[:, 1])
    clock = fit_clock(windows, brightness, sync, fps)
    samples, first_goal, boot = read_servo(servo, joint_id)
    paired = synchronized_samples(poses, samples, first_goal, clock, boot)
    if len(paired) < 8 or np.ptp(paired[:, 2]) < 5:
        raise ValueError("not enough paired frames or encoder travel for a slope")
    slope, intercept = np.polyfit(paired[:, 2], paired[:, 4], 1)
    error = paired[:, 4] - (paired[:, 2] * slope + intercept)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("video_time_s", "mcu_time_ms", "present_delta_ticks", "encoder_nominal_delta_deg", "camera_delta_deg"))
        writer.writerows(paired)
    summary = dict(joint_id=joint_id, link_tag_id=link_id, paired_frames=len(paired), clock=clock,
                   observed_deg_per_tick=float(slope), nominal_deg_per_tick=DEG_PER_TICK,
                   residual_rmse_deg=float(np.sqrt(np.mean(error ** 2))),
                   method="Relative planar rotation; use a fixed overhead camera and near-coplanar tags. Not an absolute joint-zero calibration.")
    output.with_suffix(".json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("--calibration", required=True, type=Path, help="JSON containing lab_video led_windows")
    parser.add_argument("--servo", required=True, type=Path)
    parser.add_argument("--sync", required=True, type=Path)
    parser.add_argument("--joint", type=int, default=16)
    parser.add_argument("--link-tag", type=int, default=5)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if args.link_tag == 0:
        parser.error("link tag must differ from chassis ID 0")
    config = json.loads(args.calibration.read_text(encoding="utf-8-sig"))
    print(json.dumps(analyze(args.video, config, args.servo, args.sync, args.joint, args.link_tag, args.output), indent=2))


if __name__ == "__main__":
    main()
