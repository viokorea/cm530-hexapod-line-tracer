"""Extract approximate v16 body motion and candidate footfall cadence from video."""

import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.signal import find_peaks, welch
from scipy.stats import theilslopes


SEGMENTS = (("straight_1", 12, 31), ("corner", 38, 45), ("straight_2", 46, 52))


def body_metrics(pose_csv):
    rows = np.genfromtxt(pose_csv, delimiter=",", names=True)
    results = []
    selected = []
    for name, start, end in SEGMENTS:
        p = rows[(rows["valid"] == 1) & (rows["video_time_s"] >= start) & (rows["video_time_s"] < end)]
        t = p["video_time_s"]
        xy = np.column_stack((p["tag_x_m"], p["tag_y_m"]))
        yaw = np.degrees(np.unwrap(p["front_yaw_rad"]))
        velocity = np.array([theilslopes(column, t).slope for column in xy.T])
        net_yaw = np.median(yaw[-8:]) - np.median(yaw[:8])
        results.append({"name": name, "range_s": [start, end], "valid_samples": len(p),
                        "median_floor_reprojection_px": float(np.median(p["floor_reprojection_rmse_px"])),
                        "robust_planar_speed_mm_s": float(1000 * np.linalg.norm(velocity)),
                        "robust_yaw_deg_s": float(theilslopes(yaw, t).slope),
                        "net_yaw_deg": float(net_yaw)})
        selected.extend((name, *values) for values in zip(t, *xy.T, yaw))
    return results, selected


def gait_candidates(path):
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), params)
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise ValueError("Could not open video")
    half_tag, center = 20, 98
    target = np.float32([[78, 78], [118, 78], [118, 118], [78, 118]])
    y, x = np.mgrid[:196, :196] - center
    radius = np.hypot(x, y)
    angle = np.arctan2(y, x)
    masks = [(radius > half_tag * 1.45) & (radius < 85)
             & (np.abs(np.angle(np.exp(1j * (angle - aim)))) < 0.42)
             for aim in np.arange(6) * np.pi / 3]
    results = []
    signals = []
    for name, start, end in SEGMENTS:
        if name == "corner":
            continue
        cap.set(cv2.CAP_PROP_POS_MSEC, start * 1000)
        previous, last_time = None, None
        timestamps, features = [], []
        while cap.grab():
            time = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000
            if time >= end:
                break
            ok, frame = cap.retrieve()
            if not ok:
                continue
            original = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            reduced = cv2.resize(original, (540, 960))
            tags, ids, _ = detector.detectMarkers(reduced)
            detected = reduced
            if ids is None or 0 not in ids:
                tags, ids, _ = detector.detectMarkers(original)
                detected = original
                if ids is None or 0 not in ids:
                    continue
            scale = np.divide(original.shape[::-1], detected.shape[::-1])
            tag = tags[list(ids.flatten()).index(0)][0] * scale
            transform = cv2.getPerspectiveTransform(tag.astype(np.float32), target)
            patch = cv2.warpPerspective(original, transform, (196, 196))
            if previous is not None and 0.012 < time - last_time < 0.051:
                flow = cv2.calcOpticalFlowFarneback(previous, patch, None, 0.5, 2, 11, 3, 5, 1.2, 0)
                energy = [float(np.median(np.linalg.norm(flow[mask], axis=1))) for mask in masks]
                timestamps.append(time)
                features.append(energy)
            previous, last_time = patch, time
        ts, values = np.array(timestamps), np.array(features)
        if len(ts) < 30:
            results.append({"name": name, "valid_consecutive_frames": len(ts), "strong_spectral_peaks_hz": []})
            continue
        regular = np.arange(ts[0], ts[-1], 1 / 30)
        interpolated = np.stack([np.interp(regular, ts, row) for row in values.T])
        hz, power = welch(interpolated, fs=30, nperseg=min(240, len(regular)), axis=1)
        combined = np.mean(power / np.maximum(power.sum(axis=1)[:, None], 1e-9), axis=0)
        peaks, _ = find_peaks(combined)
        peaks = [i for i in peaks if 0.6 <= hz[i] <= 7]
        ranked = sorted(peaks, key=lambda i: combined[i], reverse=True)[:5]
        results.append({"name": name, "valid_consecutive_frames": len(ts),
                        "strong_spectral_peaks_hz": [round(float(hz[i]), 3) for i in ranked]})
        signals.extend((name, time, *row) for time, row in zip(ts, values))
    cap.release()
    return results, signals


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("pose_csv", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    body, observations = body_metrics(args.pose_csv)
    cadence, flow = gait_candidates(args.video)
    for name, columns, values in (
        ("video_motion.csv", ("segment", "video_seconds", "tag_x_m", "tag_y_m", "yaw_deg"), observations),
        ("video_flow.csv", ("segment", "video_seconds", *(f"sector_{i}" for i in range(6))), flow),
    ):
        with (args.output / name).open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(columns)
            writer.writerows(values)
    result = {"body_motion": body, "cadence_spectrum": cadence}
    (args.output / "video_metrics.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
