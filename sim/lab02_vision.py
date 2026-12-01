"""Metric multi-AprilTag pose, source PTS and Lab-02 clock alignment."""
import csv
import json
from pathlib import Path
import subprocess

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from lab_video import camera_values, fit_clock, ground_pose, projection_error, tag_points

TAG_LEGS = dict(zip(range(5, 11), ("LF", "LM", "LR", "RR", "RM", "RF")))


def transform(basis, position):
    value = np.eye(4)
    value[:3, :3] = basis
    value[:3, 3] = position
    return value


def checked_transform(value):
    matrix = np.asarray(value, float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all() or
            not np.allclose(matrix[3], [0, 0, 0, 1]) or
            not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-5) or
            not np.isclose(np.linalg.det(matrix[:3, :3]), 1)):
        raise ValueError("expected a rigid 4x4 transform with metre translations")
    return matrix


def load_tags(path):
    manifest = yaml.safe_load(path.read_text(encoding="utf-8"))
    if manifest["family"] != "tag36h11":
        raise ValueError("Lab-02 requires tag36h11")
    tags = {int(key): value for key, value in manifest["tags"].items()}
    if set(tags) != set(range(11)):
        raise ValueError("manifest must list tag IDs 0–10; use null for inactive measured sizes")
    for tag in tags.values():
        if tag["actual_black_size_m"] is not None:
            tag_points(float(tag["actual_black_size_m"]))
    if tags[0]["actual_black_size_m"] is None:
        raise ValueError("measure the black outside edge of body tag 0")
    return tags


def detector():
    settings = cv2.aruco.DetectorParameters()
    settings.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), settings)


def detected(gray, reader):
    corners, ids, _ = reader.detectMarkers(gray)
    return {} if ids is None else {int(key): square.reshape(4, 2).astype(float)
                                    for key, square in zip(ids.flat, corners)}


def video_pts(path):
    # ffprobe emits frames in presentation order. Use the video stream OpenCV opens first.
    try:
        process = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_frames",
                                  "-show_entries", "frame=best_effort_timestamp_time", "-of", "json", str(path)],
                                 capture_output=True, text=True, check=True)
    except (FileNotFoundError, subprocess.CalledProcessError) as error:
        raise ValueError("install FFmpeg (ffprobe) and verify the video file") from error
    try:
        pts = np.array([float(f["best_effort_timestamp_time"]) for f in json.loads(process.stdout)["frames"]])
    except (KeyError, ValueError) as error:
        raise ValueError("video has missing presentation timestamps; export the original stream with valid PTS") from error
    if len(pts) < 2 or not np.isfinite(pts).all() or np.any(np.diff(pts) <= 0):
        raise ValueError("video PTS must be strictly increasing")
    return pts


def solve_tag(corners, size, matrix, distortion, ground, previous=None, *, min_px=12, normal_world=None):
    square = tag_points(size)
    width = float(np.min(np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1)))
    if width < min_px:
        return None, None, width, "small"
    n, rotations, positions, _ = cv2.solvePnPGeneric(square, corners, matrix, distortion,
                                                    flags=cv2.SOLVEPNP_IPPE_SQUARE)
    choices = []
    basis, origin, _ = ground
    for rotation, position in zip(rotations, positions) if n else ():
        camera_basis = cv2.Rodrigues(rotation)[0]
        camera_center = position[:, 0]
        world = transform(basis.T @ camera_basis, basis.T @ (camera_center - origin))
        if (not np.isfinite(world).all() or np.min((square @ camera_basis.T + camera_center)[:, 2]) <= 0
                or world[2, 2] < 0.2 or world[2, 3] < -0.005):
            continue
        error = projection_error(square, corners, rotation, position, matrix, distortion)
        if error <= 4:
            continuity = 0 if previous is None else Rotation.from_matrix(
                previous[:3, :3].T @ world[:3, :3]).magnitude()
            prior_error = 0 if normal_world is None else np.arccos(np.clip(normal_world @ world[:3, 2], -1, 1))
            if prior_error <= np.deg2rad(35):
                choices.append((error + 0.5 * continuity + prior_error, error, world, prior_error))
    choices.sort(key=lambda candidate: candidate[0])
    if not choices:
        return None, None, width, "pnp_rejected"
    _, error, pose, _ = choices[0]
    if len(choices) > 1 and choices[1][0] - choices[0][0] < 0.15:
        other = choices[1][2]
        separation = Rotation.from_matrix(pose[:3, :3].T @ other[:3, :3]).magnitude()
        if separation > np.deg2rad(12):
            return None, error, width, "ambiguous"
    return pose, error, width, "ok_normal_prior" if normal_world is not None else "ok"


def surveyed_ground(config, tags, reader, matrix, distortion, calibration_dir):
    if config.get("ground_reference_image"):
        image = cv2.imread(str(calibration_dir / config["ground_reference_image"]), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError("cannot read the fixed-camera ground reference image")
        pixels = detected(image, reader)
        ground, corners = [], []
        for tag_id in range(1, 5):
            tag = tags[tag_id]
            if tag_id not in pixels or tag.get("ground_corners_xy_m") is None:
                continue
            sites = np.asarray(tag["ground_corners_xy_m"], float)
            size = tag["actual_black_size_m"]
            if (size is None or sites.shape != (4, 2) or
                    not np.allclose(np.linalg.norm(np.roll(sites, -1, axis=0) - sites, axis=1), size, atol=.002)):
                raise ValueError(f"ground ID {tag_id}: survey the detected corners using its measured edge")
            ground.extend(sites)
            corners.extend(pixels[tag_id])
        if len(ground) < 8:
            raise ValueError("at least two surveyed ground tags must be detected in the reference image")
        return ground_pose({"ground_xy_m": ground, "ground_pixels": corners}, matrix, distortion)
    return ground_pose(config, matrix, distortion)


def extract(video, config, tags, calibration_dir, sync_csv=None):
    pts = video_pts(video)
    fps = float(1 / np.median(np.diff(pts)))
    matrix, distortion = camera_values(config)
    reader = detector()
    ground = surveyed_ground(config, tags, reader, matrix, distortion, calibration_dir)
    capture = cv2.VideoCapture(str(video))
    if not capture.isOpened():
        raise ValueError("cannot open the video")
    width, height = [int(capture.get(key)) for key in (cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT)]
    if [width, height] != (config.get("image_size") or config.get("image_size_px")):
        capture.release()
        raise ValueError(f"calibrate at the decoded video resolution, {width}×{height}")
    windows = config.get("led_windows", [])
    if any(not (0 <= x < x + w <= width and 0 <= y < y + h <= height)
           for x, y, w, h in (window["roi"] for window in windows)):
        capture.release()
        raise ValueError("LED ROI must be inside the calibrated video frame")
    led_data = [([], []) for _ in windows]
    frames = []
    previous = {}
    try:
        for time in pts:
            ok, image = capture.read()
            if not ok:
                raise ValueError("decoded video frame count does not match ffprobe PTS")
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            observed = detected(gray, reader)
            records = {}
            for key, tag in sorted(tags.items()):
                if tag["actual_black_size_m"] is None:
                    continue
                if key not in observed:
                    records[key] = (None, None, None, "missing", None)
                    continue
                recent = previous.get(key)
                prior = recent[1] if recent and time - recent[0] <= .2 else None
                corners = observed[key]
                normal = tag.get("normal_in_body_tag")
                if normal is not None:
                    normal = np.asarray(normal, float)
                    if normal.shape != (3,) or not np.isclose(np.linalg.norm(normal), 1):
                        raise ValueError(f"tag {key} normal_in_body_tag requires a unit vector")
                    body = records.get(0, (None,))[0]
                    normal = body[:3, :3] @ normal if body is not None and key in TAG_LEGS else None
                pose, error, width_px, status = solve_tag(corners, float(tag["actual_black_size_m"]),
                                                          matrix, distortion, ground, prior, normal_world=normal)
                if pose is not None:
                    previous[key] = time, pose
                records[key] = (pose, error, width_px, status, corners)
            frames.append(records)
            for window, (times, brightness) in zip(windows, led_data):
                if window["video_start_s"] <= time <= window["video_end_s"]:
                    x, y, w, h = window["roi"]
                    times.append(time)
                    brightness.append(float(np.percentile(gray[y:y+h, x:x+w], 85)))
        if capture.read()[0]:
            raise ValueError("decoded video has extra frames beyond ffprobe PTS")
    finally:
        capture.release()
    clock, issue = None, "no sync CSV"
    if sync_csv and sync_csv.is_file():
        issue = "configure two LED windows with the actual video time ranges and ROI"
        if len(windows) >= 2:
            try:
                clock = fit_clock(windows, led_data, sync_csv, fps)
                clock["drift_ppm"] = 1000 * (clock["mcu_ms_per_video_s"] - 1000)
                clock["median_frame_ms"] = 1000 / fps
                issue = None
            except (ValueError, KeyError) as error:
                issue = str(error)
    return pts, frames, ground, clock, {"sync_issue": issue, "image_size": [width, height], "fps_median": fps,
                                        "pts_source": "ffprobe best_effort_timestamp_time",
                                        "ground_reprojection_px": ground[2]}


def rows(path):
    if not path.is_file():
        return []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def write_csv(path, fields, records):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(records)
