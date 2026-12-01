"""Recover elevated AprilTag pose and synchronize video to CM-530 AUX flashes."""

import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np


def camera_values(config):
    matrix = np.asarray(config["camera_matrix"], dtype=float)
    distortion = np.asarray(config["distortion"], dtype=float)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all() or min(matrix[0, 0], matrix[1, 1]) <= 0:
        raise ValueError("provide calibrated camera_matrix for the video resolution")
    return matrix, distortion


def ground_pose(config, matrix, distortion):
    points = np.asarray(config["ground_xy_m"], dtype=float)
    pixels = np.asarray(config["ground_pixels"], dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 4 or points.shape != pixels.shape:
        raise ValueError("provide at least four matching ground coordinates and image pixels")
    if np.linalg.matrix_rank(points - points.mean(axis=0)) != 2:
        raise ValueError("ground points must not be collinear")
    points_3d = np.column_stack((points, np.zeros(len(points))))
    ok, rotation, position = cv2.solvePnP(points_3d, np.ascontiguousarray(pixels), matrix, distortion)
    residual = projection_error(points_3d, pixels, rotation, position, matrix, distortion) if ok else np.inf
    if not ok or residual > 5 or position[2, 0] <= 0:
        raise ValueError(f"ground calibration failed, reprojection error {residual:.2f} px")
    basis = cv2.Rodrigues(rotation)[0]
    origin = -basis.T @ position[:, 0]
    if origin[2] <= 0:
        raise ValueError("ground axes must be right-handed with +Z pointing up")
    return basis, position[:, 0], float(residual)


def projection_error(points, measured, rotation, position, matrix, distortion):
    pixels = cv2.projectPoints(points, rotation, position, matrix, distortion)[0].reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((pixels - measured) ** 2, axis=1))))


def tag_points(border):
    if not np.isfinite(border) or border <= 0:
        raise ValueError("tag border length must be positive")
    size = border / 2
    return np.array([[-size, size, 0], [size, size, 0], [size, -size, 0], [-size, -size, 0]])


def body_pose(corners, config, square, matrix, distortion, ground):
    measured = corners.reshape(4, 2).astype(float)
    ok, turns, positions, _ = cv2.solvePnPGeneric(square, measured, matrix, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    basis, origin, _ = ground
    offset = np.asarray(config.get("body_origin_in_tag_m", [0, 0, 0]), float)
    heading = float(config.get("body_yaw_in_tag_deg", 0)) * np.pi / 180
    candidates = []
    for rotation, position in zip(turns, positions):
        tag_basis = basis.T @ cv2.Rodrigues(rotation)[0]
        center = basis.T @ (position[:, 0] - origin)
        residual = projection_error(square, measured, rotation, position, matrix, distortion)
        if position[2, 0] <= 0 or tag_basis[2, 2] <= 0 or center[2] < 0 or residual > 4:
            continue
        forward = tag_basis @ [np.cos(heading), np.sin(heading), 0]
        robot = center + tag_basis @ offset
        candidates.append((residual, *map(float, robot), float(np.arctan2(forward[1], forward[0]))))
    return min(candidates) if candidates else None


def flash_edges(times, brightness, minimum_contrast):
    if len(times) < 8 or not np.isfinite(brightness).all():
        raise ValueError("too few usable LED video frames")
    dark, light = np.percentile(brightness, [10, 90])
    if light - dark < minimum_contrast:
        raise ValueError("AUX LED contrast below threshold; review the ROI")
    low, high = dark + np.array([0.35, 0.65]) * (light - dark)
    edges = []
    armed = False
    for time, value in zip(times, brightness):
        if value <= low:
            armed = True
        elif armed and value >= high:
            edges.append(time)
            armed = False
    return edges


def fit_clock(windows, led_data, sync_csv, fps):
    with sync_csv.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    source, destination = [], []
    boots = set()
    for window, (times, brightness) in zip(windows, led_data):
        edges = flash_edges(times, np.array(brightness), window.get("minimum_contrast", 12))
        events = [row for row in rows if int(row["event_id"]) == window["event_id"] and int(row["led_state"]) == 1]
        if len(edges) != 3 or len(events) != 3:
            raise ValueError(f"flash {window['event_id']} expected three video/MCU edges; got {len(edges)}/{len(events)}")
        boots.update(row["boot_index"] for row in events)
        source.extend(edges)
        destination.extend(int(row["time_ms"]) for row in events)
    if len(windows) < 2 or len(boots) != 1 or np.ptp(source) < 1 or np.any(np.diff(source) <= 0) or np.any(np.diff(destination) <= 0):
        raise ValueError("use separate start and end flashes in chronological order from one MCU boot")
    rate, intercept = np.polyfit(source, destination, 1)
    error = np.abs(rate * np.asarray(source) + intercept - destination)
    if not 900 < rate < 1100 or max(error) > max(50, 2000 / fps):
        raise ValueError("unsafe clock fit; inspect video timing and AUX windows")
    return dict(mcu_ms_per_video_s=float(rate), offset_ms=float(intercept), max_edge_error_ms=float(max(error)),
                matched_edges=len(source), boot_index=int(next(iter(boots))),
                rms_edge_error_ms=float(np.sqrt(np.mean(error ** 2))),
                interpolation_window_s=[float(source[0]), float(source[-1])])


def phase_deltas(rows, clock, phase_csv, output):
    # Use the nearest bounding good frames without spanning a detection outage.
    samples = [(timestamp * clock["mcu_ms_per_video_s"] + clock["offset_ms"], *pose[1:])
               for _, timestamp, pose in rows if pose is not None]
    timestamps = np.array([value[0] for value in samples])

    def interpolate(time):
        index = int(np.searchsorted(timestamps, time))
        if index < len(timestamps) and time == timestamps[index]:
            return np.array(samples[index][1:])
        if index == 0 or index == len(timestamps) or timestamps[index] - timestamps[index - 1] > 80:
            return None
        previous, current = (np.array(samples[i][1:]) for i in (index - 1, index))
        change = current - previous
        change[3] = (change[3] + np.pi) % (2 * np.pi) - np.pi
        fraction = (time - timestamps[index - 1]) / (timestamps[index] - timestamps[index - 1])
        return previous + fraction * change

    with phase_csv.open(newline="", encoding="utf-8") as source, output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("halfstep", "start_ms", "end_ms", "duration_ms", "body_dx_m", "body_dy_m", "dyaw_rad", "valid"))
        start = None
        for row in csv.DictReader(source):
            if int(row["boot_index"]) != clock["boot_index"]:
                continue
            phase, event, time = (int(row[key]) for key in ("phase", "event", "time_ms"))
            if phase == 0 and event == 1:
                start = row["halfstep"], time
            if phase != 2 or event != 0 or start is None or start[0] != row["halfstep"]:
                continue
            halfstep, since = start
            start = None
            initial, final = interpolate(since), interpolate(time)
            details = ("", "", "", 0)
            if initial is not None and final is not None:
                x, y, _, yaw = final - initial
                heading = initial[3]
                details = (x * np.cos(heading) + y * np.sin(heading), y * np.cos(heading) - x * np.sin(heading),
                           (yaw + np.pi) % (2 * np.pi) - np.pi, 1)
            writer.writerow((halfstep, since, time, time - since, *details))


def analyze(video, config, output, sync_csv=None, allow_cfr=False, phase_csv=None):
    matrix, distortion = camera_values(config)
    ground = ground_pose(config, matrix, distortion)
    square = tag_points(config["tag_black_border_m"])
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), parameters)
    windows = config.get("led_windows", []) if sync_csv else []
    led_data = [([], []) for _ in windows]
    capture = cv2.VideoCapture(str(video))
    fps = capture.get(cv2.CAP_PROP_FPS)
    rows = []
    if not capture.isOpened() or not np.isfinite(fps) or fps <= 0:
        capture.release()
        raise ValueError("video could not be opened or has invalid FPS")
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            height, width = frame.shape[:2]
            if [width, height] != config["image_size_px"]:
                raise ValueError("video size differs from camera calibration")
            index = len(rows)
            timestamp = index / fps if allow_cfr else capture.get(cv2.CAP_PROP_POS_MSEC) / 1000
            if not np.isfinite(timestamp) or (rows and timestamp <= rows[-1][1]):
                raise ValueError("video timestamps are not monotonic; transcode or use --constant-fps only for CFR footage")
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = detector.detectMarkers(gray)
            matches = np.flatnonzero(ids.ravel() == config.get("tag_id", 0)) if ids is not None else []
            pose = body_pose(corners[matches[0]], config, square, matrix, distortion, ground) if len(matches) == 1 else None
            rows.append((index, timestamp, pose))
            for window, (times, brightness) in zip(windows, led_data):
                start, end = window["time_s"]
                if start <= timestamp <= end:
                    x, y, w, h = window["roi_px"]
                    if min(x, y) < 0 or min(w, h) <= 0 or x + w > width or y + h > height:
                        raise ValueError("LED ROI outside video")
                    times.append(timestamp)
                    brightness.append(float(np.percentile(gray[y:y + h, x:x + w], 85)))
    finally:
        capture.release()
    if not rows:
        raise ValueError("video contains no decodable frames")
    clock = fit_clock(windows, led_data, sync_csv, fps) if sync_csv else None
    if phase_csv and clock is None:
        raise ValueError("phase deltas require --sync")
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("frame", "video_time_s", "mcu_time_ms", "x_m", "y_m", "z_m", "yaw_rad", "detection_valid", "tag_reprojection_px"))
        for index, timestamp, pose in rows:
            mcu = timestamp * clock["mcu_ms_per_video_s"] + clock["offset_ms"] if clock else ""
            if pose is None:
                writer.writerow((index, timestamp, mcu, "", "", "", "", 0, ""))
            else:
                residual, x, y, z, yaw = pose
                writer.writerow((index, timestamp, mcu, x, y, z, yaw, 1, residual))
    summary = {"fps": fps, "timestamp_source": "frame/fps" if allow_cfr else "video presentation time",
               "frames": len(rows), "valid_poses": sum(pose is not None for _, _, pose in rows),
               "ground_reprojection_px": ground[2], "clock": clock}
    output.with_suffix(".json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    if phase_csv:
        phase_deltas(rows, clock, phase_csv, output.with_name(f"{output.stem}-halfsteps.csv"))
    return summary


def calibrate(images, columns, rows, square_m):
    if columns < 3 or rows < 3 or square_m <= 0:
        raise ValueError("use a measured checkerboard with at least 3×3 inner corners")
    grid = np.zeros((columns * rows, 3), np.float32)
    grid[:, :2] = np.mgrid[:columns, :rows].T.reshape(-1, 2) * square_m
    pixels = []
    size = None
    for name in images:
        image = cv2.imread(str(name), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f"cannot read {name}")
        if size is not None and size != image.shape[::-1]:
            raise ValueError("checkerboard images differ in resolution")
        size = image.shape[::-1]
        found, centers = cv2.findChessboardCornersSB(image, (columns, rows))
        if found:
            pixels.append(centers)
    if len(pixels) < 8:
        raise ValueError("at least eight successful checkerboard views are required")
    rms, matrix, distortion, _, _ = cv2.calibrateCamera([grid] * len(pixels), pixels, size, None, None)
    return dict(camera_matrix=matrix.tolist(), distortion=distortion.ravel().tolist(), image_size_px=list(size),
                checkerboard_views=len(pixels), checkerboard_rms_px=float(rms))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="mode", required=True)
    pose = subparsers.add_parser("pose")
    pose.add_argument("video", type=Path)
    pose.add_argument("--calibration", type=Path, required=True)
    pose.add_argument("--sync", type=Path)
    pose.add_argument("--phases", type=Path)
    pose.add_argument("--output", type=Path, required=True)
    pose.add_argument("--constant-fps", action="store_true")
    camera = subparsers.add_parser("intrinsics")
    camera.add_argument("images", nargs="+", type=Path)
    camera.add_argument("--columns", type=int, required=True)
    camera.add_argument("--rows", type=int, required=True)
    camera.add_argument("--square-m", type=float, required=True)
    camera.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.mode == "pose":
        config = json.loads(args.calibration.read_text(encoding="utf-8-sig"))
        print(json.dumps(analyze(args.video, config, args.output, args.sync, args.constant_fps, args.phases), indent=2))
    else:
        result = calibrate(args.images, args.columns, args.rows, args.square_m)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
