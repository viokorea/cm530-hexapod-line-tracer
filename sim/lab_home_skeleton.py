"""Extract the six powered HOME hip axes and projected leg directions from the top photo."""

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np


# Landmark seeds on the 750 x 1000 EXIF-upright frame. Each distal opening
# is on the same white fork as its hip pivot. The knee pixel is extrapolated.
SEEDS = {
    "LF": ((270, 446), (249, 417)),
    "LM": ((224, 557), (180, 556)),
    "LR": ((260, 674), (231, 704)),
    "RR": ((470, 679), (494, 721)),
    "RM": ((514, 564), (551, 566)),
    "RF": ((471, 449), (493, 422)),
}
KNEE_CASE_SEEDS = [(223, 393), (150, 557), (214, 734),
                   (514, 738), (585, 567), (510, 398)]

# Opposing fastener centers on the two clearly visible middle horns (16 mm).
PITCH_PAIRS = [((208, 557), (238, 557)), ((224, 542), (223, 572)),
               ((514, 549), (514, 579))]
V9_YAW = np.array([56, 90, 124, -124, -90, -56])


def find_pivot(gray, seed):
    x, y = seed
    crop = gray[y-13:y+14, x-13:x+14]
    scaled = cv2.resize(crop, None, fx=4, fy=4, interpolation=cv2.INTER_CUBIC)
    circles = cv2.HoughCircles(cv2.GaussianBlur(scaled, (5, 5), 0), cv2.HOUGH_GRADIENT,
                               dp=1.1, minDist=9, param1=85, param2=19, minRadius=20, maxRadius=38)
    if circles is None:
        raise ValueError(f"No round hip pivot near {seed}")
    hits = circles[0, :, :2] / 4 + (x-13, y-13)
    distance = np.linalg.norm(hits - seed, axis=1)
    if min(distance) > 4:
        raise ValueError(f"No round hip pivot within four pixels of {seed}")
    return hits[np.argmin(distance)]


def find_case_proxy(gray, seed):
    x, y = seed
    crop = gray[y-26:y+27, x-26:x+27]
    mask = cv2.threshold(crop, 110, 255, cv2.THRESH_BINARY_INV)[1]
    count, labels, _, _ = cv2.connectedComponentsWithStats(mask)
    component = labels[26, 26]
    if component == 0 or count < 2:
        raise ValueError(f"Knee case not visible near {seed}")
    points = np.column_stack(np.where(labels == component))[:, ::-1].astype(np.float32)
    if len(points) < 250:
        raise ValueError(f"Knee case is too small near {seed}")
    return np.array(cv2.minAreaRect(points)[0]) + (x-26, y-26)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("photo", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    frame = cv2.imread(str(args.photo), cv2.IMREAD_COLOR)
    if frame is None or abs(frame.shape[1] / frame.shape[0] - 0.75) > 0.02:
        raise ValueError("Expected the upright Lab-01 top HOME image")
    frame = cv2.resize(frame, (750, 1000), interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    points = np.array([find_pivot(gray, seed) for seed, _ in SEEDS.values()])
    knee_proxy = np.array([find_case_proxy(gray, seed) for seed in KNEE_CASE_SEEDS])
    openings = np.array([opening for _, opening in SEEDS.values()])
    direction = openings - points
    scale = float(np.median([np.linalg.norm(np.subtract(b, a)) / 16 for a, b in PITCH_PAIRS]))
    origin = (points[1] + points[4]) / 2
    left = points[1] - points[4]
    left /= np.linalg.norm(left)
    forward = np.array([-left[1], left[0]])
    axes = np.column_stack((forward, left))
    anchors = (points - origin) @ axes / scale
    direction_forward, direction_left = (direction @ axes).T
    angles = np.degrees(np.arctan2(direction_left, direction_forward))
    case_offsets = (knee_proxy - points) @ axes / scale
    case_yaw = np.degrees(np.arctan2(case_offsets[:, 1], case_offsets[:, 0]))
    case_mirrored = (case_yaw[:3] - case_yaw[[5, 4, 3]]) / 2
    mirrored = (angles[:3] - angles[[5, 4, 3]]) / 2
    knees = points + direction / np.linalg.norm(direction, axis=1)[:, None] * (60 * scale)
    for leg, pivot, opening, knee, proxy in zip(SEEDS, points, openings, knees, knee_proxy):
        xy = lambda p: tuple(np.rint(p).astype(int))
        cv2.line(frame, xy(pivot), xy(proxy), (28, 220, 70), 2, cv2.LINE_AA)
        cv2.line(frame, xy(proxy), xy(knee), (255, 205, 110), 1, cv2.LINE_AA)
        cv2.circle(frame, xy(pivot), 5, (0, 208, 255), 2)
        cv2.circle(frame, xy(opening), 3, (255, 170, 0), 1)
        cv2.circle(frame, xy(proxy), 4, (28, 220, 70), 2)
        cv2.circle(frame, xy(knee), 4, (255, 205, 110), 1)
        cv2.putText(frame, leg, xy(pivot + (8, -7)), cv2.FONT_HERSHEY_SIMPLEX, .48, (21, 27, 36), 3)
        cv2.putText(frame, leg, xy(pivot + (8, -7)), cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 255, 255), 1)
    for i, line in enumerate(("Yellow: detected hip pivots", "Blue: fork-opening landmarks",
                              "Green: knee case proxy | pale: 60 mm projection")):
        cv2.putText(frame, line, (140, 352 + 19 * i), cv2.FONT_HERSHEY_SIMPLEX, .47, (12, 28, 32), 1)
    cv2.imwrite(str(args.output / "home-openCV-skeleton.jpg"), frame[327:821, 115:632])
    result = {"knee_case_proxy_px": dict(zip(SEEDS, knee_proxy.tolist())),
              "knee_case_proxy_offsets_mm": dict(zip(SEEDS, np.round(np.linalg.norm(case_offsets, axis=1), 2).tolist())),
              "knee_case_proxy_yaw_deg": dict(zip(SEEDS, np.round(case_yaw, 2).tolist())),
              "knee_case_proxy_symmetric_left_yaw_deg": np.round(case_mirrored, 2).tolist(),
              "normalized_image_px": [750, 1000], "scale_px_per_mm_approximate": scale,
              "origin_px": origin.tolist(), "observed_hip_centers_px": dict(zip(SEEDS, points.tolist())),
              "manual_fork_openings_px": dict(zip(SEEDS, openings.tolist())),
              "projected_hip_xyz_mm_xy_only": dict(zip(SEEDS, np.round(anchors, 2).tolist())),
              "estimated_leg_yaw_deg": dict(zip(SEEDS, np.round(angles, 2).tolist())),
              "symmetric_left_yaw_deg": np.round(mirrored, 2).tolist(),
              "v9_yaw_deg": V9_YAW.tolist(),
              "knee_marks": "projected 60 mm from detected hips along visually seeded fork openings; not a measured knee location"}
    (args.output / "home-skeleton.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
