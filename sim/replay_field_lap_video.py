"""Extract AprilTag 0 and register a tracked lap to a reference camera frame."""
import argparse
from collections import Counter
import csv
from datetime import datetime
import json
from os.path import relpath
from pathlib import Path
import re
from urllib.parse import quote

import cv2
import numpy as np
from scipy.optimize import least_squares

from lab02_vision import detected
from reconstruct_field_track import measure, transform


def center(tag):
    return tag.mean(axis=0)


def tag_heading(tag):
    edge = (tag[1] - tag[0]) + (tag[2] - tag[3])
    return round(float(np.degrees(np.arctan2(edge[1], edge[0]))), 1)


def tag_detectors():
    family = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    family.maxCorrectionBits = 3
    detectors = []
    for method in (cv2.aruco.CORNER_REFINE_SUBPIX, cv2.aruco.CORNER_REFINE_APRILTAG):
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = method
        parameters.errorCorrectionRate = .7
        detectors.append(cv2.aruco.ArucoDetector(family, parameters))
    return detectors


def track_tag(before, after, square):
    mask = np.zeros_like(before)
    cv2.fillConvexPoly(mask, np.rint(square).astype(np.int32), 255)
    points = cv2.goodFeaturesToTrack(before, 30, .01, 3, mask=mask)
    if points is None or len(points) < 5:
        return None
    moved, ok, _ = cv2.calcOpticalFlowPyrLK(before, after, points, None)
    if moved is None:
        return None
    back, back_ok, _ = cv2.calcOpticalFlowPyrLK(after, before, moved, None)
    if back is None:
        return None
    valid = ok.ravel().astype(bool) & back_ok.ravel().astype(bool) & (np.linalg.norm(back-points, axis=2).ravel() < 1.5)
    if np.count_nonzero(valid) < 5:
        return None
    matrix, inliers = cv2.estimateAffinePartial2D(points[valid], moved[valid], ransacReprojThreshold=2)
    if matrix is None or np.count_nonzero(inliers) < 5 or not .75 < np.linalg.norm(matrix[:, 0]) < 1.3:
        return None
    candidate = cv2.transform(square.reshape(1, 4, 2), matrix)[0]
    return candidate if np.linalg.norm(center(candidate)-center(square)) < 40 else None


def fill_short_gaps(rows, grays, transforms):
    anchors = [None if row["tag"] is None else np.asarray(row["tag"], dtype=np.float32) for row in rows]
    best = {}
    for direction in (1, -1):
        previous, square, anchor = None, None, None
        for index in range(0, len(rows)) if direction > 0 else range(len(rows)-1, -1, -1):
            if anchors[index] is not None:
                square, anchor = anchors[index], index
            elif square is not None and abs(rows[index]["t"] - rows[anchor]["t"]) <= 1.25:
                square = track_tag(grays[previous], grays[index], square)
                age = abs(index-anchor)
                if square is not None and (index not in best or age < best[index][0]):
                    best[index] = age, square
            else:
                square = None
            previous = index
    for index, (_, square) in best.items():
        row, h = rows[index], transforms[index]
        row["tag"] = square.astype(float).round(1).tolist()
        row["source"] = "flow"
        if h is not None:
            tag = cv2.perspectiveTransform(square.reshape(1, 4, 2), h)[0]
            row["map"] = center(tag).astype(float).round(1).tolist()
            row["heading"] = tag_heading(tag)


def registration(points, descriptors, reference, matcher, width, height):
    if descriptors is None:
        return None, 0
    ref_points, ref_desc = reference
    pairs = [a for matches in matcher.knnMatch(descriptors, ref_desc, k=2) if len(matches) == 2
             for a, b in [matches] if a.distance < .72 * b.distance]
    if len(pairs) < 12:
        return None, 0
    source = np.float32([points[m.queryIdx].pt for m in pairs])
    target = np.float32([ref_points[m.trainIdx].pt for m in pairs])
    h, mask = cv2.findHomography(source, target, cv2.RANSAC, 2.5)
    if h is None:
        return None, 0
    support = target[mask.ravel().astype(bool)]
    if len(support) < 12 or np.any(np.ptp(support, axis=0) < [width * .25, height * .45]):
        return None, len(support)
    return h, len(support)


def floor_plane(tags, ids, width, height):
    # Four tags: TL, TR, BL, BR. Three tags: TL, TR, BR.
    corners = [tags[key] for key in ids]
    centers = np.float32([center(tag) for tag in corners])
    tag_edges = [float(np.linalg.norm(tag - np.roll(tag, 1, axis=0), axis=1).mean()) for tag in corners]
    pairs = ((0,1),(1,2)) if len(ids) == 3 else ((0,1),(2,3),(0,2),(1,3))
    spans = [float(np.linalg.norm(centers[a]-centers[b])) / np.mean([tag_edges[a], tag_edges[b]])
             for a,b in pairs]
    # Keep reference canvas size and use equal-sized printed tags to estimate its aspect ratio.
    aspect = spans[0]/spans[1] if len(ids) == 3 else np.mean(spans[:2])/np.mean(spans[2:])
    plot_width = min(width*.76, height*.72*aspect)
    plot_height = plot_width/aspect
    dx, dy = (width-plot_width)/2, (height-plot_height)/2
    target = np.float32([[dx,dy],[dx+plot_width,dy],[dx,dy+plot_height],[dx+plot_width,dy+plot_height]])
    if len(ids) == 3:
        anchors = target[[0,1,3]].astype(float) / width
        initial = np.vstack((cv2.getAffineTransform(centers / width, anchors.astype(np.float32)), [0,0,1])).ravel()[:8]
        squares = np.asarray(corners) / width

        def residual(params):
            matrix = np.r_[params[:8],1].reshape(3,3)
            mapped = transform(squares,matrix)
            lengths, cosines = measure(mapped)
            expected = anchors.copy()
            expected[1:,0] = expected[0,0] + np.exp(params[8])
            return np.r_[(mapped.mean(axis=1)-expected).ravel()/0.004,
                         (lengths-lengths.mean()).ravel()/0.003, cosines.ravel()/0.08]

        fit = least_squares(residual, np.r_[initial,np.log(plot_width/width)], loss="soft_l1", max_nfev=100)
        if not fit.success:
            raise ValueError("three-tag floor rectification did not converge")
        scale = np.diag([width,width,1.])
        center_x = (1-np.exp(fit.x[8]))/2 - anchors[0,0]
        shift = np.array([[1,0,center_x],[0,1,0],[0,0,1.]])
        return scale @ shift @ np.r_[fit.x[:8],1].reshape(3,3) @ np.linalg.inv(scale)
    return cv2.getPerspectiveTransform(centers, target)


def register_floor(tags, reference, width):
    shared = sorted(tags.keys() & reference.keys())
    if len(shared) < 2 or np.max(np.ptp([center(reference[key]) for key in shared], axis=0)) < width*.24:
        return None, 0
    h, mask = cv2.findHomography(np.concatenate([tags[key] for key in shared]),
                                 np.concatenate([reference[key] for key in shared]), cv2.RANSAC, 2.5)
    if h is None or int(mask.sum()) < 8 or np.count_nonzero(mask.reshape(-1,4).sum(axis=1) >= 3) < 2:
        return None, 0
    return h, int(mask.sum())


def extract(video, out, floor_ids=()):
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise ValueError(f"OpenCV could not open {video}")
    fps = cap.get(cv2.CAP_PROP_FPS)
    width, height = (int(cap.get(key)) for key in (cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT))
    feature = cv2.SIFT_create(nfeatures=1300)
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    rows, backgrounds, grays, transforms = [], [], [], []
    regular, alternate = tag_detectors()
    contrast = cv2.createCLAHE(2.0, (8, 8))
    ids_seen = Counter()
    reference = None
    floor_ref = {}
    rectify = np.eye(3)
    index = -1
    cv2.setNumThreads(2)

    def read_tags(gray, required=()):
        enhanced = contrast.apply(gray)
        tags = detected(enhanced, regular)
        for pixels in (gray, enhanced):
            if 0 in tags and all(key in tags for key in required):
                break
            for identity, corners in detected(pixels, alternate).items():
                tags.setdefault(identity, corners)
        return tags

    def static_features(gray, body):
        mask = np.full(gray.shape, 255, dtype=np.uint8)
        if body is not None:
            cv2.circle(mask, tuple(np.rint(center(body)).astype(int)), round(width * .20), 0, -1)
        return feature.detectAndCompute(gray, mask)

    try:
        if floor_ids:
            # The robot or an operator can cover a ground tag at time zero.
            for second in np.arange(0, 12.5, .5):
                cap.set(cv2.CAP_PROP_POS_FRAMES, round(second * fps))
                ok, frame = cap.read()
                if not ok:
                    break
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                tags = read_tags(gray, floor_ids)
                if all(key in tags for key in floor_ids):
                    floor_ref = {key: tags[key] for key in floor_ids}
                    rectify = floor_plane(floor_ref, floor_ids, width, height)
                    reference = static_features(gray, tags.get(0))
                    break
            if not floor_ref:
                raise ValueError("could not see all requested floor tags in the first 12 seconds")
            cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
        while cap.grab():
            index += 1
            if index % max(1, round(fps / 4)):
                continue
            ok, frame = cap.retrieve()
            if not ok:
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            tags = read_tags(gray)
            ids_seen.update(tags.keys())
            body = tags.get(0)
            h, inliers = register_floor(tags, floor_ref, width)
            if h is None:
                points, descriptors = static_features(gray, body)
            if reference is None and descriptors is not None:
                reference = (points, descriptors)
                h, inliers = np.eye(3), len(points)
                method = "reference"
            elif reference is not None:
                method = "floor_tags"
                if h is None:
                    h, inliers = registration(points, descriptors, reference, matcher, width, height)
                    method = "features"
            else:
                h, inliers = None, 0
                method = None
            if h is not None:
                h = rectify @ h
            if h is not None and len(rows) % 12 == 0:
                backgrounds.append(cv2.warpPerspective(gray, h, (width, height), borderValue=210))
            body_ref = None
            if h is not None and body is not None:
                body_ref = cv2.perspectiveTransform(body.reshape(1, 4, 2), h)[0]
            rows.append({"t": round(index / fps, 3), "ids": sorted(tags),
                         "tag": None if body is None else body.round(1).tolist(),
                         "source": None if body is None else "tag",
                         "map": None if body_ref is None else center(body_ref).round(1).tolist(),
                         "heading": None if body_ref is None else tag_heading(body_ref),
                         "inliers": inliers if h is not None else 0,
                         "registration": method if h is not None else None})
            grays.append(gray)
            transforms.append(h)
    finally:
        cap.release()
    fill_short_gaps(rows, grays, transforms)
    if not backgrounds or not any(row["map"] for row in rows):
        raise ValueError("could not stabilize any detections of body tag 0")
    background = np.median(np.stack(backgrounds), axis=0).astype(np.uint8)
    if not cv2.imwrite(str(out/"map.jpg"), background, [cv2.IMWRITE_JPEG_QUALITY, 92]):
        raise OSError("could not write map background")
    report = {"width": width, "height": height, "samples": rows, "ids": dict(sorted(ids_seen.items())),
              "body_detected": sum(row["source"] == "tag" for row in rows),
              "flow_tracked": sum(row["source"] == "flow" for row in rows),
              "floor_ids": list(floor_ids), "floor_registered": sum(r["registration"] == "floor_tags" for r in rows),
              "mapped": sum(row["map"] is not None for row in rows)}
    with (out/"trajectory.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("video_s", "tag_center_x_px", "tag_center_y_px", "map_x_ref_px", "map_y_ref_px",
                         "registration_inliers", "tag_ids", "source", "tag_heading_deg"))
        for row in rows:
            tag_xy = ("", "") if row["tag"] is None else center(np.asarray(row["tag"])).round(1)
            writer.writerow((row["t"], *tag_xy, *(row["map"] or ("", "")), row["inliers"],
                             " ".join(map(str, row["ids"])), row["source"], row["heading"]))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--label", help="Original video filename shown in the replay")
    parser.add_argument("--floor-tags", type=int, nargs="+", default=(), metavar="ID",
                        help="four IDs TL TR BL BR, or three IDs TL TR BR")
    parser.add_argument("--reuse", action="store_true", help="Update HTML from an existing trajectory.json")
    parser.add_argument("--lap-gate", type=float, nargs=3, metavar=("XMIN", "XMAX", "Y"))
    parser.add_argument("--logged-seconds", type=float, help="Manual lap time recorded in the field log")
    parser.add_argument("--inspect-at", type=float, help="Video time for the inspect button")
    parser.add_argument("--inspect-label", help="Label for the video marker")
    args = parser.parse_args()
    if args.floor_tags and len(args.floor_tags) not in (3,4):
        parser.error("--floor-tags requires three or four IDs")
    args.output.mkdir(parents=True, exist_ok=True)
    if args.reuse:
        report = json.loads((args.output/"trajectory.json").read_text(encoding="utf-8"))
    else:
        report = extract(args.video, args.output, args.floor_tags)
    report["source"] = args.label or args.video.name
    source_clock = re.match(r"^(\d{8}_\d{6})", report["source"])
    if source_clock:
        report["capture_time"] = datetime.strptime(source_clock[1], "%Y%m%d_%H%M%S").strftime("%Y-%m-%d %H:%M:%S")
    if args.logged_seconds is not None:
        report["logged_seconds"] = args.logged_seconds
    if args.inspect_at is not None:
        report["inspect_at"] = args.inspect_at
    if args.inspect_label:
        report["inspect_label"] = args.inspect_label
    report["has_decisions"] = (args.output/"decisions.csv").is_file()
    if args.lap_gate:
        xmin, xmax, y = args.lap_gate
        crossings = []
        rows = report["samples"]
        for before, after in zip(rows, rows[1:]):
            if before["map"] is None or after["map"] is None:
                continue
            x1, y1 = before["map"]
            x2, y2 = after["map"]
            if y2 < y <= y1:
                fraction = (y-y1)/(y2-y1)
                if xmin <= x1+(x2-x1)*fraction <= xmax:
                    crossings.append(before["t"] + (after["t"]-before["t"])*fraction)
        if not crossings or crossings[-1]-crossings[0] < 15:
            parser.error("the lap gate did not record two separated crossings")
        report["lap"] = {"gate": args.lap_gate, "start": crossings[0], "finish": crossings[-1],
                         "seconds": crossings[-1]-crossings[0]}
    (args.output/"trajectory.json").write_text(json.dumps(report, separators=(",", ":")), encoding="utf-8")
    page = Path(__file__).with_name("field_lap_video.html").read_text(encoding="utf-8")
    video = args.video.resolve()
    output = args.output.resolve()
    url = quote(Path(relpath(video, output)).as_posix()) if output.drive == video.drive else video.as_uri()
    name = json.dumps(url)
    payload = json.dumps(report, separators=(",", ":")).replace("<", "\\u003c")
    (args.output/"index.html").write_text(page.replace("__TRAJECTORY__", payload).replace("__VIDEO__", name),
                                         encoding="utf-8")
    print(f"Tag 0: {report['body_detected']}/{len(report['samples'])}; stabilized: {report['mapped']}; IDs: {report['ids']}")


if __name__ == "__main__":
    main()
