"""Sample v16 tripod targets against the CAD case, bracket, and foot solids."""

import argparse
from collections import Counter
from functools import lru_cache
from itertools import combinations
import json
import math
from pathlib import Path

import numpy as np

from lab_cad import HIP_HEIGHT, KNEE_HEIGHT, assembly, home_ground_shift, home_legs


TICK_DEG = 300 / 1023
TRIPODS = np.arange(6) % 2
HIP_SIGN = np.array([-1, -1, -1, 1, 1, 1])
MODES = {"walk": (30, 30), "arc_left": (6, 42), "arc_right": (42, 6),
         "pivot_left": (56, -56), "pivot_right": (-56, 56)}


def states():
    yield "HOME", "land", np.zeros((6, 2))
    for mode, (left, right) in MODES.items():
        stride = np.repeat([left, right], 3) * HIP_SIGN
        for tripod in (0, 1):
            lifting = TRIPODS == tripod
            hip = np.where(lifting, stride, -stride)
            knee = np.where(lifting, -42, 0)
            start = np.column_stack((-hip, np.zeros(6)))
            lift = np.column_stack((-hip, knee))
            sweep = np.column_stack((hip, knee))
            land = np.column_stack((hip, np.zeros(6)))
            for phase, before, after in (("lift", start, lift), ("sweep", lift, sweep), ("land", sweep, land)):
                for fraction in np.linspace(0, 1, 5):
                    yield f"{mode}/{tripod}", phase, (before + (after - before) * fraction) * TICK_DEG


def scan(reference, skeleton=None):
    home_knee = -17
    shift = home_ground_shift(home_knee)
    legs = home_legs(skeleton)
    parts = {item.name: item.obj for item in assembly(reference, home_knee, legs).children}
    layout = {}
    pivots = {}
    for i, (leg, hip_id, knee_id, x, y, yaw) in enumerate(legs):
        a = math.radians(yaw)
        hip = np.array([x, y, HIP_HEIGHT + shift])
        knee = np.array([x + 60 * math.cos(a), y + 60 * math.sin(a), KNEE_HEIGHT + shift])
        pivots[i] = hip, knee, knee + [-math.sin(a), math.cos(a), 0]
        layout[f"AX12A_hip_ID{hip_id}"] = i, 0
        for suffix in ("hip_fork_photo_fit", "connector_photo_fit", "knee_F2_candidate"):
            layout[f"{leg}_{suffix}"] = i, 1
        for name in (f"AX12A_knee_ID{knee_id}", f"{leg}_white_foot_photo_fit", f"{leg}_edge_contact_pad"):
            layout[name] = i, 2
    layout["chassis_photo_envelope"] = -1, 0

    @lru_cache(maxsize=None)
    def pose(name, hip_deg, knee_deg):
        i, stage = layout[name]
        shape = parts[name]
        if stage:
            hip, knee, axis_point = pivots[i]
            if stage == 2 and knee_deg:
                shape = shape.rotate(knee.tolist(), axis_point.tolist(), knee_deg)
            if hip_deg:
                shape = shape.rotate(hip.tolist(), (hip + [0, 0, 1]).tolist(), hip_deg)
        b = shape.BoundingBox()
        return shape, (b.xmin, b.ymin, b.zmin), (b.xmax, b.ymax, b.zmax)

    @lru_cache(maxsize=None)
    def overlap(a, ah, ak, b, bh, bk):
        first, lower_a, upper_a = pose(a, ah, ak)
        second, lower_b, upper_b = pose(b, bh, bk)
        if any(min(x, y) - max(lo, hi) < 1e-6
               for x, y, lo, hi in zip(upper_a, upper_b, lower_a, lower_b)):
            return 0
        return first.intersect(second).Volume()

    def angles(name, joint_degrees):
        index, stage = layout[name]
        if not stage:
            return 0, 0
        hip, knee = joint_degrees[index]
        return round(float(hip), 7), round(float(knee), 7) if stage == 2 else 0

    pairs = [(a, b) for a, b in combinations(layout, 2)
             if not (layout[a][1] == layout[b][1] == 0 or layout[a] == layout[b])]
    findings = {}
    counts = Counter()
    total = 0
    for case, phase, degrees in states():
        total += 1
        for a, b in pairs:
            amount = overlap(a, *angles(a, degrees), b, *angles(b, degrees))
            if amount <= 1:
                continue
            if layout[a][0] == -1 or layout[b][0] == -1:
                group = "chassis"
            else:
                group = "same_leg" if layout[a][0] == layout[b][0] else "cross_leg"
            counts[group] += 1
            record = findings.setdefault((a, b), {"group": group, "parts": [a, b], "home_mm3": 0, "max_mm3": 0})
            if case == "HOME":
                record["home_mm3"] = round(amount, 3)
            if amount > record["max_mm3"]:
                record.update(max_mm3=round(amount, 3), case=case, phase=phase)
    return {"poses": total, "sample_count_per_phase": 5, "volume_threshold_mm3": 1, "pair_hits": dict(counts),
            "findings": sorted(findings.values(), key=lambda item: -item["max_mm3"])}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--home-skeleton", type=Path)
    args = parser.parse_args()
    result = scan(args.reference, args.home_skeleton)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print({key: result[key] for key in ("poses", "pair_hits")})
    print(f"{len(result['findings'])} unique collision pairs")
