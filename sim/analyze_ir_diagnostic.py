"""Summarize CM-530 spin and straight IR captures from a picocom log."""

from __future__ import annotations

from argparse import ArgumentParser
from collections import Counter
from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
import re
from statistics import median


PAIR = r"(\d+)/(\d+)"
ACTIVE = re.compile(r"IR active WHITE I/IV=" + PAIR + r" BLACK I/IV=" + PAIR)
WHITE = re.compile(r"^WHITE I/IV=" + PAIR)
BLACK = re.compile(r"^BLACK I/IV=" + PAIR)
ROW = re.compile(r"^(\d+),([\w]+),([\w]+),([\w]+),(\d+),(\d+)$")
TRACK = re.compile(r"TRACK ADC I/IV=" + PAIR + r" dark% I/IV=" + PAIR + r" stride L/R=" + PAIR)
HEADER = "sample,position,motion,phase,ir_I,ir_IV"


@dataclass
class Burst:
    calibration: tuple | None
    left_port: str
    rows: list = field(default_factory=list)


def classify(i, iv, calibration):
    if calibration is None:
        return "uncalibrated"
    white_i, white_iv, black_i, black_iv = calibration
    dark_i = min(100, max(0, 100 * (white_i-i) // (white_i-black_i)))
    dark_iv = min(100, max(0, 100 * (white_iv-iv) // (white_iv-black_iv)))
    if max(dark_i, dark_iv) < 13:
        return "both_light"
    if min(dark_i, dark_iv) >= 70 and abs(dark_i-dark_iv) <= 22:
        return "both_dark"
    if dark_i-dark_iv > 14:
        return "i_darker"
    if dark_iv-dark_i > 14:
        return "iv_darker"
    return "similar"


def estimate_spin(rows, calibration):
    dark_windows = []
    for row in rows:
        if classify(row["i"], row["iv"], calibration) != "both_dark":
            continue
        sample = row["sample"]
        if not dark_windows or sample - dark_windows[-1][-1] > 2:
            dark_windows.append([])
        dark_windows[-1].append(sample)
    landmarks = [median(group) for group in dark_windows if len(group) >= 5]
    angle = None
    if len(landmarks) == 2 and landmarks[1] - landmarks[0] >= 10:
        # A single tape line provides an axis, so a repeated crossing is assumed to be a half-turn.
        angle = 180 * (rows[-1]["sample"] - rows[0]["sample"]) / (landmarks[1] - landmarks[0])
    return {"both_dark_landmarks": landmarks, "degrees_if_half_turn_between_landmarks": angle}


def summarize(burst):
    motions = {}
    for motion in dict.fromkeys(row["motion"] for row in burst.rows):
        rows = [row for row in burst.rows if row["motion"] == motion]
        bands = []
        for row in rows:
            value = classify(row["i"], row["iv"], burst.calibration)
            if not bands or value != bands[-1]["reading"]:
                bands.append({"first_sample": row["sample"], "reading": value, "samples": 0})
            bands[-1]["samples"] += 1
        counts = Counter()
        for band in bands:
            counts[band["reading"]] += band["samples"]
        motions[motion] = {"samples": len(rows), "median_i": median(r["i"] for r in rows),
                           "median_iv": median(r["iv"] for r in rows),
                           "reading_counts": dict(counts), "sequence": bands}
        if motion in ("turn_cw", "turn_ccw"):
            motions[motion]["spin_estimate"] = estimate_spin(rows, burst.calibration)
    return {**asdict(burst), "motions": motions}


def analyze(text):
    bursts = []
    current = None
    calibration = None
    staged_white = staged_black = None
    left_port = "IV"
    follow_votes = agrees = 0
    for line in text.splitlines():
        line = line.strip()
        if match := ACTIVE.search(line):
            calibration = tuple(map(int, match.groups()))
        elif match := WHITE.match(line):
            staged_white = tuple(map(int, match.groups()))
        elif match := BLACK.match(line):
            staged_black = tuple(map(int, match.groups()))
        elif "IR calibration applied" in line and staged_white and staged_black:
            calibration = staged_white + staged_black
        if calibration and (calibration[0] <= calibration[2] or calibration[1] <= calibration[3]):
            calibration = None
        if "Left IR = " in line:
            left_port = "IV" if "Left IR = IV" in line else "I"
        if HEADER in line:
            current = Burst(calibration, left_port)
            bursts.append(current)
        elif "IR capture stopped" in line:
            current = None
        elif current is not None and (match := ROW.fullmatch(line)):
            n, position, motion, phase, i, iv = match.groups()
            current.rows.append({"sample": int(n), "position": position, "motion": motion,
                                 "phase": phase, "i": int(i), "iv": int(iv)})
        if match := TRACK.search(line):
            _, _, di, div, left, right = map(int, match.groups())
            error = (di-div) if left_port == "IV" else (div-di)
            if abs(error) >= 18:
                follow_votes += 1
                agrees += int(error * (left-right) > 0)
    return {"bursts": [summarize(burst) for burst in bursts if burst.rows],
            "follow_with_asymmetric_readings": follow_votes, "follow_commands_with_expected_sign": agrees}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("console_log", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    report = analyze(args.console_log.read_text(errors="replace"))
    if args.output:
        args.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({**report, "bursts": [{k: v for k, v in burst.items() if k != "rows"}
                                          for burst in report["bursts"]]}, indent=2))


if __name__ == "__main__":
    main()
