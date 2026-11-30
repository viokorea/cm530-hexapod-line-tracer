"""Estimate per-joint response from timestamped AX-12A step tests."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

STEP_MS = 4
# AX-12A Moving Speed uses 0.111 rpm per unit in joint mode; 1023 ticks span 300°.
TICKS_PER_MS_PER_SPEED_UNIT = 0.111 * 6 * 1023 / 300 / 1000


def replay(timestamps, goals, speeds, initial, parameters, command_times=None):
    delay_ms, rate_scale, lag_ms = np.atleast_2d(parameters).T
    grid = np.arange(0, timestamps[-1] + STEP_MS, STEP_MS)
    source = np.searchsorted(timestamps if command_times is None else command_times,
                             grid[:, None] - delay_ms, side="right") - 1
    source = np.maximum(source, 0)
    alpha = -np.expm1(-STEP_MS / np.maximum(lag_ms, 1e-6))
    command = np.full(rate_scale.shape, initial, dtype=float)
    actual = command.copy()
    trajectory = np.empty(source.shape)
    trajectory[0] = actual
    for index, records in enumerate(source[:-1], start=1):
        limit = STEP_MS * speeds[records] * rate_scale * TICKS_PER_MS_PER_SPEED_UNIT
        command += np.clip(goals[records] - command, -limit, limit)
        actual += alpha * (command - actual)
        trajectory[index] = actual
    sample = timestamps / STEP_MS
    lower = sample.astype(int)
    fraction = sample[:, None] - lower[:, None]
    return trajectory[lower] + fraction * (trajectory[np.minimum(lower + 1, len(grid) - 1)] - trajectory[lower])


def fit(rows):
    data = np.asarray(sorted(rows), dtype=float)
    timestamps, goals, present, speeds = data[:, :4].T
    origin = timestamps[0]
    timestamps = timestamps - origin
    if len(timestamps) < 16 or np.any(np.diff(timestamps) <= 0) or np.ptp(goals) < 10:
        raise ValueError("provide at least 16 ordered distinct samples and a target change of at least 10 ticks")
    if np.any(~np.isfinite(data[:, :4])) or np.any(speeds < 1) or np.any(speeds > 1023):
        raise ValueError("all values must be finite and Moving Speed must be between 1 and 1023")
    command_times = None
    if data.shape[1] == 5:
        supplied = data[:, 4] - origin
        changes = np.r_[True, (np.diff(goals) != 0) | (np.diff(speeds) != 0)]
        command_times = np.where(np.isfinite(supplied[changes]), supplied[changes], timestamps[changes])
        if np.any(np.diff(command_times) <= 0) or np.any(command_times > timestamps[changes]):
            raise ValueError("goal_sent_ms must be monotonic and at or before the first corresponding read")
        goals, speeds = goals[changes], speeds[changes]
    candidates = np.stack(np.meshgrid(np.arange(0, 104, 4), np.arange(0.40, 1.21, 0.05),
                                      np.arange(0, 125, 10), indexing="ij"), axis=-1).reshape(-1, 3)
    best_loss = float("inf")
    for batch in np.array_split(candidates, int(np.ceil(len(candidates) / 256))):
        errors = replay(timestamps, goals, speeds, present[0], batch, command_times) - present[:, None]
        absolute = np.abs(errors)
        huber = np.where(absolute < 4, 0.5 * errors ** 2, 4 * (absolute - 2)).mean(axis=0)
        index = int(np.argmin(huber))
        if huber[index] < best_loss:
            best_loss = huber[index]
            delay, scale, lag = batch[index]
            rmse = float(np.sqrt(np.mean(errors[:, index] ** 2)))
    return {"samples": len(timestamps), "command_delay_ms": float(delay), "rate_scale": round(float(scale), 4),
            "position_lag_ms": float(lag), "rmse_ticks": rmse}


def synthetic():
    rng = np.random.default_rng(530)
    timestamps = np.arange(0, 1400, 8)
    goals = np.select([timestamps < 120, timestamps < 480, timestamps < 850], [500, 570, 455], default=525)
    speeds = np.where(timestamps < 480, 300, 420)
    expected = {"LF_hip": (24, 0.8, 30), "RF_hip": (40, 0.65, 50)}
    rows = {}
    for name, truth in expected.items():
        present = replay(timestamps, goals, speeds, goals[0], truth)[:, 0]
        present = np.rint(present + rng.normal(0, 0.8, len(timestamps)))
        present[0] = goals[0]
        rows[name] = list(zip(timestamps, goals, present, speeds))
    return rows, expected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--input", type=Path, help="CSV with time_ms,joint,goal_ticks,present_ticks,speed")
    source.add_argument("--synthetic", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("dist/sim/servo-fit.json"))
    args = parser.parse_args()
    if args.synthetic:
        groups, expected = synthetic()
    else:
        expected = None
        groups = {}
        with args.input.open(encoding="utf-8-sig", newline="") as stream:
            for row in csv.DictReader(stream):
                if row.get("valid", "1") == "0":
                    continue
                values = tuple(float(row[field]) for field in ("time_ms", "goal_ticks", "present_ticks", "speed"))
                if "goal_sent_ms" in row:
                    values += (float(row["goal_sent_ms"]) if row["goal_sent_ms"] else float("nan"),)
                groups.setdefault(row["joint"], []).append(values)
        if not groups:
            parser.error("input contains no joint samples")

    result = {"synthetic": args.synthetic, "expected_delay_scale_lag": expected,
              "joints": {joint: fit(rows) for joint, rows in groups.items()}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(result["joints"], indent=2))


if __name__ == "__main__":
    main()
