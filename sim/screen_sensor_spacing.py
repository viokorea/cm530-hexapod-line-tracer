"""Sweep the optical center spacing at the measured B and extreme calibrations."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import partial
from itertools import product
from pathlib import Path
from statistics import mean

import numpy as np

from frozen_ppo import FieldTrial
from physics_study import dump
from screen_gait_timing import Setting, evaluate
from screen_home_lap import models_for


SPACINGS = (14, 18, 22, 26, 29, 34, 40, 46)
POSTURES = {
    "b": (-12, Setting(), ((309, 323), (180, 217))),
    "extreme": (-116, replace(Setting(), stride=36, land_ms=65), ((710, 725), (459, 406))),
}
DEVELOP = list(product(("nominal", "pad", "rf-noise"), ("straight", "corner"), (1211,), (False, True)))
AUDIT = list(product(("nominal", "pad", "rf-noise", "forced-loss"),
                     ("straight", "corner", "mixed"), (1223,), (False, True)))


class WeavingTrial(FieldTrial):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.trajectory = []

    def record_motion(self, time_limit):
        super().record_motion(time_limit)
        info = self.env._info()
        self.trajectory.append((self.elapsed, info["y"], info["yaw"]))

    def result(self):
        result = super().result()
        if len(self.trajectory) < 3:
            return {**result, "detrended_y_mm": None, "yaw_path_deg_per_s": None}
        elapsed, lateral, yaw = np.asarray(self.trajectory).T
        trend = np.polynomial.polynomial.polyval(elapsed, np.polynomial.polynomial.polyfit(elapsed, lateral, 1))
        rms = float(np.sqrt(np.mean((lateral-trend)**2)) * 1000)
        turn_rate = float(np.rad2deg(np.abs(np.diff(np.unwrap(yaw))).sum()) / (elapsed[-1] - elapsed[0]))
        return {**result, "detrended_y_mm": rms, "yaw_path_deg_per_s": turn_rate}


def trial_summary(option, *, models, source, cases, scale, trial_class=WeavingTrial):
    name, spacing = option
    _, gait, calibration = POSTURES[name]
    result = evaluate(f"{name} IR {spacing} mm", source=source, cases=cases, scale=scale,
                      setting=gait, models=models[option], calibration=calibration,
                      trial_class=trial_class)
    straight = [r for r in result["trials"] if r["track"] == "straight" and r["condition"] != "forced-loss"]
    metrics = result["summary"]
    metrics["straight_mean_rms_mm"] = mean(r["detrended_y_mm"] for r in straight
                                          if r["detrended_y_mm"] is not None)
    metrics["straight_yaw_deg_per_s"] = mean(r["yaw_path_deg_per_s"] for r in straight
                                           if r["yaw_path_deg_per_s"] is not None)
    metrics["straight_pivots_per_100"] = (100 * sum(r["corner_half_steps"] for r in straight)
                                         / sum(r["half_steps"] for r in straight))
    metrics["straight_finishes"] = sum(r["outcome"] == "finished" for r in straight)
    return {"posture": name, "spacing_mm": spacing, **result}


def rank(row):
    values = row["summary"]
    return (values["feedback_stops"] + values["falls"], -values["finished"],
            -values["straight_finishes"], values["straight_pivots_per_100"],
            values["straight_mean_rms_mm"], values["penalized_time_s"])


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("workers must be positive")
    args.output.mkdir(parents=True)
    options = list(product(POSTURES, SPACINGS))
    models = {(name, spacing): models_for(args.source / "models", args.output / f"{name}-{spacing}",
                                           POSTURES[name][0], spacing) for name, spacing in options}
    run = partial(trial_summary, source=args.source, models=models)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        development = dict(zip(options, pool.map(partial(run, cases=DEVELOP, scale=(.76, .68)), options)))
        dump(args.output / "development.json", list(development.values()))
        finals = []
        for name in POSTURES:
            group = [option for option in options if option[0] == name]
            finals.extend([(name, 29), *sorted(group, key=lambda option: rank(development[option]))[:3]])
        validation = list(pool.map(partial(run, cases=AUDIT, scale=(.80, .71)), dict.fromkeys(finals)))
    dump(args.output / "validation.json", validation)


if __name__ == "__main__":
    main()
