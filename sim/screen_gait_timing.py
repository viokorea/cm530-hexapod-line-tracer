"""Screen v16 residual gait timing and pivot amplitude on the frozen Twin."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from functools import partial
from itertools import product
import json
from pathlib import Path
from statistics import mean

import numpy as np

from controller import LineController
from frozen_ppo import FieldTrial, ResidualEnv, summarize
from learning import policy_cases
from physics_study import dump


@dataclass(frozen=True)
class Setting:
    stride: int = 32
    lift_ms: int = 70
    land_ms: int = 70
    settle_ms: int = 25
    pivot_ticks: int = 56


SETTINGS = {
    "current": Setting(),
    "stride30": Setting(stride=30),
    "stride34": Setting(stride=34),
    "settle15": Setting(settle_ms=15),
    "lift60": Setting(lift_ms=60),
    "land60": Setting(land_ms=60),
    "both60": Setting(lift_ms=60, land_ms=60),
    "pivot48": Setting(pivot_ticks=48),
    "pivot40": Setting(pivot_ticks=40),
    "fast-pivot48": Setting(lift_ms=60, land_ms=60, settle_ms=15, pivot_ticks=48),
    "fast-pivot48-stride30": Setting(stride=30, lift_ms=60, land_ms=60, settle_ms=15, pivot_ticks=48),
}
DEV = list(product(("nominal", "pad", "rf-noise", "forced-loss"), ("straight", "corner"), (951, 952)))
CHECK = list(product(("nominal", "pad", "rf-noise", "forced-loss"), ("straight", "corner", "mixed"), (971, 972)))


class PivotController(LineController):
    def __init__(self, stride, pivot_ticks):
        super().__init__(stride)
        self.pivot_ticks = pivot_ticks

    def pivot(self, direction):
        state, travel = super().pivot(direction)
        if travel is not None:
            travel = (direction * self.pivot_ticks, -direction * self.pivot_ticks)
        return state, travel


def make_trial(track, gait, seed, *, cpg, models, condition, pivot_ticks, calibration=None, trial_class=FieldTrial):
    trial = trial_class(track, gait, seed, models=models, condition=condition, cpg=cpg)
    trial.controller = PivotController(gait.stride, pivot_ticks)
    if calibration is not None:
        trial.white, trial.dark = (np.asarray(channel_pair) for channel_pair in calibration)
    return trial


def evaluate(name, *, source, cases, scale, setting=None, models=None, calibration=None, trial_class=FieldTrial):
    setting = setting or SETTINGS[name]
    actor = json.loads((source / "residual-43/actor.json").read_text())
    layers = [(np.asarray(layer["weight"], np.float32), np.asarray(layer["bias"], np.float32))
              for layer in actor["layers"]]

    def predict(observation):
        for weights, bias in layers[:-1]:
            observation = np.maximum(weights @ observation + bias, 0)
        weights, bias = layers[-1]
        return np.clip(weights @ observation + bias, -1, 1)

    rows = []
    for condition in dict.fromkeys(case[0] for case in cases):
        group = [(track, seed, direction[0] if direction else bool(seed % 2))
                 for domain, track, seed, *direction in cases if domain == condition]
        factory = partial(make_trial, models=models or source / "models", condition=condition,
                          pivot_ticks=setting.pivot_ticks, calibration=calibration, trial_class=trial_class)
        env = ResidualEnv(factory)
        env.gait = replace(env.gait, stride=setting.stride, lift_wait=setting.lift_ms / 1000,
                           land_wait=setting.land_ms / 1000, sweep_settle=setting.settle_ms / 1000)
        try:
            rows.extend({"condition": condition, **row} for row in policy_cases(env, predict, group, scale))
        finally:
            env.close()

    summary = summarize(rows)
    straight = [row for row in rows if row["track"] == "straight" and row["condition"] != "forced-loss"]
    summary["straight_corner_commands"] = sum(row["corner_half_steps"] for row in straight)
    summary["straight_line_losses"] = sum(row["line_losses"] for row in straight)
    step_times = [row["sim_seconds"] / row["half_steps"] for row in rows if row["half_steps"]]
    summary["mean_half_step_ms"] = 1000 * mean(step_times) if step_times else None
    summary["mean_peak_tilt_deg"] = float(np.rad2deg(np.arccos(np.clip(
        [row["min_upright_cosine"] for row in rows], -1, 1))).mean())
    print(name, summary["finished"], "/", len(rows), round(summary["penalized_time_s"], 1),
          "s, straight pivots", summary["straight_corner_commands"], "stops", summary["feedback_stops"], flush=True)
    return {"summary": summary, "trials": rows}


def rank(result):
    summary = result["summary"]
    return (summary["feedback_stops"] + summary["falls"], -summary["finished"],
            summary["straight_corner_commands"], summary["penalized_time_s"])


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--workers", default=8, type=int)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        develop = partial(evaluate, source=args.source, cases=DEV, scale=(.75, .66))
        development = dict(zip(SETTINGS, pool.map(develop, SETTINGS)))
        dump(args.output / "development.json", development)
        finalists = ["current", *sorted((name for name in SETTINGS if name != "current"),
                                        key=lambda name: rank(development[name]))[:3]]
        validate = partial(evaluate, source=args.source, cases=CHECK, scale=(.77, .69))
        validation = dict(zip(finalists, pool.map(validate, finalists)))
    dump(args.output / "validation.json", validation)


if __name__ == "__main__":
    main()
