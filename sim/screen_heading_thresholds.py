"""Measure B's heading recovery at different steering and corner thresholds."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from itertools import product
from pathlib import Path
from statistics import mean

import mujoco
import numpy as np

from physics_study import dump
from screen_gait_timing import evaluate
from screen_home_lap import models_for
from screen_sensor_spacing import POSTURES, WeavingTrial


THRESHOLDS = ((14, 18, 32, 16), (10, 18, 32, 16), (18, 22, 32, 16),
              (22, 26, 32, 16), (14, 18, 44, 14), (18, 22, 44, 14))
HEADINGS = (10, 25, 55)
DEV = (("nominal", "straight"), ("nominal", "corner"), ("pad", "corner"))
AUDIT = (("nominal", "straight"), ("pad", "straight"), ("rf-noise", "corner"), ("pad", "mixed"))


class HeadingTrial(WeavingTrial):
    def __init__(self, *args, heading, thresholds, **kwargs):
        super().__init__(*args, **kwargs)
        self.thresholds = thresholds
        radians = np.deg2rad(heading)
        data = self.env.data
        data.qpos[0] = .075
        data.qpos[1] = 0
        data.qpos[3:7] = [np.cos(radians/2), 0, 0, np.sin(radians/2)]
        data.qvel[:6] = 0
        mujoco.mj_forward(self.env.model, data)
        self.position = data.qpos[:2].copy()
        self.segment, self.progress, self.lateral = self.track.progress(self.position, 0)
        self.initial_progress = self.max_progress = self.progress
        self.aligned_at = None

    def step(self, time_limit, adjustment=(0, 0, 1)):
        if self.half_steps == 0:
            (self.controller.steering_deadband, self.controller.direction_threshold,
             self.controller.edge_dark, self.controller.edge_light) = self.thresholds
        super().step(time_limit, adjustment)

    def record_motion(self, time_limit):
        super().record_motion(time_limit)
        direction = self.track.directions[self.segment]
        tangent = np.arctan2(direction[1], direction[0])
        error = self.env._info()["yaw"] - tangent
        error = np.arctan2(np.sin(error), np.cos(error))
        if (self.aligned_at is None and self.progress - self.initial_progress >= .15
                and self.lateral <= .035 and abs(error) <= np.deg2rad(12)):
            self.aligned_at = self.elapsed

    def result(self):
        return {**super().result(), "aligned_at_s": self.aligned_at}


def run(thresholds, *, source, model, suite, seed, spacing):
    _, gait, adc = POSTURES["b"]
    rows = []
    for heading, sign in product(HEADINGS, (-1, 1)):
        trial = partial(HeadingTrial, heading=heading*sign, thresholds=thresholds)
        cases = [(condition, track, seed, sign < 0) for condition, track in suite]
        result = evaluate(f"IR {spacing} thresholds {thresholds} start {heading*sign:+}",
                          source=source, cases=cases, scale=(.80,.71), setting=gait,
                          models=model, calibration=adc, trial_class=trial)
        rows.extend({"heading_deg": heading*sign, **row} for row in result["trials"])
    alignments = [r["aligned_at_s"] for r in rows if r["aligned_at_s"] is not None]
    return {"thresholds": thresholds, "spacing_mm": spacing, "trials": rows, "summary": {
        "aligned": len(alignments), "aligned_at_55": sum(abs(r["heading_deg"]) == 55 for r in rows
                                                        if r["aligned_at_s"] is not None),
        "finishes": sum(r["outcome"] == "finished" for r in rows),
        "faults": sum(r["outcome"] in ("fallen","feedback_stop") for r in rows),
        "mean_time_to_align": mean(alignments) if alignments else None}}


def rank(row):
    stats = row["summary"]
    return (stats["faults"], -stats["finishes"], -stats["aligned_at_55"], -stats["aligned"],
            stats["mean_time_to_align"] if stats["mean_time_to_align"] is not None else float("inf"))


def test(option, *, source, models, suite, seed):
    spacing, thresholds = option
    return run(thresholds, source=source, model=models[spacing], suite=suite, seed=seed, spacing=spacing)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    gaps = (22, 26)
    models = {gap: models_for(args.source / "models", args.output / f"ir-{gap}", -12, gap)
              for gap in gaps}
    evaluate_options = partial(test, source=args.source, models=models)
    with ProcessPoolExecutor(max_workers=8) as pool:
        develop = list(pool.map(partial(evaluate_options, suite=DEV, seed=1311),
                                product(gaps, THRESHOLDS)))
        dump(args.output / "development.json", develop)
        options = []
        for gap in gaps:
            candidates = [row for row in develop if row["spacing_mm"] == gap and row["thresholds"] != THRESHOLDS[0]]
            options.extend([(gap, THRESHOLDS[0]), (gap, min(candidates,key=rank)["thresholds"])])
        validation = list(pool.map(partial(evaluate_options, suite=AUDIT, seed=1331), options))
    dump(args.output / "validation.json", validation)


if __name__ == "__main__":
    main()
