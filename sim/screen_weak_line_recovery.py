"""Simulate sustained weak IR readings and v16 recovery on B."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from itertools import product
from pathlib import Path

import numpy as np

from physics_study import dump
from screen_home_lap import models_for
from screen_sensor_spacing import POSTURES, WeavingTrial, trial_summary


GUARDS = ((0, 0), (26, 2), (30, 2), (30, 3), (34, 2))
BIAS = (0, 20)
DEV = list(product(("nominal", "pad", "forced-loss", "combined"),
                   ("straight", "corner", "mixed"), (1251,), (False, True)))
HOLDOUT = list(product(("nominal", "pad", "forced-loss", "combined"),
                       ("straight", "corner", "hairpin"), (1263,), (False, True)))


class WeakIRTrial(WeavingTrial):
    def __init__(self, *args, bias, threshold, count, **kwargs):
        super().__init__(*args, **kwargs)
        self.bias = bias
        self.threshold = threshold
        self.count = count
        self.weak_streak = 0
        self.weak_triggers = 0

    def adc(self):
        readings = super().adc()
        readings[0] = max(0, readings[0] - round((self.white[0] - self.dark[0]) * self.bias / 100))
        return readings

    def step(self, time_limit, adjustment=(0, 0, 1)):
        readings = self.observe()
        if (self.threshold and not self.controller.search_steps and
                (self.controller.last_direction or self.sweep_hint) and 13 <= max(readings) < self.threshold):
            self.weak_streak += 1
            if self.weak_streak >= self.count:
                self.readings = np.zeros_like(readings)
                self.weak_triggers += 1
                self.weak_streak = 0
        else:
            self.weak_streak = 0
        super().step(time_limit, adjustment)

    def result(self):
        return {**super().result(), "weak_triggers": self.weak_triggers}


def run(option, *, source, models, cases, scale):
    guard, bias = option
    threshold, count = guard
    trial = partial(WeakIRTrial, bias=bias, threshold=threshold, count=count)
    result = trial_summary(("b", 22), models=models, source=source, cases=cases, scale=scale, trial_class=trial)
    result["summary"]["weak_triggers"] = sum(r["weak_triggers"] for r in result["trials"])
    return {"threshold": threshold, "count": count, "left_dark_bias_pct": bias, **result}


def rank(guard, results):
    rows = [results[(guard, bias)]["summary"] for bias in BIAS]
    return (sum(r["feedback_stops"]+r["falls"] for r in rows), -sum(r["finished"] for r in rows),
            -sum(r["forced_disturbance_recoveries"] for r in rows),
            sum(r["straight_line_losses"] for r in rows), sum(r["penalized_time_s"] for r in rows))


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    home = POSTURES["b"][0]
    models = {("b", 22): models_for(args.source / "models", args.output / "home-b-ir22", home, 22)}
    options = list(product(GUARDS, BIAS))
    score = partial(run, source=args.source, models=models)
    with ProcessPoolExecutor(max_workers=8) as pool:
        develop = dict(zip(options, pool.map(partial(score, cases=DEV, scale=(.79, .71)), options)))
        dump(args.output / "development.json", list(develop.values()))
        best = min(GUARDS[1:], key=lambda guard: rank(guard, develop))
        results = list(pool.map(partial(score, cases=HOLDOUT, scale=(.82, .67)),
                                product((GUARDS[0], best), BIAS)))
    dump(args.output / "validation.json", results)


if __name__ == "__main__":
    main()
