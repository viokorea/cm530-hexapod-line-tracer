"""Test a zero-residual deadband on the current extreme HOME."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from itertools import product
from pathlib import Path

from physics_study import dump
from screen_home_lap import models_for
from screen_sensor_spacing import AUDIT, POSTURES, WeavingTrial, trial_summary


class CenterGuardTrial(WeavingTrial):
    def step(self, time_limit, adjustment=(0, 0, 1)):
        left, right = self.observe()
        if abs(int(left)-int(right)) <= 14:
            adjustment = (0, 0, 1)
        super().step(time_limit, adjustment)


def assess(config, *, source, models):
    enabled, spacing = config
    return {"center_guard": enabled, **trial_summary(
        ("extreme", spacing), models=models, source=source, cases=AUDIT, scale=(.80, .71),
        trial_class=CenterGuardTrial if enabled else WeavingTrial)}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    spacings = (22, 29)
    models = {("extreme", spacing): models_for(args.source / "models", args.output / f"ir-{spacing}",
                                               POSTURES["extreme"][0], spacing) for spacing in spacings}
    run = partial(assess, source=args.source, models=models)
    with ProcessPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(run, product((False, True), spacings)))
    dump(args.output / "validation.json", results)


if __name__ == "__main__":
    main()
