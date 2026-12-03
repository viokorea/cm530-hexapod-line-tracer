"""Compare requiring a repeated landed reading before an immediate reverse pivot."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from itertools import product
from pathlib import Path

from controller import side
from physics_study import dump
from screen_sensor_spacing import AUDIT, POSTURES, WeavingTrial, trial_summary
from screen_home_lap import models_for


class ConfirmReversalTrial(WeavingTrial):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.recent_pivot_direction = 0
        self.recent_pivot_steps = 0

    def step(self, time_limit, adjustment=(0, 0, 1)):
        left, right = self.observe()
        edge = side(left, right, 32, 16)
        if (self.recent_pivot_steps and self.sweep_hint == -self.recent_pivot_direction
                and max(left, right) >= self.controller.line_minimum
                and not (edge and edge == self.controller.previous_edge)):
            self.sweep_hint = 0
            adjustment = (0, 0, 1)
        self.recent_pivot_steps = max(0, self.recent_pivot_steps - 1)
        corners = self.events["corner"]
        super().step(time_limit, adjustment)
        if self.events["corner"] > corners:
            self.recent_pivot_direction = self.controller.last_direction
            self.recent_pivot_steps = 3


def run(config, *, source, models, posture):
    enabled, spacing = config
    method = ConfirmReversalTrial if enabled else WeavingTrial
    return {"confirm_reverse": enabled, **trial_summary(
        (posture, spacing), models=models, source=source, cases=AUDIT,
        scale=(.80, .71), trial_class=method)}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--posture", choices=POSTURES, default="b")
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    spaces = (22, 29)
    models = {(args.posture, gap): models_for(args.source / "models", args.output / f"ir-{gap}",
                                              POSTURES[args.posture][0], gap) for gap in spaces}
    evaluate = partial(run, source=args.source, models=models, posture=args.posture)
    with ProcessPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(evaluate, product((False, True), spaces)))
    dump(args.output / "validation.json", results)


if __name__ == "__main__":
    main()
