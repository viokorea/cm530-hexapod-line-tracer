"""Compare longer strides, lower homes, and phase waits against B."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from itertools import product
from pathlib import Path

from frozen_ppo import DOMAINS, HELD_OUT
from physics_study import dump
from screen_home_lap import models_for
from screen_lap_combinations import assess, rank

BASE = (-12, 32, 70, 70)
HOMES = (-12, -20, -28)
STRIDES = (32, 34, 36, 38)
WAITS = ((60, 65), (65, 70), (70, 65), (70, 70))
# B's stationary checkpoints after lowering HOME, in optical left/right order (IV/I).
ADC = ((309, 323), (180, 217))
DEV = [(*case, 1141, mirror) for case, mirror in product(
    (("nominal", "straight"), ("nominal", "corner"), ("pad", "mixed"),
     ("rf-noise", "corner"), ("forced-loss", "mixed"), ("combined", "corner")), (False, True))]
HOLDOUT = list(product(DOMAINS, ("straight", "corner", *HELD_OUT), (1155,), (False, True)))


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--workers", default=8, type=int)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("workers must be positive")
    args.output.mkdir(parents=True)
    models = {home: models_for(args.source / "models", args.output / f"home{home}", home, 29)
              for home in HOMES}
    options = [(home, stride, lift, land)
               for home, stride, (lift, land) in product(HOMES, STRIDES, WAITS)]
    run = partial(assess, source=args.source, models=models, calibration=ADC)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        study = dict(zip(options, pool.map(partial(run, cases=DEV, scale=(.76, .68)), options)))
        dump(args.output / "development.json", list(study.values()))
        ordered = sorted(options, key=lambda option: rank(study[option]))
        finalists = [BASE, (-12, 34, 70, 70)]
        for home in HOMES:
            finalists.append(next(option for option in ordered if option[0] == home and option[1] > 32))
        for lift, land in WAITS:
            finalists.append(next(option for option in ordered if option[2:] == (lift, land) and option[1] > 32))
        finalist_options = list(dict.fromkeys(finalists))
        validation = list(pool.map(partial(run, cases=HOLDOUT, scale=(.80, .71)), finalist_options))
    dump(args.output / "validation.json", validation)


if __name__ == "__main__":
    main()
