"""Paired fine screen of stride, knee HOME and lift/landing waits."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from functools import partial
from itertools import product
import json
from pathlib import Path

from frozen_ppo import DOMAINS, HELD_OUT
from physics_study import dump
from screen_gait_timing import Setting, evaluate
from screen_home_lap import models_for


HOME_OFFSETS = (0, -8, -12, -20)
STRIDES = (28, 30, 32, 34)
WAITS = ((60, 65), (65, 70), (70, 65), (70, 70))
REFERENCE = (0, 32, 70, 70)
PREVIOUS = (-12, 32, 70, 70)
DEVELOP = [(condition, track, seed) for (condition, track), seed in product(
    (("nominal", "straight"), ("nominal", "corner"), ("pad", "mixed"),
     ("rf-noise", "corner"), ("forced-loss", "mixed"), ("combined", "corner")), (1101, 1102))]
AUDIT = list(product(DOMAINS, ("straight", "corner", *HELD_OUT), (1121, 1122)))
MIRRORED_AUDIT = list(product(DOMAINS, ("straight", "corner", *HELD_OUT), (1123,), (False, True)))
AUDIT_SCALE = (.79, .70)
# Measured after moving the mounts, in simulator left/right order (IV/I).
LATEST_ADC = ((308, 329), (167, 219))


def assess(option, *, source, models, cases, scale, calibration=None):
    home, stride, lift, land = option
    gait = replace(Setting(), stride=stride, lift_ms=lift, land_ms=land)
    result = evaluate(f"HOME {home:+} stride {stride} lift/land {lift}/{land}", source=source,
                      cases=cases, scale=scale, setting=gait, models=models[home], calibration=calibration)
    summary = result["summary"]
    for key, mirrored in (("original", False), ("mirrored", True)):
        directed = [row for row in result["trials"] if row["mirrored"] == mirrored]
        summary[key] = sum(row["outcome"] == "finished" for row in directed)
    straight = [row for row in result["trials"] if row["track"] == "straight"
                and row["condition"] not in ("forced-loss", "combined")]
    summary["straight_pivots_per_100"] = (100 * sum(row["corner_half_steps"] for row in straight)
                                         / sum(row["half_steps"] for row in straight))
    return {"home_knee_offset_ticks": home, "gait": asdict(gait), **result}


def rank(result):
    stats = result["summary"]
    return (stats["feedback_stops"] + stats["falls"], -stats["finished"],
            -min(stats["mirrored"], stats["original"]), -stats["forced_disturbance_recoveries"],
            stats["straight_pivots_per_100"], stats["penalized_time_s"])


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--workers", default=8, type=int)
    parser.add_argument("--check-latest-adc", action="store_true",
                        help="Apply the measured ADC endpoints to the completed validation finalists")
    args = parser.parse_args()
    if args.workers < 1:
        parser.error("workers must be positive")
    if args.check_latest_adc:
        validation = json.loads((args.output / "validation.json").read_text(encoding="utf-8"))
        options = [(row["home_knee_offset_ticks"], row["gait"]["stride"],
                    row["gait"]["lift_ms"], row["gait"]["land_ms"]) for row in validation]
        models = {home: args.output / f"home{home}" for home in HOME_OFFSETS}
        run = partial(assess, source=args.source, models=models, cases=MIRRORED_AUDIT,
                      scale=AUDIT_SCALE, calibration=LATEST_ADC)
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            dump(args.output / "latest-adc.json", list(pool.map(run, options)))
        return
    args.output.mkdir(parents=True)
    models = {home: models_for(args.source / "models", args.output / f"home{home}", home, 29)
              for home in HOME_OFFSETS}
    options = [(home, stride, lift, land) for home, stride, (lift, land) in product(
        HOME_OFFSETS, STRIDES, WAITS)]
    run = partial(assess, source=args.source, models=models)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        development = dict(zip(options, pool.map(partial(run, cases=DEVELOP, scale=(.74, .66)), options)))
        dump(args.output / "development.json", list(development.values()))
        ordered = sorted(options, key=lambda option: rank(development[option]))
        best_by_height = [next(option for option in ordered if option[0] == height) for height in HOME_OFFSETS]
        finals = list(dict.fromkeys([REFERENCE, PREVIOUS, *best_by_height, *ordered[:2]]))
        results = list(pool.map(partial(run, cases=AUDIT, scale=AUDIT_SCALE), finals))
    dump(args.output / "validation.json", results)


if __name__ == "__main__":
    main()
