"""Evaluate very low HOME postures without altering the validated firmware."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from itertools import product
from pathlib import Path

import numpy as np

from frozen_ppo import FieldTrial
from physics_study import dump
from screen_home_lap import models_for
from screen_lap_combinations import assess
from screen_lower_long_stride import ADC
from track import Track, courses
from train import Gait, LEG_NAMES, TICK

HOMES = (-12, -28, -52, -76, -100, -116, -128)
# Same initial pose seeds across mirrored courses and controller settings.
CASES = list(product(("nominal", "pad", "rf-noise", "forced-loss"),
                     ("straight", "corner", "mixed"), (1191,), (False, True)))


def probe(home, condition, models, seed):
    trial = FieldTrial(Track(courses()["straight"]), Gait(stride=36), seed,
                       models=models[home], condition=condition)
    env = trial.env
    model, data = env.model, env.data
    chassis = model.body("chassis").id
    shell = model.body_geomadr[chassis]
    boxes = [shell, *(model.geom(f"{leg}_AX12A_{joint}").id
                       for leg, joint in product(LEG_NAMES, ("hip", "knee")))]
    knees = [model.joint(f"{leg}_knee").id for leg in LEG_NAMES]
    commanded_knee_margin = float(np.min((-42 * TICK - model.jnt_range[knees, 0]) / TICK))
    origin = data.qpos[:2].copy()
    nominal_z = float(data.qpos[2])
    lens_clearance = float(min(data.site_xpos[env.ir_ids, 2]))
    underside = [float("inf")] * 2
    advance = env._advance

    def sample_clearance():
        vertical = np.abs(data.geom_xmat[boxes].reshape(-1, 3, 3)[:, 2, :])
        bottom = data.geom_xpos[boxes, 2] - np.sum(vertical * model.geom_size[boxes], axis=1)
        underside[0] = min(underside[0], bottom[0])
        underside[1] = min(underside[1], min(bottom[1:]))

    def advance_with_probe(target, duration):
        advance(target, duration)
        sample_clearance()

    sample_clearance()
    env._advance = advance_with_probe
    steps = 0
    if commanded_knee_margin >= 0 and nominal_z >= .065:
        while steps < 8 and not env.failed_phase:
            trial.move(steps % 2, (36, 36))
            steps += 1
    result = {"home_knee_offset_ticks": home, "condition": condition, "seed": seed,
              "chassis_height_mm": nominal_z * 1000, "ir_clearance_mm": lens_clearance * 1000,
              "min_chassis_underside_mm": underside[0] * 1000,
              "min_servo_underside_mm": underside[1] * 1000,
              "knee_command_margin_ticks": commanded_knee_margin,
              "straight_delta_mm": ((data.qpos[:2] - origin) * 1000).tolist(),
              "half_steps": steps, "stop_phase": env.failed_phase}
    env.close()
    return result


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
    probes = [probe(home, domain, models, seed) for home, domain, seed in
              product(HOMES, ("nominal", "pad", "rf-noise"), (1191, 1192))]
    dump(args.output / "poses-and-straight.json", probes)
    valid = [home for home in HOMES if all(row["half_steps"] for row in probes
                                         if row["home_knee_offset_ticks"] == home)]
    options = [(home, stride, 70, land) for home, (stride, land) in
               product(valid, ((32, 70), (36, 65)))]
    run = partial(assess, source=args.source, models=models, calibration=ADC,
                  cases=CASES, scale=(.80, .71))
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(run, options))
    dump(args.output / "trials.json", results)


if __name__ == "__main__":
    main()
