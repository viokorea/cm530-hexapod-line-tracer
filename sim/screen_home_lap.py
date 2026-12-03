"""Screen lower HOME candidates using the same frozen Twin and residual policy."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from functools import partial
from itertools import product
from pathlib import Path
from statistics import mean
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from physics_study import dump
from screen_gait_timing import Setting, evaluate
from train import LEG_NAMES, TICK

BASE = (0, 32, 70, 29)
HOME = (0, -12, -24)
DEVELOP = list(product(("nominal", "pad", "forced-loss"), ("straight", "corner"), (1001, 1002)))
AUDIT = list(product(("nominal", "pad", "rf-noise", "forced-loss"),
                     ("straight", "corner", "mixed"), (1021, 1022)))


def models_for(source, output, offset, spacing):
    output.mkdir()
    shift = offset * TICK
    for model in source.glob("*.xml"):
        tree = ET.parse(model)
        chassis = tree.find(".//body[@name='chassis']")
        for leg in LEG_NAMES:
            knee = chassis.find(f".//body[@name='{leg}_knee_link']")
            angle = np.fromstring(knee.attrib["euler"], sep=" ")
            angle[1] += shift
            knee.set("euler", " ".join(map(str, angle)))
            joint = knee.find("joint")
            limits = np.fromstring(joint.attrib["range"], sep=" ") - shift
            joint.set("range", " ".join(map(str, limits)))
        for side, sign in (("ir_left_IV", 1), ("ir_right_I", -1)):
            site = chassis.find(f"site[@name='{side}']")
            pos = np.fromstring(site.attrib["pos"], sep=" ")
            pos[1] = sign * spacing / 2000
            site.set("pos", " ".join(map(str, pos)))
        preview = mujoco.MjModel.from_xml_string(ET.tostring(tree.getroot(), encoding="unicode"))
        data = mujoco.MjData(preview)
        mujoco.mj_forward(preview, data)
        # Start the new neutral near the same contact plane as the original HOME.
        heights = [data.site(f"{leg}_contact_edge").xpos[2] for leg in LEG_NAMES]
        pos = np.fromstring(chassis.attrib["pos"], sep=" ")
        pos[2] -= mean(heights)
        chassis.set("pos", " ".join(map(str, pos)))
        tree.write(output / model.name, encoding="unicode")
    return output


def assess(option, source, variants, cases, scale):
    offset, stride, wait, spacing = option
    setting = replace(Setting(), stride=stride, lift_ms=wait, land_ms=wait)
    label = f"HOME {offset:+} stride {stride} wait {wait} IR {spacing}"
    result = evaluate(label, source=source, cases=cases, scale=scale, setting=setting,
                      models=variants[(offset, spacing)])
    return {"home_knee_offset_ticks": offset, "ir_center_spacing_mm": spacing,
            "gait": asdict(setting), **result}


def rank(result):
    stats = result["summary"]
    return (stats["feedback_stops"] + stats["falls"], -stats["finished"],
            -stats["forced_disturbance_recoveries"], stats["straight_corner_commands"],
            stats["penalized_time_s"], stats["mean_peak_tilt_deg"])


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workers", default=8, type=int)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    variants = {(home, spacing): models_for(args.source / "models",
                                            args.output / f"home{home}-ir{spacing}", home, spacing)
                for home, spacing in [(home, 29) for home in HOME] + [(0, 15), (0, 22)]}
    options = [(*params, 29) for params in product(HOME, (30, 32, 34), (60, 65, 70))]
    options += [(0, 32, 70, spacing) for spacing in (15, 22)]
    run = partial(assess, source=args.source, variants=variants)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        developed = dict(zip(options, pool.map(partial(run, cases=DEVELOP, scale=(.75, .66)), options)))
        dump(args.output / "development.json", list(developed.values()))
        best = [min((option for option in options if option[0] == home and option[3] == 29),
                    key=lambda option: rank(developed[option])) for home in HOME]
        audit = list(dict.fromkeys([BASE, *best, (0, 32, 70, 15), (0, 32, 70, 22)]))
        results = list(pool.map(partial(run, cases=AUDIT, scale=(.78, .68)), audit))
    dump(args.output / "validation.json", results)


if __name__ == "__main__":
    main()
