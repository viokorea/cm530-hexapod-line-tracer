"""Compare five configurable axes against B on the reconstructed lab track."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from itertools import product
import json
from pathlib import Path
from statistics import mean, median

import numpy as np

from physics_study import dump
from screen_home_lap import models_for
from simulate_reconstructed_track import evaluate, route


STEERING = {"b": (18, 56), "soft": (12, 56), "small-pivot": (18, 48)}
TIMING = {"b": None, "settle15": (70, 70, 15), "fast": (60, 65, 15)}
LEVELS = ((0, -12, -28), (30, 32, 36), (18, 22, 26), tuple(STEERING), tuple(TIMING))
BASE = (-12, 32, 22, "b", "b")
DEV = (("nominal", 1501, False), ("nominal", 1501, True),
       ("pad", 1502, False), ("pad", 1502, True))
CHECK = tuple(product(("nominal", "pad", "rf-noise"), (1511, 1512), (False, True)))


def run(task, *, models, points, layers, tape_width, recorder=None):
    setting, (condition, seed, reverse), width = task
    home, stride, gap, steering, timing = setting
    limit, pivot = STEERING[steering]
    row = evaluate(("b", gap, width, condition, seed, reverse),
                   models={("b", gap): models[home, gap]}, points=points, layers=layers,
                   tape_width=tape_width, stride=stride, correction_limit=limit,
                   corner_ticks=pivot, follow_timing=TIMING[timing], keep_trace=False, recorder=recorder)
    return setting, row


def record_demo(task, *, job):
    frames = []

    def bind(trial):
        record_motion = trial.record_motion

        def capture():
            rotation = trial.env.data.xmat[trial.chassis_id]
            heading = np.arctan2(rotation[3], rotation[0])
            frames.append([round(float(value), 4) for value in (trial.elapsed, *trial.position, heading)])

        def record(time_limit):
            record_motion(time_limit)
            capture()

        capture()
        trial.record_motion = record

    setting, row = job(task, recorder=bind)
    assert len(frames) == row["half_steps"] + 1
    return {"setting": setting, "reverse": row["reverse"], "frames": frames,
            "outcome": row["outcome"], "seconds": row["sim_seconds"], "half_steps": row["half_steps"]}


def stats(rows):
    finishes = [r for r in rows if r["outcome"] == "finished"]
    yaw = [abs(value) for r in rows for value in r["corner_yaw_deg"]]
    return {
        "trials": len(rows),
        "finished": len(finishes),
        "forward_finished": sum(not r["reverse"] for r in finishes),
        "reverse_finished": sum(r["reverse"] for r in finishes),
        "stops": sum(r["outcome"] in ("feedback_stop", "fallen") for r in rows),
        "outcomes": {key: sum(r["outcome"] == key for r in rows) for key in sorted({r["outcome"] for r in rows})},
        "penalized_s": mean(r["finish_seconds"] or 150 for r in rows),
        "finish_median_s": median(r["finish_seconds"] for r in finishes) if finishes else None,
        "lateral_mm": 1000 * mean(r["mean_lateral_error_m"] for r in rows if r["mean_lateral_error_m"] is not None),
        "half_step_ms": 1000 * mean(r["sim_seconds"]/r["half_steps"] for r in rows if r["half_steps"]),
        "progress_mm_per_half_step": 1000 * mean(r["progress_m"]/r["half_steps"] for r in finishes) if finishes else None,
        "corner_yaw_median_deg": median(yaw) if yaw else None,
        "line_losses": sum(r["line_losses"] for r in rows),
    }


def rank(entry):
    s = entry["summary"]
    return -s["finished"], s["stops"], s["penalized_s"], s["lateral_mm"]


def sweep(pool, job, settings, cases, width):
    grouped = {setting: [] for setting in settings}
    tasks = tuple(product(settings, cases, (width,)))
    for index, (setting, row) in enumerate(pool.map(job, tasks, chunksize=1), 1):
        grouped[setting].append(row)
        if index % 108 == 0 or index == len(tasks):
            print(f"{width}: {index}/{len(tasks)}", flush=True)
    return sorted(({"setting": setting, "summary": stats(rows), "runs": rows}
                   for setting, rows in grouped.items()), key=rank)


def straight_probe(model_dir):
    """Fixed equal left/right commands separate gait throughput from steering."""
    from dataclasses import replace

    from controller import SAMPLE_COUNT, SAMPLE_GAP
    from frozen_ppo import FieldTrial
    from track import Track
    from train import Gait

    cases = product(LEVELS[1], TIMING, ("nominal", "pad", "rf-noise"), (1511, 1512))
    rows = []
    for stride, schedule, condition, seed in cases:
        gait = Gait(stride=stride)
        if TIMING[schedule] is not None:
            lift, land, settle = TIMING[schedule]
            gait = replace(gait, lift_wait=lift/1000, land_wait=land/1000, sweep_settle=settle/1000)
        trial = FieldTrial(Track([(0, 0), (2, 0)]), gait, seed, models=model_dir, condition=condition)
        start = trial.position.copy()
        try:
            for step in range(24):
                trial.env._advance(trial.landed_target, SAMPLE_COUNT * SAMPLE_GAP)
                trial.move(step % 2, (stride, stride))
                trial.record_motion(150)
                if trial.outcome:
                    break
            advance, drift = (trial.position - start)*1000
            rows.append({"stride": stride, "timing": schedule, "condition": condition, "seed": seed,
                         "half_steps": trial.half_steps, "outcome": trial.outcome or "completed_probe",
                         "advance_mm": float(advance), "drift_mm": float(drift),
                         "advance_mm_per_s": float(advance/trial.elapsed),
                         "half_step_ms": 1000*trial.elapsed/trial.half_steps,
                         "stop_phase": trial.env.failed_phase})
        finally:
            trial.env.close()
    return rows


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--geometry", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--workers", default=10, type=int)
    parser.add_argument("--demos-only", action="store_true", help="Replay cases from an existing validation.json")
    args = parser.parse_args()
    if not args.demos_only:
        args.output.mkdir(parents=True, exist_ok=False)
    geometry = json.loads(args.geometry.read_text())
    points = np.asarray(geometry["centerline_xy_m"]) * [1, -1]
    models = {(home, gap): args.output/f"home{home}-ir{gap}" for home, gap in product(LEVELS[0], LEVELS[2])}
    if not args.demos_only:
        for (home, gap), directory in models.items():
            models_for(args.source/"models", directory, home, gap)
    actor = json.loads((args.source/"residual-43/actor.json").read_text())
    layers = [(np.asarray(x["weight"], np.float32), np.asarray(x["bias"], np.float32)) for x in actor["layers"]]
    job = partial(run, models=models, points=points, layers=layers, tape_width=geometry["tape_width_mm"]/1000)
    if args.demos_only:
        validation = json.loads((args.output/"validation.json").read_text())
        cases = (("nominal", 1511, False), ("nominal", 1511, True))
        tasks = [(tuple(entry["setting"]), case, "physical") for entry, case in product(validation, cases)]
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            demos = list(pool.map(partial(record_demo, job=job), tasks))
        for (entry, case), demo in zip(product(validation, cases), demos, strict=True):
            reference = next(r for r in entry["runs"] if (r["condition"], r["seed"], r["reverse"]) == case)
            assert all(demo[key] == reference[key] for key in ("outcome", "half_steps"))
            assert demo["seconds"] == reference["sim_seconds"]
        dump(args.output/"demos.json", {"courses": [route(points, reverse).tolist() for reverse in (False, True)],
                                      "tape_width_mm": geometry["tape_width_mm"], "runs": demos})
        print(f"Verified {len(demos)} replays against validation.json")
        return
    settings = tuple(product(*LEVELS))
    controls = [s for s in settings if sum(a != b for a, b in zip(s, BASE)) <= 1]
    assert len(settings) == 243 and len(controls) == 11
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        dev = sweep(pool, job, settings, DEV, "physical")
        dump(args.output/"development.json", dev)
        top = [e["setting"] for e in dev if e["setting"] not in controls][:6]
        checked = sweep(pool, job, controls + top, CHECK, "physical")
        dump(args.output/"validation.json", checked)
        optics = sweep(pool, job, controls + top, CHECK, "effective35")
        dump(args.output/"optics-sensitivity.json", optics)
    dump(args.output/"straight-probe.json", straight_probe(models[-12,22]))


if __name__ == "__main__":
    main()
