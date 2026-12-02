"""Replay the travel command sequence recovered from a complete v16 test console log."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from hashlib import sha256
import json
from pathlib import Path
import re
from statistics import median

import numpy as np

from benchmark import Trial
from field_candidates import FieldEnv, PROFILES, SEEDS
from physics_study import dump
from track import Track, courses
from train import Gait, LEG_NAMES


def logged_commands(raw):
    if raw.count("Line demo started.") != 1 or "qLine demo stopped." not in raw:
        raise ValueError("provide one v16 track run ending with an echoed q")
    text = raw.split("Line demo started.", 1)[1].split("qLine demo stopped.", 1)[0]
    commands = []
    # A FAST feedback row distinguishes an executed halfstep from the pending command at q.
    for block in text.split("TRACK ADC")[1:]:
        if "FAST hip actual/goal" not in block:
            continue
        command = block.splitlines()[0]
        stride = re.search(r"stride L/R=(\d+)/(\d+)", command)
        pivot = re.search(r"CORNER: pivot (RIGHT|LEFT) ", command)
        if stride:
            travel = tuple(int(value) for value in stride.groups())
        elif pivot:
            left = 56 if pivot[1] == "RIGHT" else -56
            travel = (left, -left)
        else:
            raise ValueError(f"console command does not match researched stride or corner state: {command}")
        if max(abs(value) for value in travel) > 56:
            raise ValueError("console command exceeds the v16 envelope")
        commands.append(travel)
    if not commands:
        raise ValueError("no executed command decisions")
    return commands


def replay_job(job):
    model, name, profile, rate, seed, commands = job
    factory = partial(FieldEnv, profile=profile, rf_rate=rate, drop_landing=False)
    trial = Trial(Track(courses()["straight"]), Gait(), seed, model_path=model, env_factory=factory)
    env = trial.env
    for n, travel in enumerate(commands):
        # This operator-command replay has no optical feedback. Nominal 7 × 8 ms before each command.
        env._advance(trial.landed_target, .056)
        trial.move(n % 2, travel)
        if env.failed_phase:
            break
    finished = env.failed_phase is None
    count = len(commands) if finished else n
    times, hip = zip(*env.hip_trace)
    samples = np.arange(trial.start_time, times[-1], .35)
    values = np.asarray([np.interp(samples, times, angles) for angles in np.asarray(hip).T])
    span = np.ptp(np.percentile(values, [5, 95], axis=1), axis=0)/2 if len(samples) >= 12 else None
    return {"case": name, "rf_rate_scale": rate, "profile": profile, "seed": seed,
            "commands_executed": count, "result": "complete" if finished else env.failed_phase,
            "sweep_extra_passes": env.extra_sweep_passes,
            "hip_half_span_deg": dict(zip(LEG_NAMES, span.tolist())) if span is not None else None}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("choose a new replay output")
    raw = args.log.read_bytes()
    commands = logged_commands(raw.decode("utf-8", errors="replace"))
    cases = [(name, name, 1.) for name in
             ("v10-reference", "robotis-reference", "robotis-low-grip", "robotis-pad")]
    cases += [(f"rf-{rate:.2f}", "rf-lag", rate) for rate in (.50, .54, .58, .62)]
    jobs = [(args.models / (model + ".xml"), name, profile, rate, seed, commands)
            for name, model, rate in cases for profile in PROFILES for seed in SEEDS]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(replay_job, jobs, chunksize=2))
    summary = []
    for name, _, _ in cases:
        for p in PROFILES:
            group = [r for r in rows if r["case"] == name and r["profile"] == p]
            summary.append({"case": name, "profile": p, "complete": sum(r["result"] == "complete" for r in group),
                            "commands_median": median(r["commands_executed"] for r in group),
                            "extra_passes": sum(r["sweep_extra_passes"] for r in group),
                            "hip_half_span_median": {leg: median(values) for leg in LEG_NAMES
                                if (values := [r["hip_half_span_deg"][leg] for r in group if r["hip_half_span_deg"]])}})
    dump(args.output, {"console_sha256": sha256(raw).hexdigest(), "commands": len(commands),
                      "pivots": sum(left == -right for left, right in commands), "summary": summary, "runs": rows})
    args.output.with_name("recorded-travel-private.json").write_text(json.dumps(commands, separators=(",", ":"))+"\n")
    print(f"{len(commands)} console decisions × {len(rows)} simulation runs", flush=True)


if __name__ == "__main__":
    main()
