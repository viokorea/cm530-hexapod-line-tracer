"""Search seven tripod parameters with CMA-ES and check a held-out course set."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import partial
import json
from pathlib import Path

import cma
import numpy as np

from benchmark import Trial
from track import Track, courses
from train import Gait


BOUNDS = np.array([[20, 50], [20, 50], [300, 520], [0.040, 0.100], [0.040, 0.100],
                   [0.010, 0.050], [0.0012, 0.0020]])
TRAIN_CASES = [("straight", 16, False), ("curve", 17, False), ("corner", 18, False),
               ("corner", 19, True), ("hairpin", 20, False), ("mixed", 21, True)]
HOLDOUT_CASES = [(name, seed, mirror) for name in courses() for seed, mirror in ((110, False), (111, True))]
HOLDOUT_SCALE = (0.91, 1.13)
VALIDATION_CASES = [(name, seed, mirror) for name in courses() for seed, mirror in ((60, False), (61, True))]
VALIDATION_SCALE = (1.04, 0.96)


def decode(vector):
    low, high = BOUNDS.T
    values = low + np.asarray(vector) * (high - low)
    return Gait(*(int(round(value)) for value in values[:3]), *(float(value) for value in values[3:]))


def run_cases(gait, cases, time_limit, scale=(1.0, 1.0), *, cpg=False, derivative_gain=0):
    suite = courses(scale)
    return [
        {"track": name, "seed": seed, "mirrored": mirror,
         **Trial(Track(np.asarray(suite[name]) * [1, -1 if mirror else 1]), gait, seed,
                 derivative_gain=derivative_gain, cpg=cpg).run(time_limit)}
        for name, seed, mirror in cases
    ]


def candidate(gait, time_limit, cases=TRAIN_CASES, scale=(1.0, 1.0)):
    trials = run_cases(gait, cases, time_limit, scale)
    failed = sum(row["outcome"] != "finished" for row in trials)
    # The auxiliary cost is bounded below 1 in aggregate, so one additional
    # finish always outranks time, tracking error, or partial progress.
    costs = []
    for row in trials:
        hip_error = min((row["mean_max_hip_error_ticks"] or 0) / 25, 1)
        if row["finish_seconds"] is None:
            route_left = 1 - row["progress_m"] / row["track_length_m"]
            auxiliary = 0.35 + 0.35 * route_left + 0.15 * (row["outcome"] == "fallen")
        else:
            auxiliary = 0.65 * row["finish_seconds"] / time_limit
        costs.append(auxiliary + 0.10 * hip_error)
    return {"gait": asdict(gait), "score": failed + float(np.mean(costs)), "trials": trials}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--generations", type=int, default=5)
    parser.add_argument("--population", type=int, default=8)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--finalists", type=int, default=5, help="Top nonbaseline candidates to validate separately")
    parser.add_argument("--reuse", type=Path, help="Validate candidates from a previous search JSON")
    parser.add_argument("--seed", type=int, default=123)
    parser.add_argument("--time-limit", type=float, default=90)
    parser.add_argument("--output", type=Path, default=Path("dist/sim/optimization.json"))
    args = parser.parse_args()
    if min(args.generations, args.workers, args.seed, args.finalists) < 1 or args.population < 4:
        parser.error("generations, workers, finalists and seed must be positive and population at least four")
    if not np.isfinite(args.time_limit) or args.time_limit <= 0:
        parser.error("time limit must be positive and finite")
    gait = Gait()
    score = partial(candidate, time_limit=args.time_limit)
    with ProcessPoolExecutor(max_workers=args.workers) as executor:
        if args.reuse:
            previous = json.loads(args.reuse.read_text(encoding="utf-8"))
            if previous["time_limit_s"] != args.time_limit:
                parser.error("the reused search must use the same time limit")
            records = previous["candidates"]
            seed = previous["seed"]
        else:
            seed = args.seed
            low, high = BOUNDS.T
            start = (np.array(list(asdict(gait).values())) - low) / (high - low)
            strategy = cma.CMAEvolutionStrategy(start, 0.23, {"bounds": [0, 1], "seed": seed,
                                                            "popsize": args.population, "verbose": -9})
            records = [score(gait)]
            for generation in range(args.generations):
                vectors = strategy.ask()
                results = list(executor.map(score, map(decode, vectors)))
                strategy.tell(vectors, [item["score"] for item in results])
                records.extend(results)
                print(f"generation {generation + 1}: best cost {min(item['score'] for item in records):.3f}", flush=True)
        ranked = sorted(records[1:], key=lambda item: item["score"])
        finalists = [gait, *(Gait(**row["gait"]) for row in ranked[:args.finalists])]
        validate = partial(candidate, time_limit=args.time_limit, cases=VALIDATION_CASES, scale=VALIDATION_SCALE)
        validation = list(executor.map(validate, finalists))

    best = min(validation, key=lambda item: item["score"])
    selected = Gait(**best["gait"])
    report = {"seed": seed, "time_limit_s": args.time_limit, "candidates": records, "validation": validation,
              "selected": best, "holdout": {"v16": run_cases(gait, HOLDOUT_CASES, args.time_limit, HOLDOUT_SCALE),
                                             "selected": run_cases(selected, HOLDOUT_CASES, args.time_limit, HOLDOUT_SCALE)}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    for name, trials in report["holdout"].items():
        print(f"{name}: {sum(row['outcome'] == 'finished' for row in trials)}/{len(trials)} held-out finishes", flush=True)


if __name__ == "__main__":
    main()
