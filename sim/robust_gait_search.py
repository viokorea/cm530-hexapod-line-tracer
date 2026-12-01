"""Search bounded tripod timing on the same dynamics hypotheses as the RL study."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import partial
import json
from pathlib import Path
from statistics import mean

import cma
import numpy as np

from robust_study import DomainTrial
from track import Track, courses
from train import Gait


BOUNDS = np.array([[22, 42], [28, 46], [340, 500], [0.060, 0.110], [0.060, 0.120],
                   [0.020, 0.060], [0.0014, 0.0025]])
DEVELOPMENT = [
    ("straight", "speed-envelope", 350), ("curve", "nominal", 351),
    ("corner", "slow-actuation", 352), ("s-bend", "low-grip-ir", 353),
    ("hairpin", "forced-loss", 354), ("mixed", "combined", 355),
]
VALIDATION = [
    ("straight", "slow-actuation", 371), ("curve", "speed-envelope", 372),
    ("corner", "forced-loss", 373), ("s-bend", "nominal", 374),
    ("hairpin", "low-grip-ir", 375), ("mixed", "combined", 376),
]


def decode(vector):
    low, high = BOUNDS.T
    result = low + np.asarray(vector) * (high - low)
    return Gait(*(int(round(v)) for v in result[:3]), *(float(v) for v in result[3:]))


def score(gait, model, cases, scale, seconds, feedback_gate):
    tracks = courses(scale)
    trials = []
    for name, domain, seed in cases:
        track = Track(tracks[name] * [1, -1 if seed % 2 else 1])
        trial = DomainTrial(track, gait, seed, domain_name=domain, model_path=model, diagnostics=True, feedback_gate=feedback_gate)
        trials.append({"track": name, "scenario": domain, "seed": seed, **trial.run(seconds)})
    failures = sum(row["finish_seconds"] is None for row in trials)
    # The auxiliary contribution stays below one; a finish ranks first.
    secondary = 0.4 * mean((row["finish_seconds"] or seconds) / seconds for row in trials)
    secondary += 0.3 * mean(row["landed_above_10_tick_fraction"] for row in trials)
    secondary += 0.15 * mean(row["landed_below_three_support_fraction"] for row in trials)
    secondary += 0.1 * mean(1 - np.clip(row["max_progress_m"] / row["track_length_m"], 0, 1) for row in trials)
    return {"gait": asdict(gait), "score": failures + secondary, "failures": failures, "trials": trials}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--generations", type=int, default=2)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--feedback-gate", action="store_true")
    args = parser.parse_args()
    if min(args.generations, args.workers) < 1:
        parser.error("generations and workers must be positive")
    args.output.mkdir(parents=True)
    fixed = partial(score, model=args.model, seconds=90, feedback_gate=args.feedback_gate)
    develop = partial(fixed, cases=DEVELOPMENT, scale=(1.0, 1.0))
    validate = partial(fixed, cases=VALIDATION, scale=(0.97, 1.05))
    low, high = BOUNDS.T
    start = (np.array(list(asdict(Gait()).values())) - low) / (high - low)
    strategy = cma.CMAEvolutionStrategy(start, 0.22,
                                        {"bounds": [0, 1], "seed": 291, "popsize": 6, "verbose": -9})
    results = [develop(Gait())]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for generation in range(args.generations):
            votes = strategy.ask()
            batch = list(pool.map(develop, map(decode, votes)))
            strategy.tell(votes, [item["score"] for item in batch])
            results.extend(batch)
            print("Generation", generation + 1, "best score", min(item["score"] for item in batch), flush=True)
        finalists = [Gait(), *(Gait(**item["gait"]) for item in sorted(results[1:], key=lambda row: row["score"])[:3])]
        validation = list(pool.map(validate, finalists))
    chosen = min(validation, key=lambda row: row["score"])
    report = {"model": str(args.model), "feedback_gate": args.feedback_gate, "development": results, "validation": validation, "selected": chosen}
    (args.output / "search.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    (args.output / "gait.json").write_text(json.dumps(chosen["gait"], indent=2) + "\n")
    print("Validation baseline", validation[0]["score"], "selected", chosen["score"], chosen["gait"], flush=True)


if __name__ == "__main__":
    main()
