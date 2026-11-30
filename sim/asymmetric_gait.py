"""E10 and E13: search continuous phases and bounded per-leg gait asymmetry."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial
import json
from pathlib import Path
from statistics import mean

import cma
import numpy as np

from benchmark import Trial
from controller import SAMPLE_GAP, SweepHint
from learning import AUDIT_CASES, AUDIT_SCALE
from optimize import HOLDOUT_CASES, HOLDOUT_SCALE, TRAIN_CASES, VALIDATION_CASES, VALIDATION_SCALE
from track import Track, courses
from train import Gait, HIP_SIGN, TICK, TRIPODS


GROUPS = np.array([0, 1, 2, 2, 1, 0])
WIDTH = np.array([0.075, 0.09, 0.17, 0.20, 5.0])
BASE = np.array([0.0, 0.61, 1.0, 1.0, 0.0])


def decode(vector, method, tied=False):
    if method == "e10":
        vector = np.pad(np.asarray(vector).reshape(-1, 4), ((0, 0), (0, 1)))
    else:
        vector = np.asarray(vector).reshape(-1, 5)
    if tied:
        vector = vector[GROUPS]
    return (BASE + WIDTH * vector).tolist()


class PhaseTrial(Trial):
    def __init__(self, track, gait, seed, profile):
        super().__init__(track, gait, seed, cpg=True, contact_metrics=True)
        self.offset, self.duty, self.amplitude, self.lift, self.neutral = np.asarray(profile).T
        self.last_stride = np.zeros(6)
        self.support_min = len(self.feet)
        self.samples = 0
        self.low_support = 0
        self.swing_clearance = []
        self.continuous_slip = []

    def move_oscillator(self, tripod, stride, gait):
        half_duration = gait.lift_wait + gait.land_wait + gait.sweep_settle + gait.sweep_per_tick * 2 * max(abs(stride))
        samples = max(2, round(half_duration / SAMPLE_GAP))
        start = self.env.data.ctrl.copy()
        prior = self.support()
        watch = SweepHint()
        targets = np.zeros(12)
        for i in range(1, samples + 1):
            fraction = i / samples
            phase = np.mod(0.5 * (tripod + fraction) + 0.5 * TRIPODS + self.offset, 1.0)
            swing_time = 1.0 - self.duty
            lifting = phase < swing_time
            part = np.where(lifting, phase / swing_time, (phase - swing_time) / self.duty)
            smooth = 0.5 * (1 - np.cos(np.pi * part))
            travel = (self.last_stride + fraction * (stride - self.last_stride)) * self.amplitude
            relative = travel * np.where(lifting, 2 * smooth - 1, 1 - 2 * smooth) + self.neutral
            targets[::2] = HIP_SIGN * TICK * np.clip(relative, -65, 65)
            targets[1::2] = -TICK * np.where(lifting, np.sin(np.pi * part) * gait.lift * self.lift, 0)
            if i < 6:
                targets = start + (i / 6) * (targets - start)
            self.env._advance(targets, SAMPLE_GAP)
            watch.observe(self.adc())
            current = self.support()
            support_count = int(current[0].sum())
            self.support_min = min(self.support_min, support_count)
            self.samples += 1
            self.low_support += support_count < 3
            sliding = current[0] & prior[0]
            self.continuous_slip.extend(np.linalg.norm(current[1] - prior[1], axis=1)[sliding])
            if np.any(lifting & (part >= 0.4) & (part <= 0.6)):
                clearance = self.env.data.geom_xpos[self.feet, 2] - self.env.model.geom_size[self.feet, 0]
                self.swing_clearance.extend(clearance[lifting & (part >= 0.4) & (part <= 0.6)])
            prior = current
        self.last_stride = stride.copy()
        self.env.hip_ticks = targets[::2] / (HIP_SIGN * TICK)
        self.sweep_hint = watch.direction
        return targets

    def result(self):
        return {**super().result(), "min_ground_contact_feet": self.support_min if self.samples else None,
                "fraction_samples_below_three_contacts": self.low_support / self.samples if self.samples else None,
                "mean_contact_foot_displacement_m": float(np.mean(self.continuous_slip)) if self.continuous_slip else None,
                "mean_mid_swing_clearance_m": float(np.mean(self.swing_clearance)) if self.swing_clearance else None}


def evaluate(profile, cases, scale, seconds, slow_left=False):
    suite = courses(scale)
    results = []
    for name, seed, mirror in cases:
        track = Track(suite[name] * [1, -1 if mirror else 1])
        trial = PhaseTrial(track, Gait(), seed, profile)
        if slow_left:
            trial.env.target_rate[:6] *= 0.73
        results.append({"track": name, "seed": seed, "mirrored": mirror, **trial.run(seconds)})
    return results


def score(profile, cases, scale, seconds, slow_left):
    trials = evaluate(profile, cases, scale, seconds, slow_left)
    auxiliary = []
    for row in trials:
        finish = row["finish_seconds"]
        progress = row["progress_m"] / row["track_length_m"]
        support = row["fraction_samples_below_three_contacts"] or 0
        slip = min((row["mean_contact_foot_displacement_m"] or 0) / 0.002, 1)
        swing = 0 if row["mean_mid_swing_clearance_m"] is None else max(0, 1 - row["mean_mid_swing_clearance_m"] / 0.01)
        timing = 0.65 * (finish / seconds if finish is not None else 1 - 0.45 * progress)
        auxiliary.append(timing + 0.13 * support + 0.06 * slip + 0.05 * min(swing, 1))
    cost = sum(row["outcome"] != "finished" for row in trials) + mean(auxiliary)
    return dict(profile=profile, cost=cost, trials=trials)


def search(executor, method, seed, profile, tied, generations, population, seconds):
    slow_left = method == "e13"
    rows = 3 if tied else 6
    start = (np.asarray(profile)[[0, 1, 2]] if tied else np.asarray(profile))
    columns = 4 if method == "e10" else 5
    vector = ((start - BASE) / WIDTH)[:, :columns].reshape(-1)
    strategy = cma.CMAEvolutionStrategy(vector.tolist(), 0.32, dict(bounds=[-1, 1], seed=seed, popsize=population, verbose=-9))
    evaluate_dev = partial(score, cases=TRAIN_CASES, scale=(1, 1), seconds=seconds, slow_left=slow_left and not tied)
    records = [evaluate_dev(profile)]
    for generation in range(generations):
        population_vectors = strategy.ask()
        profiles = [decode(candidate, method, tied) for candidate in population_vectors]
        assert all(len(item) == 6 for item in profiles) and len(vector) == rows * columns
        generation_results = list(executor.map(evaluate_dev, profiles))
        strategy.tell(population_vectors, [row["cost"] for row in generation_results])
        records.extend(generation_results)
        print(f"{method} {'tied' if tied else 'free'} generation {generation + 1}: best {min(r['cost'] for r in records):.3f}", flush=True)
    finalists = [records[0], *sorted(records[1:], key=lambda row: row["cost"])[:3]]
    validate = partial(score, cases=VALIDATION_CASES, scale=VALIDATION_SCALE, seconds=seconds, slow_left=slow_left and not tied)
    validated = list(executor.map(validate, (row["profile"] for row in finalists)))
    return min(validated, key=lambda row: row["cost"])["profile"], dict(development=records, validated=validated)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("method", choices=("e10", "e13"))
    parser.add_argument("--generations", type=int, default=3)
    parser.add_argument("--population", type=int, default=6)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--seed", type=int, default=77)
    parser.add_argument("--seconds", type=float, default=90)
    parser.add_argument("--output", type=Path, default=Path("dist/sim/asymmetric"))
    args = parser.parse_args()
    if args.population < 4 or min(args.workers, args.generations, args.seed) < 1 or not 0 < args.seconds < 3600:
        parser.error("positive worker, generation, seed, and time options required; population at least four")
    stages = {}
    default = np.tile(BASE, (6, 1)).tolist()
    profile = default
    with ProcessPoolExecutor(max_workers=args.workers) as executor:
        if args.method == "e13":
            profile, stages["tied"] = search(executor, args.method, args.seed, profile, True,
                                              args.generations, args.population, args.seconds)
        tied = profile
        profile, stages["free"] = search(executor, args.method, args.seed + 1, profile, False,
                                         args.generations, args.population, args.seconds)
        choices = {"symmetric_phase": default, "selected": profile}
        if args.method == "e13":
            choices["paired"] = tied
        benchmark = (("holdout", HOLDOUT_CASES, HOLDOUT_SCALE), ("audit", AUDIT_CASES, AUDIT_SCALE))
        results = {}
        for label, cases, scale in benchmark:
            for name, choice in choices.items():
                for condition in ("nominal", "slow_left"):
                    results[f"{label}_{name}_{condition}"] = executor.submit(evaluate, choice, cases, scale,
                                                                              args.seconds, condition == "slow_left")
        results = {key: row.result() for key, row in results.items()}
    report = dict(method=args.method, seed=args.seed, seconds=args.seconds, stages=stages,
                  fields=["phase_offset_cycles", "stance_duty", "stride_multiplier", "lift_multiplier", "neutral_ticks"],
                  profiles=choices, trials=results)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / f"{args.method}.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    for name, rows in results.items():
        print(f"{name} {sum(row['outcome'] == 'finished' for row in rows)}/{len(rows)} finished", flush=True)


if __name__ == "__main__":
    main()
