"""Compare the executable v16 feedback profiles on paired Lab-02 hypotheses."""
import argparse
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import asdict
from functools import partial
import gzip
from hashlib import sha256
import json
from pathlib import Path
from statistics import mean
import subprocess

import numpy as np

from benchmark import Trial
from controller import DARK, WHITE
from physics_study import Physics, candidate, dump
from robust_study import BoundedTrackEnv
from track import Track, courses
from train import Gait, LEG_NAMES, TICK

PROFILES = ("v16", "v16-sweep", "v16-land-retry")
DURATION = 75.0
SEEDS = (641, 642, 643, 644)
COURSES = ("straight", "curve", "corner")
ENVIRONMENTS = {
    "v10-reference": (False, Physics(), 1.0, False),
    "robotis-reference": (True, Physics(), 1.0, False),
    "robotis-low-grip": (True, Physics(sliding=.06), 1.0, False),
    "robotis-pad": (True, Physics(sliding=.12, shape="pad", dim=6), 1.0, False),
    "rf-lag": (True, Physics(sliding=.48), .70, False),
    "rf-severe-lag": (True, Physics(sliding=.48), .48, False),
    "landing-write-drop": (True, Physics(sliding=.48), 1.0, True),
    "combined": (True, Physics(sliding=.48), .70, True),
}


class FieldEnv(BoundedTrackEnv):
    def __init__(self, *, model_path, profile, rf_rate, drop_landing):
        super().__init__(model_path=model_path, delay_ms=0, feedback_gate=True)
        self.profile = profile
        self.rf_rate = rf_rate
        self.drop_landing = drop_landing

    def reset(self, *, seed=None, options=None):
        self.index = -1
        self.arm_drop = False
        self.stale_land = False
        self.drop_count = 0
        self.resends = 0
        self.resend_passes = 0
        self.extra_sweep_passes = 0
        self.hip_trace = []
        self.gate_error = None
        result = super().reset(seed=seed, options=options)
        self.target_rate[10] *= self.rf_rate
        return result

    def _half_cycle(self, tripod, stride, gait=Gait(), sweep=None, sample_wait=.056):
        self.index += 1
        return super()._half_cycle(tripod, stride, gait, sweep, sample_wait)

    def _advance(self, target, duration):
        if self.arm_drop:
            self.arm_drop = False
            self.stale_land = True
            self.drop_count += 1
        super()._advance(self.requested if self.stale_land else target, duration)
        self.hip_trace.append((float(self.data.time), np.rad2deg(self.data.qpos[7::2]).copy()))

    def _check_phase(self, phase, tripod, target):
        observed = [0, 10] if phase == "sweep" else ([1, 9] if tripod == 0 else [3, 11])
        sweep_extra = self.profile != "v16" and phase == "sweep"
        land_resend = self.profile == "v16-land-retry" and phase == "land"
        attempts = 6 if land_resend else 5 if sweep_extra else 3
        for attempt in range(attempts):
            errors = (self.data.qpos[7:][observed] - target[observed]) / TICK
            if max(abs(errors)) <= 10 + 1e-10:
                self.extra_sweep_passes += int(sweep_extra and attempt >= 3)
                self.resend_passes += int(land_resend and attempt >= 3)
                if phase == "sweep" and self.drop_landing and self.index == 3:
                    self.arm_drop = True
                return True
            if attempt == 2 and land_resend:
                self.resends += 1
                self.stale_land = False
                # Firmware polls once at 1 ms, then waits 70 ms after retransmitting.
                self._advance(target, .070)
            elif attempt + 1 < attempts:
                self.feedback_retries += 1
                self._advance(target, .020)
        self.failed_phase = phase
        self.gate_error = errors.tolist()
        return False


def trial_run(model, profile, domain, course, seed):
    _, _, rf_rate, drop_landing = ENVIRONMENTS[domain]
    route = courses(scale=(.67, .67))[course].copy()
    route[:, 1] *= -1 if seed % 2 else 1
    track = Track(route)
    factory = partial(FieldEnv, profile=profile, rf_rate=rf_rate, drop_landing=drop_landing)
    trial = Trial(track, Gait(), seed, model_path=model, env_factory=factory, white=WHITE, dark=DARK)
    env = trial.env
    trace = [[0, *trial.position.tolist(), env._info()["yaw"]]]
    while trial.outcome is None:
        trial.step(DURATION)
        info = env._info()
        trace.append([round(trial.elapsed, 4), round(info["x"], 6), round(info["y"], 6), round(info["yaw"], 6)])
        if env.failed_phase:
            trial.outcome = "feedback_stop"
    metrics = trial.result()
    t, hip = zip(*env.hip_trace)
    uniform = np.arange(trial.start_time, t[-1], .35)
    spread = (((np.percentile([np.interp(uniform, t, p) for p in np.asarray(hip).T], 95, axis=1)
                - np.percentile([np.interp(uniform, t, p) for p in np.asarray(hip).T], 5, axis=1)) / 2).tolist()
              if len(uniform) >= 12 else None)
    result = {"model": model.name, "profile": profile, "domain": domain, "course": course, "seed": seed,
              "outcome": trial.outcome, "elapsed_s": trial.elapsed, "halfsteps": trial.half_steps,
              "progress_fraction": float(np.clip(trial.max_progress / track.length, 0, 1)),
              "sweep_extra_passes": env.extra_sweep_passes, "land_resends": env.resends,
              "land_resend_passes": env.resend_passes, "injected_landing_drops": env.drop_count,
              "stop_phase": env.failed_phase, "stop_error_ticks": env.gate_error,
              "hip_half_span_deg": spread, "events": dict(trial.events),
              "mean_lateral_error_m": metrics["mean_lateral_error_m"]}
    return result, {"route": route.tolist(), "samples": trace}


def dispatch(job):
    return trial_run(*job)


def summarize(results):
    rows = []
    grouped = defaultdict(list)
    for r in results:
        grouped[(r["domain"], r["profile"])].append(r)
    for (domain, profile), group in grouped.items():
        outcomes = Counter(r["outcome"] for r in group)
        finished = [r["elapsed_s"] for r in group if r["outcome"] == "finished"]
        rows.append({"domain": domain, "profile": profile, "trials": len(group),
                     "finished": len(finished), "outcomes": dict(outcomes),
                     "stop_phases": dict(Counter(r["stop_phase"] for r in group if r["stop_phase"])),
                     "mean_progress_pct": round(100 * mean(r["progress_fraction"] for r in group), 1),
                     "penalized_mean_s": round((sum(finished) + DURATION*(len(group)-len(finished))) / len(group), 2),
                     "sweep_extra_passes": sum(r["sweep_extra_passes"] for r in group),
                     "land_resends": sum(r["land_resends"] for r in group),
                     "land_resend_passes": sum(r["land_resend_passes"] for r in group),
                     "injected_landing_drops": sum(r["injected_landing_drops"] for r in group)})
    return rows


def camera_proxy(files):
    summary = []
    for path in files:
        with path.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        by_frame = defaultdict(dict)
        for row in rows:
            by_frame[int(row["frame"])][int(row["tag"])] = float(row["tag_angle_deg"])
        legs = {}
        for tag, leg in zip(range(5, 11), LEG_NAMES):
            paired = np.deg2rad([frame[tag] - frame[0] for frame in by_frame.values() if {0, tag} <= frame.keys()])
            if not len(paired):
                continue
            center = np.angle(np.mean(np.exp(1j * paired)))
            relative = np.rad2deg(np.angle(np.exp(1j*(paired-center))))
            lo, hi = np.percentile(relative, [5, 95])
            legs[leg] = {"n": len(relative), "half_span_deg": round(float((hi-lo)/2), 2)}
        summary.append({"clip": path.name.removesuffix("-tags.csv"), "frames": len(by_frame),
                        "sampling_s": .35, "legs": legs})
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--v10", required=True, type=Path)
    parser.add_argument("--vendor", type=Path, default=Path("sim/cm530-v10-robotis.xml"))
    parser.add_argument("--video-tags", nargs="+", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    inputs = {p.name: sha256(p.read_bytes()).hexdigest() for p in (args.v10, args.vendor, *args.video_tags)}
    inputs["script"] = sha256(Path(__file__).read_bytes()).hexdigest()
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    cases = {}
    for domain, (vendor, physics, rf_rate, drop) in ENVIRONMENTS.items():
        source = args.vendor if vendor else args.v10
        path = args.output / f"{domain}.xml"
        path.write_text(candidate(source, physics), encoding="utf-8")
        cases[domain] = {"source": source.name, "settings": asdict(physics), "rf_hip_target_rate": rf_rate,
                         "inject_one_land_write_drop_at_halfstep": 4 if drop else None,
                         "model_sha256": sha256(path.read_bytes()).hexdigest()}
    dump(args.output / "plan.json", {"base_commit": commit, "budget_s": DURATION, "courses": COURSES, "seeds": SEEDS,
                                    "profiles": PROFILES, "inputs_sha256": inputs, "cases": cases})
    jobs = [(args.output / f"{domain}.xml", profile, domain, course, seed)
            for domain in cases for profile in PROFILES for course in COURSES for seed in SEEDS]
    results, previews = [], {}
    with ProcessPoolExecutor(max_workers=args.workers) as pool, gzip.open(args.output / "traces.jsonl.gz", "wt", encoding="utf-8") as stream:
        for i, (row, trace) in enumerate(pool.map(dispatch, jobs, chunksize=2), 1):
            results.append(row)
            stream.write(json.dumps({"key": [row[k] for k in ("domain", "profile", "course", "seed")], **trace}) + "\n")
            if row["seed"] == SEEDS[0]:
                previews["/".join(row[k] for k in ("domain", "profile", "course"))] = trace
            if i % 72 == 0 or i == len(jobs):
                print(f"{i}/{len(jobs)}", flush=True)
    dump(args.output / "runs.json", results)
    proxies = camera_proxy(args.video_tags)
    dump(args.output / "dashboard-data.json", {"cases": cases, "summary": summarize(results), "runs": results,
                                                "video_proxy": proxies, "preview": previews, "budget_s": DURATION})


if __name__ == "__main__":
    main()
