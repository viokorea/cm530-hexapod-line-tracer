"""Train matched FSM-free and bounded residual PPO on the frozen Lab-02 Twin."""
from argparse import ArgumentParser
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from functools import partial
from hashlib import sha256
from itertools import product
from pathlib import Path
from statistics import mean, median
import subprocess

import gymnasium as gym
import mujoco
import numpy as np
from stable_baselines3 import PPO
import torch

from benchmark import Trial
from controller import WHITE, DARK
from field_candidates import FieldEnv
from learning import PolicyEnv, policy_cases
from navigation import NavigationEnv, NavigationPolicy, export_actor
from physics_study import Physics, candidate, dump
from stress import StressTrial
from track import courses


MODEL_SHA = "268997a3e4d2561ae7d945dbc633371b36a57c24cffbcb3c7c42d17a708f1d10"
METHODS = ("e9", "e15", "residual")
TRAIN_COURSES = ("straight", "curve", "corner", "s-bend")
HELD_OUT = ("hairpin", "mixed")
AUDIT_CASES = [(course, seed, bool(seed % 2)) for course, seed in
               product(("straight", "corner", *HELD_OUT), (741, 742, 743, 744))]
AUDIT_SCALE = (0.73, 0.64)
BUDGET_S = 75


@dataclass(frozen=True)
class Domain:
    model: str
    rate: float = 1
    noise: int = 0
    loss: bool = False
    drop_landing: bool = False


DOMAINS = {
    "nominal": Domain("nominal"),
    "low-grip": Domain("edge"),
    "pad": Domain("pad"),
    "rf-noise": Domain("mid", .64, 7),
    "forced-loss": Domain("nominal", loss=True),
    "combined": Domain("mid", .66, 8, True, True),
}
MIX = (DOMAINS["nominal"], DOMAINS["nominal"], DOMAINS["nominal"], DOMAINS["low-grip"],
       DOMAINS["pad"], Domain("mid", .69, 4), DOMAINS["forced-loss"], Domain("mid", .73, 5, True, True))


class TrainingFieldEnv(FieldEnv):
    def _advance(self, target, duration):
        super()._advance(target, duration)
        # The benchmark only needs phase/stop counters in this study.
        self.hip_trace.clear()


class FieldTrial(StressTrial):
    def __init__(self, track, gait, seed, *, models, condition, cpg=False):
        self.domain = MIX[np.random.default_rng(seed + 9_211).integers(len(MIX))] if condition == "train" else DOMAINS[condition]
        env_factory = partial(TrainingFieldEnv, profile="v16-land-retry",
                              rf_rate=self.domain.rate, drop_landing=self.domain.drop_landing)
        super().__init__(track, gait, seed, cpg=cpg, scenario="forced-loss" if self.domain.loss else "clean",
                         model_path=models / (self.domain.model + ".xml"), white=WHITE, dark=DARK,
                         env_factory=env_factory, preserve_recovery_travel=True)

    def adc(self):
        readings = Trial.adc(self)
        if self.domain.noise:
            readings = np.rint(readings + self.rng.normal(0, self.domain.noise, 2)).astype(int)
        return readings

    def step(self, time_limit, adjustment=(0, 0, 1)):
        left, right = self.observe()
        if (self.controller.search_steps or self.controller.corner_steps or self.sweep_hint
                or max(left, right) < 25 or abs(int(left) - int(right)) > 22):
            adjustment = (0, 0, 1)
        super().step(time_limit, adjustment)

    def record_motion(self, time_limit):
        if self.env.failed_phase:
            Trial.record_motion(self, time_limit)
            self.outcome = "feedback_stop"
        else:
            super().record_motion(time_limit)

    def result(self):
        return {**super().result(), "stop_phase": self.env.failed_phase,
                "extra_sweep_checks_passed": self.env.extra_sweep_passes,
                "land_resends": self.env.resends, "land_resend_passes": self.env.resend_passes,
                "unsent_landing": bool(self.env.drop_count)}


class ResidualEnv(PolicyEnv):
    def __init__(self, trial_factory):
        super().__init__(2, False, BUDGET_S, trial_factory=trial_factory)
        self.action_space = gym.spaces.Box(-1, 1, (1,), np.float32)
        self.observation_space = gym.spaces.Box(0, 1, (4,), np.float32)

    def observe(self):
        frame = (self.trial.observe() / 100).astype(np.float32)
        if not self.history:
            self.history.append(frame)
        self.history.append(frame)
        return np.concatenate(self.history)

    def step(self, action):
        # Existing v16 residual scaler uses 8 ticks; halve the normalized request.
        return super().step(np.array([np.clip(float(action[0]), -1, 1) * .5, 0, 0], np.float32))


def make_env(method, models, condition):
    factory = partial(FieldTrial, models=models, condition=condition)
    if method in ("e9", "e15"):
        env = NavigationEnv(method == "e15", trial_factory=factory)
    else:
        env = ResidualEnv(factory)
    env.time_limit = BUDGET_S
    suite = courses(scale=(.69, .69))
    env.suite = {key: suite[key] for key in TRAIN_COURSES}
    return env


def export_residual(model, out):
    policy = model.policy
    layers = [m for m in policy.mlp_extractor.policy_net if isinstance(m, torch.nn.Linear)] + [policy.action_net]
    weights = [(layer.weight.detach().cpu().numpy(), layer.bias.detach().cpu().numpy()) for layer in layers]
    values = np.random.default_rng(902).uniform(0, 1, size=(256, 4)).astype(np.float32)
    model_prediction = model.predict(values, deterministic=True)[0]
    result = values
    for index, (matrix, shift) in enumerate(weights):
        result = result @ matrix.T + shift
        result = np.maximum(result, 0) if index < len(weights)-1 else np.clip(result, -1, 1)
    error = float(np.max(np.abs(result-model_prediction)))
    if error > 1e-5:
        raise ValueError(f"residual export parity failed: {error}")
    dump(out, {"observations": ["previous_IV", "previous_I", "current_IV", "current_I"],
               "normalization": "filtered darkness / 100", "hidden_activation": "relu",
               "action": "signed steering correction up to 4 ticks, only ordinary follow",
               "action_clipped": [-1, 1], "checked_max_absolute_error": error,
               "layers": [{"weight": m.tolist(), "bias": b.tolist()} for m, b in weights]})


def run_job(job):
    method, seed, nsteps, out = job
    torch.set_num_threads(1)
    name = "v16" if method == "v16" else f"{method}-{seed}"
    destination = out / name
    destination.mkdir(exist_ok=False)
    models = out / "models"
    model = None
    if method in METHODS:
        env = make_env(method, models, "train")
        options = ({"activation_fn": torch.nn.ReLU, "net_arch": [16, 16]} if method == "residual" else {})
        model = PPO(NavigationPolicy if method in ("e9", "e15") else "MlpPolicy", env,
                    n_steps=128, batch_size=64, learning_rate=3e-4, gamma=.985,
                    seed=seed, device="cpu", policy_kwargs=options)
        if method in ("e9", "e15"):
            with torch.no_grad():
                model.policy.action_net.bias[0] = .55
                model.policy.log_std.fill_(-.7)
        print(f"{name} training {nsteps} decisions", flush=True)
        model.learn(nsteps)
        model.save(destination / "policy")
        if method in ("e9", "e15"):
            export_actor(model.policy, destination / "actor.json")
        else:
            export_residual(model, destination / "actor.json")
        env.close()
        print(f"{name} checkpoint saved", flush=True)

    def predict(observation):
        return np.zeros(1, np.float32) if model is None else model.predict(observation, deterministic=True)[0]

    rows = []
    for condition in DOMAINS:
        env = make_env(method, models, condition)
        group = policy_cases(env, predict, AUDIT_CASES, AUDIT_SCALE)
        rows.extend({"condition": condition, **row} for row in group)
        env.close()
        print(f"{name} {condition}: {sum(r['outcome']=='finished' for r in group)}/{len(group)}", flush=True)
        dump(destination / "trials.json", rows)
    return name, rows


def summarize(rows):
    outcomes = Counter(r["outcome"] for r in rows)
    finished = [r["finish_seconds"] for r in rows if r["finish_seconds"] is not None]
    return {"trials": len(rows), "outcomes": dict(outcomes), "finished": len(finished),
            "holdout_finished": sum(r["outcome"] == "finished" and r["track"] in HELD_OUT for r in rows),
            "feedback_stops": outcomes["feedback_stop"],
            "stop_phases": dict(Counter(r["stop_phase"] for r in rows if r["stop_phase"])),
            "falls": outcomes["fallen"],
            "mean_completed_fraction": float(mean(np.clip(r["max_progress_m"] / r["track_length_m"], 0, 1) for r in rows)),
            "forced_disturbance_reaches": sum(r["disturbance_applied"] for r in rows),
            "forced_disturbance_recoveries": sum(r["recovery_after_disturbance_half_steps"] is not None for r in rows),
            "penalized_time_s": (sum(finished) + (len(rows)-len(finished))*BUDGET_S)/len(rows),
            "median_finish_s": median(finished) if finished else None}


def eligibility(base, result):
    baseline, challenger = summarize(base), summarize(result)
    assert [(x["condition"], x["track"], x["seed"]) for x in base] == [
            (x["condition"], x["track"], x["seed"]) for x in result]
    paired = [(a["mean_lateral_error_m"], b["mean_lateral_error_m"]) for a, b in zip(base, result)
              if a["outcome"] == b["outcome"] == "finished"]
    ratio = mean(b for _, b in paired) / max(mean(a for a, _ in paired), 1e-12) if paired else None
    checks = {key: challenger[key] >= baseline[key]
              for key in ("finished", "holdout_finished", "forced_disturbance_reaches", "forced_disturbance_recoveries")}
    checks.update({key: challenger[key] <= baseline[key] for key in ("feedback_stops", "falls")})
    checks["useful_improvement"] = (challenger["penalized_time_s"] <= .98*baseline["penalized_time_s"]
                                   or (ratio is not None and ratio <= .90))
    return {"screen_pass": all(checks.values()), "checks": checks, "paired_finishes": len(paired),
            "paired_error_ratio": ratio,
            "penalized_time_difference_s": challenger["penalized_time_s"]-baseline["penalized_time_s"]}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=Path(__file__).with_name("cm530-v10-robotis.xml"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--steps", type=int, default=16384)
    parser.add_argument("--workers", type=int, default=7)
    args = parser.parse_args()
    if args.steps <= 0 or args.steps % 128:
        parser.error("steps must be a positive multiple of 128")
    model_hash = sha256(args.model.read_bytes()).hexdigest()
    if model_hash != MODEL_SHA:
        parser.error("base model SHA-256 differs from the registered frozen Twin")
    out = args.output.resolve()
    out.mkdir(parents=True)
    models = out / "models"
    models.mkdir()
    for name, physics in {"nominal": Physics(), "edge": Physics(sliding=.06),
                          "pad": Physics(sliding=.12, shape="pad", dim=6), "mid": Physics(sliding=.48)}.items():
        (models / (name + ".xml")).write_text(candidate(args.model, physics), encoding="utf-8")
    dump(out / "plan.json", {"source_base_commit": subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
                            "frozen_sha256": model_hash, "mujoco_version": mujoco.__version__,
                            "script_sha256": sha256(Path(__file__).read_bytes()).hexdigest(),
                            "train_steps_per_seed": args.steps, "audit_cases": AUDIT_CASES, "audit_scale": AUDIT_SCALE,
                            "model_sha256": {p.name: sha256(p.read_bytes()).hexdigest() for p in models.glob("*.xml")}})
    jobs = [(method, seed, args.steps, out) for method, seed in [("v16", 0), *product(METHODS, (42, 43))]]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = dict(pool.map(run_job, jobs))
    base = results["v16"]
    model_screen = {name: eligibility(base, rows) for name, rows in results.items() if name != "v16"}
    methods = {m: all(model_screen[f"{m}-{seed}"]["screen_pass"] for seed in (42, 43)) for m in METHODS}
    dump(out / "summary.json", {"runs": {name: {"overall": summarize(rows), "conditions": {
             condition: summarize([r for r in rows if r["condition"] == condition]) for condition in DOMAINS}}
             for name, rows in results.items()}, "seed_screen": model_screen, "both_seeds_pass": methods})
    print("Promotion screen", methods, flush=True)


if __name__ == "__main__":
    main()
