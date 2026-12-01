"""Compare bounded CM-530 policies across explicit unmeasured dynamics scenarios."""

import argparse
from collections import deque
from dataclasses import asdict, dataclass
from functools import partial
import json
from pathlib import Path
from statistics import mean, median

import numpy as np
from stable_baselines3 import PPO
import torch

from learning import PolicyEnv, policy_cases
from navigation import NavigationEnv, NavigationPolicy
from stress import StressTrial, heuristic
from track import courses
from train import Gait, SENSOR_EDGE_WIDTH, TICK, TRACK_HALF_WIDTH, TrackEnv


WHITE = np.array([475, 465])
DARK = np.array([276, 183])
HOLDOUT = [(name, seed, bool(seed % 2)) for name in courses() for seed in (310, 311)]
TRACK_SCALE = (1.03, 0.92)
LEARNED = ("e4", "e5", "e7", "e9", "e15")
SCENARIOS = ("nominal", "slow-actuation", "low-grip-ir", "forced-loss", "combined")
EXTRA_SCENARIOS = ("speed-envelope",)


@dataclass(frozen=True)
class Domain:
    rates: tuple = (1.0, 1.0)
    delay_ms: float = 0
    friction: float | None = None
    torque_scale: float = 1.0
    ir_spacing_mm: float = 29
    ir_edge_m: float = SENSOR_EDGE_WIDTH
    noise_adc: float = 0
    dropout: float = 0
    forced_loss: bool = False


def domain_for(name, seed):
    rng = np.random.default_rng(seed + 10_019)
    if name in ("train", "train-speed-envelope"):
        if name == "train-speed-envelope" and seed % 4 == 0:
            return Domain(friction=rng.uniform(0.055, 0.14), ir_spacing_mm=rng.uniform(23, 35),
                          ir_edge_m=rng.uniform(0.009, 0.017), noise_adc=rng.uniform(3, 10))
        if rng.random() < 0.20:
            return Domain()
        rate = rng.uniform(0.42, 0.90)
        bias = rng.uniform(0.78, 1.0)
        rates = (rate * bias, rate)
        if seed % 2:
            rates = rates[::-1]
        return Domain(rates, rng.uniform(12, 40), rng.uniform(0.23, 0.92), rng.uniform(0.58, 1.0),
                      rng.uniform(22, 36), rng.uniform(0.008, 0.018), rng.uniform(0, 12),
                      rng.uniform(0, 0.07), rng.random() < 0.20)
    slow = (0.52, 0.70) if seed % 2 else (0.70, 0.52)
    severe = (0.34, 0.60) if seed % 2 else (0.60, 0.34)
    return {
        "nominal": Domain(),
        "speed-envelope": Domain(friction=0.08 if seed % 2 else 0.125, ir_spacing_mm=29,
                                 noise_adc=6, dropout=0.04),
        "slow-actuation": Domain(slow, 32, None, 0.72),
        "low-grip-ir": Domain(friction=0.23, ir_spacing_mm=23, ir_edge_m=0.017, noise_adc=11, dropout=0.07),
        "forced-loss": Domain(friction=0.55, noise_adc=5, forced_loss=True),
        "combined": Domain(severe, 48, 0.19, 0.50, 36, 0.019, 15, 0.09, True),
    }[name]


class BoundedTrackEnv(TrackEnv):
    """Model a delayed, rate-limited command, with bounds relative to HOME."""

    limit_low = np.tile([-56, -50], 6) * TICK
    limit_high = np.tile([56, 0], 6) * TICK

    def __init__(self, *, model_path, delay_ms, feedback_gate=False, max_feedback_retries=2):
        super().__init__(model_path=model_path)
        self.delay_steps = round(delay_ms / (1000 * self.step_time))
        self.feedback_gate = feedback_gate
        self.max_feedback_retries = max_feedback_retries

    def reset(self, *, seed=None, options=None):
        self.failed_phase = None
        self.feedback_retries = 0
        self.pending = deque()
        self.requested = np.zeros(12)
        self.active_target = np.zeros(12)
        return super().reset(seed=seed, options=options)

    def _advance(self, target, duration):
        target = np.clip(target, self.limit_low, self.limit_high)
        start = round(self.data.time / self.step_time)
        end = start + max(1, round(duration / self.step_time))
        if not np.array_equal(target, self.requested):
            self.requested = target
            self.pending.append((start + self.delay_steps, target))
        while self.pending and self.pending[0][0] < end:
            activation, target = self.pending.popleft()
            if activation > start:
                super()._advance(self.active_target, (activation - start) * self.step_time)
                start = activation
            self.active_target = target
        if end > start:
            super()._advance(self.active_target, (end - start) * self.step_time)


    def _check_phase(self, phase, tripod, target):
        observed = [0, 10] if phase == "sweep" else ([1, 9] if tripod == 0 else [3, 11])
        for attempt in range(self.max_feedback_retries + 1):
            error = np.abs(self.data.qpos[7:][observed] - target[observed]) / TICK
            if np.max(error) <= 10:
                return True
            if attempt < self.max_feedback_retries:
                self.feedback_retries += 1
                self._advance(target, 0.020)
        self.failed_phase = phase
        return False

    def _half_cycle(self, tripod, stride, gait=Gait(), sweep=None, sample_wait=0.056):
        return super()._half_cycle(tripod, stride, gait, sweep, sample_wait,
                                   self._check_phase if self.feedback_gate else None)


class DomainTrial(StressTrial):
    def __init__(self, track, gait, seed, *, domain_name, model_path, cpg=False,
                 derivative_gain=0, diagnostics=False, guarded_recovery=False, feedback_gate=False,
                 max_feedback_retries=2):
        self.domain = domain_for(domain_name, seed)
        super().__init__(track, gait, seed, cpg=cpg, scenario="forced-loss" if self.domain.forced_loss else "clean",
                         model_path=model_path, white=WHITE, dark=DARK, derivative_gain=derivative_gain,
                         contact_metrics=diagnostics, preserve_recovery_travel=guarded_recovery,
                         env_factory=partial(BoundedTrackEnv, delay_ms=self.domain.delay_ms, feedback_gate=feedback_gate,
                                             max_feedback_retries=max_feedback_retries))
        model = self.env.model
        self.env.target_rate *= np.repeat(self.domain.rates, 6)
        if self.domain.friction is not None:
            model.geom_friction[[self.env.ground_id, *self.feet], 0] = self.domain.friction
        model.actuator_forcerange *= self.domain.torque_scale
        model.site_pos[self.env.ir_ids, 1] = np.array([1, -1]) * self.domain.ir_spacing_mm / 2000
        self.landed_samples = 0
        self.low_support = 0
        self.tracking_exceeds_10 = 0

    def adc(self):
        distance = self.track.darkness_distance(self.env.data.site_xpos[self.env.ir_ids, :2])
        edge = self.domain.ir_edge_m
        darkness = np.clip((TRACK_HALF_WIDTH + edge - distance) / (2 * edge) + self.env.sensor_bias, 0, 1)
        adc = WHITE - darkness * (WHITE - DARK)
        if self.domain.noise_adc:
            adc += self.rng.normal(0, self.domain.noise_adc, 2)
        if self.domain.dropout:
            adc = np.where(self.rng.random(2) < self.domain.dropout, WHITE, adc)
        return np.rint(np.clip(adc, 0, 1023)).astype(int)

    def step(self, time_limit, adjustment=(0, 0, 1)):
        if self.preserve_recovery_travel:
            left, right = self.observe()
            if (self.controller.search_steps or self.controller.corner_steps or self.sweep_hint
                    or max(left, right) < 25 or abs(right - left) > 22):
                adjustment = (0, 0, 1)
        super().step(time_limit, adjustment)

    def record_motion(self, time_limit):
        if self.contact_metrics:
            self.landed_samples += 1
            self.low_support += int(np.count_nonzero(self.support()[0]) < 3)
            hip_error = np.max(np.abs(self.env.data.qpos[7::2] - self.landed_target[::2])) / TICK
            self.tracking_exceeds_10 += int(hip_error > 10)
        super().record_motion(time_limit)
        if self.env.failed_phase:
            self.outcome = "feedback_stop"

    def result(self):
        return {**super().result(), "domain": asdict(self.domain),
                "landed_below_three_support_fraction": self.low_support / max(1, self.landed_samples),
                "landed_above_10_tick_fraction": self.tracking_exceeds_10 / max(1, self.landed_samples),
                "feedback_stop_phase": self.env.failed_phase, "feedback_retries": self.env.feedback_retries}


def environment(controller, model, domain, seconds, gait, diagnostics=False, guarded_recovery=False,
                feedback_gate=False, max_feedback_retries=2):
    factory = partial(DomainTrial, model_path=model, domain_name=domain, diagnostics=diagnostics,
                      derivative_gain=0.25 if controller == "pd" else 0, guarded_recovery=guarded_recovery,
                      feedback_gate=feedback_gate, max_feedback_retries=max_feedback_retries)
    if controller in ("e9", "e15"):
        env = NavigationEnv(privileged=controller == "e15", trial_factory=factory)
        env.time_limit = seconds
        env.gait = gait
        return env
    return PolicyEnv(8 if controller == "e5" else 2, controller == "e7", seconds, trial_factory=factory, gait=gait)


def metrics(trials, time_limit):
    finishes = [row["finish_seconds"] for row in trials if row["outcome"] == "finished"]
    recovery = [row for row in trials if row["disturbance_applied"]]
    return {"finished": len(finishes), "trials": len(trials),
            "median_finish_s": median(finishes) if finishes else None,
            "penalized_mean_s": (sum(finishes) + (len(trials) - len(finishes)) * time_limit) / len(trials),
            "progress_fraction": mean(np.clip(row["max_progress_m"] / row["track_length_m"], 0, 1) for row in trials),
            "falls": sum(row["outcome"] == "fallen" for row in trials),
            "feedback_stops": sum(row["outcome"] == "feedback_stop" for row in trials),
            "forced_losses": len(recovery),
            "recoveries": sum(row["recovery_after_disturbance_half_steps"] is not None for row in recovery),
            "tracking_violation_fraction": mean(row["landed_above_10_tick_fraction"] for row in trials),
            "low_support_fraction": mean(row["landed_below_three_support_fraction"] for row in trials)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("controller", choices=("v16", "pd", "e2", "heuristic", *LEARNED))
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--steps", type=int, default=8192)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--seconds", type=float, default=90)
    parser.add_argument("--scenarios", nargs="+", choices=(*SCENARIOS, *EXTRA_SCENARIOS), default=SCENARIOS)
    parser.add_argument("--gait-report", type=Path)
    parser.add_argument("--training-domain", choices=("train", "train-speed-envelope"), default="train")
    parser.add_argument("--guarded-recovery", action="store_true")
    parser.add_argument("--feedback-gate", action="store_true", help="Enable simulated v16-like phase tracking checks")
    parser.add_argument("--max-feedback-retries", type=int, default=2, choices=(2, 8),
                        help="20 ms retries per phase, gated by the same 10-tick tolerance")
    parser.add_argument("--gait", type=Path, help="Explicit gait JSON for a fixed E0 run")
    parser.add_argument("--checkpoint", type=Path)
    args = parser.parse_args()
    if args.steps <= 0 or args.steps % 128 or not np.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("steps must be a positive multiple of 128 and seconds positive")
    if args.feedback_gate and args.controller == "e7":
        parser.error("feedback-gate checks staged tripod phases, which e7 bypasses")
    if args.gait and args.gait_report:
        parser.error("--gait and --gait-report are mutually exclusive")
    if args.controller == "e2" and args.gait_report is None:
        parser.error("e2 needs --gait-report")
    torch.set_num_threads(1)
    args.output.mkdir(parents=True)
    gait = Gait() if args.gait_report is None else Gait(**json.loads(
        args.gait_report.read_text(encoding="utf-8"))["selected"]["gait"])
    if args.gait:
        gait = Gait(**json.loads(args.gait.read_text(encoding="utf-8")))
    learned = args.controller in LEARNED
    model = None
    if learned and args.checkpoint:
        model = PPO.load(args.checkpoint, device="cpu")
    elif learned:
        env = environment(args.controller, args.model, args.training_domain, args.seconds, gait,
                          guarded_recovery=args.guarded_recovery, feedback_gate=args.feedback_gate, max_feedback_retries=args.max_feedback_retries)
        navigation = args.controller in ("e9", "e15")
        model = PPO(NavigationPolicy if navigation else "MlpPolicy", env, n_steps=128, batch_size=64,
                    learning_rate=3e-4, gamma=0.98, policy_kwargs={} if navigation else {"net_arch": [32, 32]},
                    seed=args.seed, device="cpu")
        if navigation:
            with torch.no_grad():
                model.policy.action_net.bias[0] = 0.55
                model.policy.log_std.fill_(-0.7)
        print(f"Training {args.controller} seed {args.seed} for {args.steps} decisions", flush=True)
        model.learn(args.steps)
        model.save(args.output / "policy")
        print("Saved checkpoint", flush=True)

    def predict(observation):
        if model is not None:
            return model.predict(observation, deterministic=True)[0]
        if args.controller == "heuristic":
            return heuristic(observation)
        return np.zeros(3)

    results = {}
    for domain in args.scenarios:
        env = environment(args.controller, args.model, domain, args.seconds, gait, diagnostics=True,
                          guarded_recovery=args.guarded_recovery, feedback_gate=args.feedback_gate, max_feedback_retries=args.max_feedback_retries)
        rows = policy_cases(env, predict, HOLDOUT, TRACK_SCALE)
        results[domain] = {"summary": metrics(rows, args.seconds), "trials": rows}
        print(domain, results[domain]["summary"], flush=True)
        report = {"controller": args.controller, "seed": args.seed, "seconds": args.seconds,
                  "source_model": str(args.model), "training_decisions": model.num_timesteps if model else None,
                  "checkpoint": str(args.checkpoint) if args.checkpoint else None,
                  "training_domain": args.training_domain, "guarded_recovery": args.guarded_recovery,
                  "feedback_gate": args.feedback_gate, "max_feedback_retries": args.max_feedback_retries,
                  "gait": asdict(gait), "results": results}
        (args.output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
