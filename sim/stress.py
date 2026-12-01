"""Check candidate robustness against injected IR, actuator and route disturbances."""

import argparse
from functools import partial
import json
from pathlib import Path

import mujoco
import numpy as np
from stable_baselines3 import PPO
import torch

from benchmark import Trial
from controller import WHITE
from learning import PolicyEnv, policy_cases
from track import courses
from train import Gait


SCENARIOS = ("clean", "ir-noise", "slow-left", "forced-loss")
CASES = [(name, seed, mirrored) for name in courses() for seed, mirrored in ((130, False), (131, True))]


class StressTrial(Trial):
    def __init__(self, track, gait, seed, *, cpg=False, scenario, **trial_options):
        super().__init__(track, gait, seed, cpg=cpg, **trial_options)
        self.scenario = scenario
        self.rng = np.random.default_rng(seed + 10_000)
        self.offset_sign = 1 if seed % 2 else -1
        self.disturbance = None
        self.recovered_after = None
        if scenario == "slow-left":
            self.env.target_rate[:6] *= 0.65
            self.env.model.geom_friction[self.env.ground_id, 0] = 0.60

    def adc(self):
        values = super().adc()
        if self.scenario == "ir-noise":
            values = np.rint(values + self.rng.normal(0, 12, 2)).astype(int)
            values = np.where(self.rng.random(2) < 0.08, WHITE, np.clip(values, 0, 1023))
        return values

    def record_motion(self, time_limit):
        super().record_motion(time_limit)
        if self.scenario != "forced-loss":
            return
        if self.disturbance is None:
            if self.outcome or self.progress < 0.42:
                return
            self.disturbance = (self.half_steps, self.events["reacquisitions"])
            tangent = self.track.directions[self.segment]
            normal = np.array([-tangent[1], tangent[0]])
            self.env.data.qpos[:2] += normal * (0.065 * self.offset_sign)
            angle = 0.17 * self.offset_sign
            rotation = np.array([np.cos(angle / 2), 0, 0, np.sin(angle / 2)])
            result = np.empty(4)
            mujoco.mju_mulQuat(result, rotation, self.env.data.qpos[3:7])
            self.env.data.qpos[3:7] = result
            self.env.data.qvel[:6] = 0
            mujoco.mj_forward(self.env.model, self.env.data)
            self.position = self.env.data.qpos[:2].copy()
        elif self.recovered_after is None and self.events["reacquisitions"] > self.disturbance[1]:
            self.recovered_after = self.half_steps - self.disturbance[0]

    def result(self):
        return {**super().result(), "disturbance_applied": self.disturbance is not None,
                "recovery_after_disturbance_half_steps": self.recovered_after}


def heuristic(observation):
    left, right, _, _, _, _, hint = observation[-7:]
    uncertain = abs(right - left) > 0.20 or max(left, right) < 0.25 or hint != 0
    return (0, -0.8, 0.75) if uncertain else (0, 0.8, -0.75)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, default=Path("dist/sim/study/e4.zip"))
    parser.add_argument("--gait-report", type=Path, help="Selected E2 gait from optimize.py")
    parser.add_argument("--controllers", nargs="+", choices=("v16", "e2", "heuristic", "e4", "combined"),
                        default=["v16", "heuristic", "e4"])
    parser.add_argument("--output", type=Path, default=Path("dist/sim/stress.json"))
    parser.add_argument("--scenarios", nargs="+", choices=SCENARIOS, default=SCENARIOS)
    args = parser.parse_args()
    torch.set_num_threads(1)
    if {"e2", "combined"}.intersection(args.controllers) and not args.gait_report:
        parser.error("e2 and combined need --gait-report")
    model = PPO.load(args.checkpoint, device="cpu") if {"e4", "combined"}.intersection(args.controllers) else None
    gait = Gait(**json.loads(args.gait_report.read_text(encoding="utf-8"))["selected"]["gait"]) if args.gait_report else Gait()
    def predict(observation):
        return model.predict(observation, deterministic=True)[0]

    predictions = {"v16": lambda _: np.zeros(3), "e2": lambda _: np.zeros(3), "heuristic": heuristic,
                   "e4": predict, "combined": predict}
    trials = []
    for scenario in args.scenarios:
        for name in args.controllers:
            env = PolicyEnv(2, False, trial_factory=partial(StressTrial, scenario=scenario),
                            gait=gait if name in ("e2", "combined") else Gait())
            results = policy_cases(env, predictions[name], CASES, (0.96, 1.07))
            trials.extend({"controller": name, "scenario": scenario, **row} for row in results)
            completed = sum(row["outcome"] == "finished" for row in results)
            recovered = sum(row["recovery_after_disturbance_half_steps"] is not None for row in results)
            disturbed = sum(row["disturbance_applied"] for row in results)
            print(f"{scenario} {name}: {completed}/{len(results)} finished, {recovered}/{disturbed} forced recoveries", flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({"checkpoint": str(args.checkpoint), "trials": trials},
                                      indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
