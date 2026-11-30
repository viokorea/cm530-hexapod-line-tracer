"""Train and evaluate bounded policies on the half-step line-tracing benchmark."""

import argparse
from collections import deque
import json
from pathlib import Path

import gymnasium as gym
import numpy as np
import torch
from stable_baselines3 import PPO
from torch import nn

from benchmark import Trial, summarize
from optimize import HOLDOUT_CASES, HOLDOUT_SCALE, run_cases
from track import Track, courses
from train import Gait, TICK


METHODS = {"e4": (2, False), "e5": (8, False), "e6": (8, False), "e7": (2, True), "e8": (1, False)}
AUDIT_SCALE = (1.08, 0.89)
AUDIT_CASES = [(name, seed, mirrored) for name in courses()
               for seed, mirrored in ((120, False), (121, True), (122, False), (123, True))]


def adjustment(action):
    steer, stride, pace = np.clip(action, -1, 1)
    return round(float(steer) * 8), round(float(stride) * 5), 1 + float(pace) * 0.12


class PolicyEnv(gym.Env):
    def __init__(self, frames, cpg, time_limit=90, trial_factory=Trial, gait=Gait()):
        self.frames = frames
        self.cpg = cpg
        self.time_limit = time_limit
        self.trial_factory = trial_factory
        self.gait = gait
        self.action_space = gym.spaces.Box(-1, 1, (3,), np.float32)
        self.observation_space = gym.spaces.Box(-1, 1, (frames * 7,), np.float32)
        self.suite = courses()

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if options:
            name, physics_seed, mirror = options["case"]
            points = courses(options.get("scale", HOLDOUT_SCALE))[name]
        else:
            name = self.np_random.choice(list(self.suite))
            physics_seed = int(self.np_random.integers(1_000_000))
            mirror = bool(self.np_random.integers(2))
            points = np.asarray(self.suite[name]) * self.np_random.uniform(0.97, 1.03, size=2)
        track = Track(np.asarray(points) * [1, -1 if mirror else 1])
        self.trial = self.trial_factory(track, self.gait, physics_seed, cpg=self.cpg)
        self.history = deque(maxlen=self.frames)
        self.previous_action = np.zeros(3, dtype=np.float32)
        return self.observe(), {}

    def observe(self):
        readings = self.trial.observe() / 100
        frame = np.array([*readings, *self.previous_action, self.trial.half_steps % 2,
                          self.trial.sweep_hint], dtype=np.float32)
        if not self.history:
            self.history.extend([frame] * self.frames)
        else:
            self.history.append(frame)
        return np.concatenate(self.history)

    def step(self, action):
        action = np.asarray(action, dtype=np.float32)
        trial = self.trial
        before = trial.progress
        elapsed = trial.elapsed
        previous_action = self.previous_action
        passed = trial.events["follow"]
        trial.step(self.time_limit, adjustment(action))
        self.previous_action = action if trial.events["follow"] > passed else np.zeros(3, dtype=np.float32)
        done = trial.outcome is not None
        observation = np.concatenate(self.history) if done else self.observe()
        reward = (18 * (trial.progress - before) - 0.34 * (trial.elapsed - elapsed)
                  - 0.45 * trial.lateral - 0.035 * np.sum(np.abs(self.previous_action - previous_action)))
        if trial.outcome == "finished":
            reward += 6
        elif done:
            reward -= 3 if trial.outcome == "timeout" else 5
        return observation, float(reward), bool(done and trial.outcome != "timeout"), trial.outcome == "timeout", {}


class JointEnv(PolicyEnv):
    """Direct-joint PPO pilot. The policy sets all 12 targets at each control interval."""

    def __init__(self, time_limit):
        super().__init__(1, False, time_limit)
        self.action_space = gym.spaces.Box(-1, 1, (12,), np.float32)
        self.observation_space = gym.spaces.Box(-1, 1, (16,), np.float32)

    def observe(self):
        readings = self.trial.observe() / 100
        joints = np.clip(self.trial.env.data.qpos[7:] / (56 * TICK), -1, 1)
        phase = 2 * np.pi * self.trial.elapsed / 0.60
        return np.array([*readings, *joints, np.sin(phase), np.cos(phase)], np.float32)

    def step(self, action):
        trial = self.trial
        before, start = trial.progress, trial.elapsed
        previous = self.observe()
        trial.readings = None
        if trial.elapsed < self.time_limit:
            target = np.clip(action, -1, 1).copy() * (56 * TICK)
            trial.landed_target = target
            trial.env._advance(target, 0.080)
            trial.phase_seconds["direct_joint"] += trial.elapsed - start
            trial.record_motion(self.time_limit)
        else:
            trial.outcome = "timeout"
        done = trial.outcome is not None
        observation = previous if done else self.observe()
        reward = (18 * (trial.progress - before) - 0.34 * (trial.elapsed - start)
                  - 0.45 * trial.lateral - 0.12 * (1 - trial.min_upright))
        if trial.outcome == "finished":
            reward += 6
        elif done:
            reward -= 3 if trial.outcome == "timeout" else 5
        return observation, float(reward), bool(done and trial.outcome != "timeout"), trial.outcome == "timeout", {}


def teacher(trial):
    """Bounded look-ahead controller using ground-truth pose and track tangent."""
    track = trial.track
    lookahead = min(track.length, trial.progress + 0.22)
    segment = min(len(track.starts) - 1, int(np.searchsorted(track.offsets, lookahead, side="right") - 1))
    target = track.starts[segment] + (lookahead - track.offsets[segment]) * track.directions[segment]
    ahead = target - trial.position
    forward = trial.env.data.xmat[trial.chassis_id, [0, 3]]
    heading_error = np.arctan2(forward[0] * ahead[1] - forward[1] * ahead[0], forward @ ahead)
    steer = -2.0 * heading_error
    straightness = 1 - min(1, abs(heading_error) * 2)
    return np.clip(np.array([steer, 2 * straightness - 1, 1 - 2 * straightness], np.float32), -1, 1)


def student_network(size):
    return nn.Sequential(nn.Linear(size, 32), nn.Tanh(), nn.Linear(32, 32), nn.Tanh(), nn.Linear(32, 3), nn.Tanh())


def student_fit(env, steps, seed):
    """Imitate the teacher and relabel states reached by the current student."""
    rng = np.random.default_rng(seed)
    torch.manual_seed(seed)
    net = student_network(env.observation_space.shape[0])
    optimizer = torch.optim.Adam(net.parameters(), lr=0.002)
    samples, labels = [], []
    observation, _ = env.reset(seed=seed)
    for round_index, count in enumerate(np.array_split(np.arange(steps), 4)):
        for _ in count:
            target = teacher(env.trial)
            samples.append(observation)
            labels.append(target)
            if rng.random() < 0.28 * round_index:
                with torch.no_grad():
                    action = net(torch.from_numpy(observation)).numpy()
            else:
                action = target
            observation, _, stopped, timeout, _ = env.step(action)
            if stopped or timeout:
                observation, _ = env.reset()
        features = torch.from_numpy(np.array(samples))
        expected = torch.from_numpy(np.array(labels))
        for _ in range(12):
            for indices in torch.randperm(len(features)).split(128):
                loss = nn.functional.mse_loss(net(features[indices]), expected[indices])
                optimizer.zero_grad()
                loss.backward()
                optimizer.step()
    return net.eval()


def policy_cases(env, predict, cases, scale):
    results = []
    for name, seed, mirror in cases:
        observation, _ = env.reset(options={"case": (name, seed, mirror), "scale": scale})
        while env.trial.outcome is None:
            observation, _, _, _, _ = env.step(predict(observation))
        results.append({"track": name, "seed": seed, "mirrored": mirror, **env.trial.result()})
    return results


def legacy_cases(checkpoint, time_limit, cases, scale):
    policy = PPO.load(checkpoint, device="cpu")
    suite = courses(scale)
    results = []
    for name, seed, mirror in cases:
        trial = Trial(Track(suite[name] * [1, -1 if mirror else 1]), Gait(), seed)
        previous = trial.observe() / 100
        action = 0.0
        while trial.outcome is None:
            if trial.half_steps % 2 == 0:
                current = trial.observe() / 100
                observation = np.array([*current, *previous, action], dtype=np.float32)
                action = float(policy.predict(observation, deterministic=True)[0][0])
                previous = current
            trial.step(time_limit, (round(12 * action), 0, 1))
        results.append({"track": name, "seed": seed, "mirrored": mirror, **trial.result()})
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("method", choices=("e0", "e1", "e2", "e3", *METHODS, "cpg", "teacher"))
    parser.add_argument("--steps", type=int, default=8192)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--time-limit", type=float, default=90)
    parser.add_argument("--output", type=Path, default=Path("dist/sim/study"))
    parser.add_argument("--legacy-checkpoint", type=Path, default=Path("dist/sim/ppo_steering.zip"))
    parser.add_argument("--checkpoint", type=Path, help="Evaluate a previously trained e4–e8 policy")
    parser.add_argument("--suite", choices=("holdout", "audit"), default="holdout")
    parser.add_argument("--gait-report", type=Path, help="Use the selected gait from a CMA-ES report with E2 or E4")
    args = parser.parse_args()
    if args.steps < 128 or args.seed < 0 or not np.isfinite(args.time_limit) or args.time_limit <= 0:
        parser.error("steps must be at least 128, seed nonnegative and time limit positive and finite")
    if args.checkpoint and args.method not in METHODS:
        parser.error("--checkpoint is for e4–e8; use --legacy-checkpoint for e3")
    if (args.method == "e2" and not args.gait_report) or (args.gait_report and args.method not in ("e2", "e4")):
        parser.error("e2 requires --gait-report; e4 can optionally use it")

    torch.set_num_threads(1)
    args.output.mkdir(parents=True, exist_ok=True)
    cases, scale = (AUDIT_CASES, AUDIT_SCALE) if args.suite == "audit" else (HOLDOUT_CASES, HOLDOUT_SCALE)
    gait = Gait(**json.loads(args.gait_report.read_text(encoding="utf-8"))["selected"]["gait"]) if args.gait_report else Gait()
    if args.method in ("e0", "e1", "e2", "cpg"):
        results = run_cases(gait, cases, args.time_limit, scale, cpg=args.method == "cpg",
                            derivative_gain=0.25 if args.method == "e1" else 0)
    elif args.method == "e3":
        results = legacy_cases(args.legacy_checkpoint, args.time_limit, cases, scale)
    elif args.method == "teacher":
        env = PolicyEnv(8, False, args.time_limit)
        results = policy_cases(env, lambda observation: teacher(env.trial), cases, scale)
    else:
        frames, cpg = METHODS[args.method]
        env = JointEnv(args.time_limit) if args.method == "e8" else PolicyEnv(frames, cpg, args.time_limit, gait=gait)
        if args.method == "e6":
            if args.checkpoint:
                model = student_network(env.observation_space.shape[0]).eval()
                model.load_state_dict(torch.load(args.checkpoint, map_location="cpu", weights_only=True))
            else:
                model = student_fit(env, args.steps, args.seed)
                torch.save(model.state_dict(), args.output / "e6.pt")

            @torch.no_grad()
            def predict(observation):
                return model(torch.from_numpy(observation)).numpy()
        else:
            if args.checkpoint:
                model = PPO.load(args.checkpoint, env=env, device="cpu")
            else:
                model = PPO("MlpPolicy", env, n_steps=128, batch_size=64, learning_rate=3e-4,
                            gamma=0.98, policy_kwargs={"net_arch": [32, 32]}, seed=args.seed, device="cpu")
                model.learn(args.steps)
                model.save(args.output / args.method)

            def predict(observation):
                return model.predict(observation, deterministic=True)[0]

        results = policy_cases(env, predict, cases, scale)

    results = [{"controller": args.method, **row} for row in results]
    report = {"seed": args.seed, "requested_steps": args.steps if args.method in METHODS and not args.checkpoint else None,
              "checkpoint": str(args.checkpoint) if args.checkpoint else None,
              "gait_report": str(args.gait_report) if args.gait_report else None,
              "suite": args.suite, "course_scale": scale, "time_limit_s": args.time_limit,
              "summary": list(summarize(results)), "trials": results}
    (args.output / f"{args.method}.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"{args.method}: {sum(row['outcome'] == 'finished' for row in results)}/{len(results)} held-out finishes")


if __name__ == "__main__":
    main()
