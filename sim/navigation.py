"""E9 and E15: FSM-free signed locomotion with matched symmetric/privileged critics."""

import argparse
import json
from pathlib import Path

import gymnasium as gym
import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.policies import ActorCriticPolicy
from torch import nn

from benchmark import Trial, summarize
from learning import AUDIT_CASES, AUDIT_SCALE, PolicyEnv, policy_cases
from optimize import HOLDOUT_CASES, HOLDOUT_SCALE


FRAMES = 8
VISIBLE = 5 * FRAMES
PRIVILEGED = 10


class NavigationEnv(PolicyEnv):
    def __init__(self, privileged=False, phase_profile=None, *, trial_factory=Trial):
        if phase_profile is None:
            super().__init__(FRAMES, False, trial_factory=trial_factory)
        else:
            from asymmetric_gait import PhaseTrial

            def trial_factory(track, gait, seed, **_):
                return PhaseTrial(track, gait, seed, phase_profile)

            super().__init__(FRAMES, True, trial_factory=trial_factory)
        self.privileged = privileged
        self.action_space = gym.spaces.Box(-1, 1, (2,), np.float32)
        self.observation_space = gym.spaces.Box(-1, 1, (VISIBLE + (PRIVILEGED if privileged else 0),), np.float32)

    def observe(self):
        trial = self.trial
        readings = trial.observe() / 100
        frame = np.array([*readings, *self.previous_action[:2], trial.half_steps % 2], dtype=np.float32)
        if not self.history:
            self.history.extend([frame] * self.frames)
        else:
            self.history.append(frame)
        visible = np.concatenate(self.history)
        if not self.privileged:
            return visible
        direction = trial.track.directions[trial.segment]
        basis = trial.env.data.xmat[trial.chassis_id]
        forward = basis[[0, 3]]
        pose = trial.env.data.qpos
        velocity = trial.env.data.qvel
        following = min(trial.segment + 1, len(trial.track.directions) - 1)
        curve = np.cross(np.r_[direction, 0], np.r_[trial.track.directions[following], 0])[2]
        state = [trial.lateral * 5, trial.progress / trial.track.length, forward @ direction,
                 forward[0] * direction[1] - forward[1] * direction[0], *velocity[:2], velocity[5],
                 basis[8], pose[2] * 4, curve]
        return np.r_[visible, np.clip(state, -1, 1)].astype(np.float32)

    def step(self, action):
        trial = self.trial
        elapsed, before, prior = trial.elapsed, trial.progress, self.previous_action[:2]
        readings = trial.observe()
        action = np.clip(np.asarray(action, np.float32), -1, 1)
        tracking = bool(getattr(trial, "observed_loss", False))
        if not tracking and max(readings) < 13:
            trial.observed_loss = True
            trial.events["line_losses"] += 1
        elif tracking and max(readings) >= 23:
            trial.observed_loss = False
            trial.events["reacquisitions"] += 1
        trial.readings = None
        self.previous_action = action
        if trial.elapsed >= self.time_limit:
            trial.outcome = "timeout"
        else:
            forward, turn = action
            travel = tuple(int(np.clip(round(v), -42, 42)) for v in (38 * forward + 28 * turn, 38 * forward - 28 * turn))
            trial.move(trial.half_steps % 2, travel, cpg=self.cpg)
            trial.record_motion(self.time_limit)
        done = trial.outcome is not None
        obs = np.zeros(self.observation_space.shape, dtype=np.float32) if done else self.observe()
        reward = (30 * (trial.progress - before) - 0.29 * (trial.elapsed - elapsed)
                  - 0.40 * trial.lateral - 0.04 * float(np.abs(action - prior).sum()))
        if max(readings) < 13:
            reward -= 0.025
        if trial.outcome == "finished":
            reward += 8
        elif done:
            reward -= 4 if trial.outcome == "timeout" else 7
        return obs, float(reward), bool(done and trial.outcome != "timeout"), trial.outcome == "timeout", {}


class SplitCritic(nn.Module):
    latent_dim_pi = latent_dim_vf = 32

    def __init__(self, count):
        super().__init__()
        self.actor = nn.Sequential(nn.Linear(VISIBLE, 32), nn.Tanh(), nn.Linear(32, 32), nn.Tanh())
        self.critic = nn.Sequential(nn.Linear(count, 32), nn.Tanh(), nn.Linear(32, 32), nn.Tanh())

    def forward_actor(self, features):
        return self.actor(features[..., :VISIBLE])

    def forward_critic(self, features):
        return self.critic(features)

    def forward(self, features):
        return self.forward_actor(features), self.forward_critic(features)


class NavigationPolicy(ActorCriticPolicy):
    def _build_mlp_extractor(self):
        self.mlp_extractor = SplitCritic(self.features_dim)


def export_c(weights, sample, expected, path):
    def values(array):
        return ",\n    ".join(", ".join(f"{value:.9e}f" for value in row)
                               for row in np.array_split(array.ravel(), max(1, (array.size + 7) // 8)))

    lines = ["/* Research actor generated from PPO. Input normalization is described in the actor JSON. */",
             "#include <math.h>", f"#define ACTOR_INPUTS {VISIBLE}", "#define ACTOR_WIDTH 32"]
    for index, (matrix, bias) in enumerate(weights):
        lines.append(f"static const float w{index}[] = {{\n    {values(matrix)}\n}};")
        lines.append(f"static const float b{index}[] = {{\n    {values(bias)}\n}};")
    lines.append("""
static void layer(const float *input, int n, const float *w, const float *bias, float *output, int m)
{
    int i, j;
    for (i = 0; i < m; ++i) {
        float value = bias[i];
        for (j = 0; j < n; ++j) value += w[i*n+j] * input[j];
        output[i] = value;
    }
}

void cm530_navigation_actor(const float input[ACTOR_INPUTS], float output[2])
{
    float first[ACTOR_WIDTH], second[ACTOR_WIDTH];
    int i;
    layer(input, ACTOR_INPUTS, w0, b0, first, ACTOR_WIDTH);
    for (i = 0; i < ACTOR_WIDTH; ++i) first[i] = tanhf(first[i]);
    layer(first, ACTOR_WIDTH, w1, b1, second, ACTOR_WIDTH);
    for (i = 0; i < ACTOR_WIDTH; ++i) second[i] = tanhf(second[i]);
    layer(second, ACTOR_WIDTH, w2, b2, output, 2);
    for (i = 0; i < 2; ++i) output[i] = fmaxf(-1.0f, fminf(1.0f, output[i]));
}

#ifdef NAVIGATION_ACTOR_SELF_TEST
#include <stdio.h>
""")
    lines.append(f"static const float fixture[] = {{\n    {values(sample)}\n}};")
    lines.append(f"static const float expected[] = {{\n    {values(expected)}\n}};")
    lines.append("""
int main(void)
{
    unsigned i;
    float error = 0.0f;
    for (i = 0; i < sizeof(expected) / (2 * sizeof(float)); ++i) {
        float output[2];
        cm530_navigation_actor(fixture + i * ACTOR_INPUTS, output);
        error = fmaxf(error, fabsf(output[0] - expected[2*i]));
        error = fmaxf(error, fabsf(output[1] - expected[2*i+1]));
    }
    printf("maximum actor error %.9g\\n", (double)error);
    return error > 1e-5f;
}
#endif
""")
    path.write_text("\n".join(lines), encoding="ascii")


def export_actor(policy, destination):
    layers = [policy.mlp_extractor.actor[0], policy.mlp_extractor.actor[2], policy.action_net]
    weights = [(layer.weight.detach().cpu().numpy(), layer.bias.detach().cpu().numpy()) for layer in layers]
    rng = np.random.default_rng(981)
    visible = rng.uniform(-1, 1, size=(128, VISIBLE)).astype(np.float32)
    observation = np.zeros((128, policy.observation_space.shape[0]), dtype=np.float32)
    observation[:, :VISIBLE] = visible
    reported = policy.predict(observation, deterministic=True)[0]
    if observation.shape[1] > VISIBLE:
        observation[:, VISIBLE:] = rng.uniform(-1, 1, size=observation[:, VISIBLE:].shape)
        np.testing.assert_array_equal(reported, policy.predict(observation, deterministic=True)[0])
    result = visible
    for index, (matrix, shift) in enumerate(weights):
        result = result @ matrix.T + shift
        result = np.tanh(result) if index < 2 else np.clip(result, -1, 1)
    error = float(np.max(np.abs(reported - result)))
    if error > 1e-5:
        raise ValueError(f"exported actor output differs from SB3 ({error})")
    export = {"observation": {"frames_oldest_first": FRAMES, "fields": ["left_darkness_div_100", "right_darkness_div_100",
                "previous_forward", "previous_turn", "tripod_phase_0_or_1"]}, "actions": ["forward", "turn_right"],
              "forward_ticks": 38, "turn_ticks": 28, "command_limit_ticks": 42,
              "layers": [{"weight": matrix.tolist(), "bias": shift.tolist()} for matrix, shift in weights],
              "checked_max_actor_error": error}
    destination.write_text(json.dumps(export, allow_nan=False) + "\n", encoding="utf-8")
    export_c(weights, visible[:8], reported[:8], destination.with_suffix(".c"))
    return error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("method", choices=("e9", "e11", "e15"))
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--steps", type=int, default=16384)
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--phase-report", type=Path, help="Selected continuous gait from E10 or E13, required for E11")
    parser.add_argument("--suite", choices=("holdout", "audit"), default="holdout")
    parser.add_argument("--output", type=Path, default=Path("dist/sim/navigation"))
    args = parser.parse_args()
    if args.seed < 0 or args.steps < 128:
        parser.error("seed must be nonnegative and steps must be at least 128")
    if bool(args.phase_report) != (args.method == "e11"):
        parser.error("e11 requires --phase-report; use e9/e15 for the original tripod")
    args.output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    phases = json.loads(args.phase_report.read_text(encoding="utf-8"))["profiles"]["selected"] if args.phase_report else None
    env = NavigationEnv(args.method == "e15", phases)
    if args.checkpoint:
        model = PPO.load(args.checkpoint, env=env, device="cpu")
    else:
        model = PPO(NavigationPolicy, env, n_steps=128, batch_size=64, learning_rate=3e-4,
                    gamma=0.985, seed=args.seed, device="cpu")
        with torch.no_grad():
            model.policy.action_net.bias[0] = 0.55
            model.policy.log_std.fill_(-0.7)
        model.learn(args.steps)
        model.save(args.output / args.method)
    parity = export_actor(model.policy, args.output / f"{args.method}-actor.json")
    cases, scale = (AUDIT_CASES, AUDIT_SCALE) if args.suite == "audit" else (HOLDOUT_CASES, HOLDOUT_SCALE)
    results = policy_cases(env, lambda observation: model.predict(observation, deterministic=True)[0], cases, scale)
    trials = [{"controller": args.method, **row} for row in results]
    report = {"method": args.method, "seed": args.seed, "steps": args.steps if not args.checkpoint else None,
              "suite": args.suite, "phase_report": str(args.phase_report) if args.phase_report else None,
              "actor_export_max_error": parity, "summary": list(summarize(trials)), "trials": trials}
    (args.output / f"{args.method}.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"{args.method}: {sum(row['outcome'] == 'finished' for row in trials)}/{len(trials)} finished, actor parity {parity:.2g}")


if __name__ == "__main__":
    main()
