"""Replay the v16 tripod gait and train a steering correction in MuJoCo."""

import argparse
from contextlib import nullcontext
from dataclasses import dataclass
import json
from pathlib import Path
import time

import gymnasium as gym
import mujoco
import numpy as np


MODEL = Path(__file__).with_name("cm530_hexapod.xml")
LEG_NAMES = ("LF", "LM", "LR", "RR", "RM", "RF")
MOTOR_IDS = ((16, 6), (12, 1), (5, 9), (4, 14), (11, 10), (2, 3))
TRIPODS = np.array([0, 1, 0, 1, 0, 1])
HIP_SIGN = np.array([-1, -1, -1, 1, 1, 1])
TICK = np.deg2rad(300 / 1023)
STRIDE_TICKS = 30
LIFT_TICKS = 42
RADIANS_PER_SECOND_PER_SPEED_UNIT = 0.111 * 2 * np.pi / 60
TARGET_RATE = 420 * RADIANS_PER_SECOND_PER_SPEED_UNIT
TRACK_HALF_WIDTH = 0.0175
SENSOR_EDGE_WIDTH = 0.012
EPISODE_CYCLES = 24


@dataclass(frozen=True)
class Gait:
    stride: int = STRIDE_TICKS
    lift: int = LIFT_TICKS
    motor_speed: int = 420
    lift_wait: float = 0.070
    land_wait: float = 0.070
    sweep_settle: float = 0.025
    sweep_per_tick: float = 0.0016


class TrackEnv(gym.Env):
    """One action adds a bounded steering correction for one complete tripod cycle."""

    metadata = {"render_modes": ["human"]}

    def __init__(self, render_mode=None, *, model_path=MODEL):
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self.render_mode = render_mode
        self.viewer = None
        self.step_time = self.model.opt.timestep
        self.ground_id = self.model.geom("ground").id
        self.ir_ids = [self.model.site(name).id for name in ("ir_left_IV", "ir_right_I")]
        actuator_joints = tuple(
            self.model.joint(joint_id).name for joint_id in self.model.actuator_trnid[:, 0]
        )
        expected_joints = tuple(f"{leg}_{joint}" for leg in LEG_NAMES for joint in ("hip", "knee"))
        if actuator_joints != expected_joints:
            raise ValueError("MJCF actuator order must match the firmware leg order")
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(
            np.array([0, 0, 0, 0, -1], dtype=np.float32),
            np.ones(5, dtype=np.float32),
            dtype=np.float32,
        )

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        mujoco.mj_resetData(self.model, self.data)
        self.model.geom_friction[self.ground_id, 0] = self.np_random.uniform(0.75, 1.05)
        self.sensor_bias = self.np_random.uniform(-0.035, 0.035, size=2)
        # Approximate left/right actuator response mismatch. Fit the range to
        # measured hardware before using a policy outside this simulator.
        self.target_rate = TARGET_RATE * np.repeat(self.np_random.uniform(0.75, 1.0, size=2), 6)
        self.data.qpos[1] = self.np_random.uniform(-0.014, 0.014)
        yaw = self.np_random.uniform(-0.10, 0.10)
        self.data.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        self.hip_ticks = np.zeros(6)
        self.cycle = 0
        self.steering = 0.0
        self.action = 0.0
        self._advance(np.zeros(12), 0.25)
        self.sensors = self._read_ir()
        return self._observation(self.sensors), self._info()

    def _read_ir(self):
        lateral = np.abs(self.data.site_xpos[self.ir_ids, 1])
        # Darkness, approximated by a blurred stripe edge and fixed sensor bias.
        return np.clip(
            (TRACK_HALF_WIDTH + SENSOR_EDGE_WIDTH - lateral) / (2 * SENSOR_EDGE_WIDTH)
            + self.sensor_bias, 0, 1
        )

    def _observation(self, previous):
        return np.array([*self.sensors, *previous, self.action], dtype=np.float32)

    def _info(self):
        _, _, z, w, qx, qy, qz = self.data.qpos[:7]
        yaw = np.arctan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return {"x": float(self.data.qpos[0]), "y": float(self.data.qpos[1]),
                "height": float(z), "yaw": float(yaw), "steering_ticks": self.steering}

    def _advance(self, target, duration):
        with self.viewer.lock() if self.viewer else nullcontext():
            for _ in range(max(1, round(duration / self.step_time))):
                delta = target - self.data.ctrl
                rate_step = self.target_rate * self.step_time
                self.data.ctrl += np.clip(delta, -rate_step, rate_step)
                mujoco.mj_step(self.model, self.data)
        if self.viewer:
            self.viewer.sync()
            time.sleep(duration)

    def _half_cycle(self, tripod, stride, gait=Gait(), sweep=None, sample_wait=0.056, phase_check=None):
        targets = np.zeros(12)
        lifting = TRIPODS == tripod
        targets[::2] = HIP_SIGN * self.hip_ticks * TICK
        targets[1::2] = -lifting.astype(float) * gait.lift * TICK
        self._advance(targets, gait.lift_wait)
        if phase_check and not phase_check("lift", tripod, targets):
            targets[1::2] = 0
            self._advance(targets, gait.land_wait + sample_wait)
            return targets

        new_hip_ticks = np.where(lifting, stride, -stride)
        travel_ticks = np.max(np.abs(new_hip_ticks - self.hip_ticks))
        self.hip_ticks = new_hip_ticks
        targets[::2] = HIP_SIGN * self.hip_ticks * TICK
        sweep_wait = gait.sweep_settle + gait.sweep_per_tick * travel_ticks
        if sweep is None:
            self._advance(targets, sweep_wait)
        else:
            sweep(targets, sweep_wait)
        tracked = phase_check is None or phase_check("sweep", tripod, targets)
        targets[1::2] = 0
        self._advance(targets, gait.land_wait + sample_wait)
        if phase_check and tracked:
            phase_check("land", tripod, targets)
        return targets

    def step(self, action):
        before = self.data.qpos[0]
        previous_sensors = self.sensors
        previous_steering = self.steering
        self.action = float(np.clip(action[0], -1, 1))
        # Keep the tripod controller responsible for joint motion. The policy only
        # adds a correction to steering inferred from the simulated IR pair.
        optical_steering = 14 * (self.sensors[1] - self.sensors[0])
        self.steering = float(np.clip(optical_steering + 12 * self.action, -18, 18))
        stride = STRIDE_TICKS + np.array([1, 1, 1, -1, -1, -1]) * self.steering
        for tripod in (0, 1):
            self._half_cycle(tripod, stride)
        self.cycle += 1
        self.sensors = self._read_ir()
        pose = self._info()
        tipped = self.data.xmat[self.model.body("chassis").id, 8] < 0.65
        terminated = bool(abs(pose["y"]) > 0.14 or pose["height"] < 0.065 or tipped)
        reward = (
            16 * (pose["x"] - before) - 9 * abs(pose["y"]) - 0.35 * abs(pose["yaw"])
            - 0.012 * abs(self.steering - previous_steering)
        )
        if terminated:
            reward -= 2.0
        return self._observation(previous_sensors), float(reward), terminated, self.cycle >= EPISODE_CYCLES, pose


def evaluate(policy=None, viewer=False):
    if viewer:
        from mujoco.viewer import launch_passive

    env = TrackEnv(render_mode="human" if viewer else None)
    env.reset(seed=100)
    results = []
    with launch_passive(env.model, env.data) if viewer else nullcontext() as window:
        env.viewer = window
        for seed in range(100, 101 if viewer else 108):
            observation, start = env.reset(seed=seed)
            lateral_errors = []
            while not window or window.is_running():
                action = np.zeros(1) if policy is None else policy.predict(observation, deterministic=True)[0]
                observation, _, terminated, truncated, pose = env.step(action)
                lateral_errors.append(abs(pose["y"]))
                if terminated or truncated:
                    results.append({
                        "cycles": len(lateral_errors),
                        "completed": truncated and not terminated,
                        "forward_m": pose["x"] - start["x"],
                        "mean_lateral_error_m": float(np.mean(lateral_errors)),
                    })
                    break
    env.close()
    return results


def report(name, results):
    if not results:
        return
    distance = np.mean([result["forward_m"] for result in results])
    error = np.mean([result["mean_lateral_error_m"] for result in results])
    completed = sum(result["completed"] for result in results)
    print(f"{name}: {completed}/{len(results)} completed, mean forward {distance:.3f} m, "
          f"mean lateral error {error * 1000:.1f} mm")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=0, help="PPO training transitions; zero runs the baseline")
    parser.add_argument("--seed", type=int, default=16, help="PPO training seed")
    parser.add_argument("--checkpoint", type=Path, help="Evaluate an existing PPO checkpoint")
    parser.add_argument("--viewer", action="store_true", help="Show one evaluation in the MuJoCo viewer")
    parser.add_argument("--output", type=Path, default=Path("dist/sim"))
    args = parser.parse_args()
    if args.steps < 0 or (args.steps > 0 and args.checkpoint):
        parser.error("choose either positive --steps or --checkpoint")

    policy = None
    if args.steps or args.checkpoint:
        import torch
        from stable_baselines3 import PPO

        torch.set_num_threads(1)
        if args.steps:
            env = TrackEnv()
            policy = PPO("MlpPolicy", env, n_steps=128, batch_size=64, learning_rate=3e-4,
                         gamma=0.98, policy_kwargs={"net_arch": [32, 32]}, seed=args.seed, device="cpu")
            policy.learn(total_timesteps=args.steps)
            args.output.mkdir(parents=True, exist_ok=True)
            policy.save(args.output / "ppo_steering")
            env.close()
        else:
            policy = PPO.load(args.checkpoint, device="cpu")

    results = {"baseline": evaluate(viewer=args.viewer and policy is None)}
    if policy:
        results["ppo"] = evaluate(policy, viewer=args.viewer)
    for name, trials in results.items():
        report(name, trials)
    args.output.mkdir(parents=True, exist_ok=True)
    evaluation = {"motor_ids": dict(zip(LEG_NAMES, MOTOR_IDS)), "trials": results}
    (args.output / "evaluation.json").write_text(json.dumps(evaluation, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
