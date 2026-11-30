"""Profile MuJoCo Warp physics and a GPU-side observation pipeline for E16."""

import argparse
import json
from pathlib import Path
import time

import mujoco
import mujoco_warp as mjw
import numpy as np
import warp as wp

from track import Track, courses
from train import HIP_SIGN, LIFT_TICKS, MODEL, TARGET_RATE, TICK, TRIPODS


@wp.kernel
def apply_targets(clock: wp.array(dtype=wp.float32), targets: wp.array2d(dtype=wp.float32),
                  ctrl: wp.array2d(dtype=wp.float32), step: float, rate: float):
    world, joint = wp.tid()
    index = int(wp.round(clock[world] / step)) % targets.shape[0]
    previous = ctrl[world, joint]
    ctrl[world, joint] = previous + wp.clamp(targets[index, joint] - previous, -rate, rate)


@wp.kernel
def observe(qpos: wp.array2d(dtype=wp.float32), sites: wp.array2d(dtype=wp.vec3),
            segments: wp.array(dtype=wp.vec4), left: int, right: int, frames: wp.array2d(dtype=wp.float32),
            progress: wp.array(dtype=wp.float32), reward: wp.array(dtype=wp.float32), reset: wp.array(dtype=wp.bool),
            clock: wp.array(dtype=wp.float32), auto_reset: bool):
    world = wp.tid()
    for side in range(2):
        site = sites[world, left if side == 0 else right]
        closest = float(100.0)
        for segment in range(segments.shape[0]):
            line = segments[segment]
            from_start = wp.vec2(site[0] - line[0], site[1] - line[1])
            direction = wp.vec2(line[2] - line[0], line[3] - line[1])
            fraction = wp.clamp(wp.dot(from_start, direction) / wp.dot(direction, direction), 0.0, 1.0)
            closest = wp.min(closest, wp.length(from_start - fraction * direction))
        frames[world, side + 2] = frames[world, side]
        frames[world, side] = wp.clamp((0.0295 - closest) / 0.024, 0.0, 1.0)
    x = qpos[world, 0]
    reward[world] = 18.0 * (x - progress[world]) - 0.45 * wp.abs(qpos[world, 1])
    progress[world] = x
    reset[world] = auto_reset and (clock[world] >= 4.0 or qpos[world, 2] < 0.065)


@wp.kernel
def clear_after_reset(reset: wp.array(dtype=wp.bool), history: wp.array2d(dtype=wp.float32),
                      progress: wp.array(dtype=wp.float32)):
    world = wp.tid()
    if reset[world]:
        for i in range(4):
            history[world, i] = 0.0
        progress[world] = 0.0


def waveform(dt):
    blocks = [np.zeros((round(0.25 / dt), 12))]
    hips = np.zeros(6)
    for tripod in (0, 1):
        lift = TRIPODS == tripod
        target = np.zeros(12)
        target[::2] = HIP_SIGN * hips * TICK
        target[1::2] = -lift.astype(float) * LIFT_TICKS * TICK
        blocks.append(np.tile(target, (round(0.070 / dt), 1)))
        hips = np.where(lift, 30, -30)
        target[::2] = HIP_SIGN * hips * TICK
        blocks.append(np.tile(target, (round(0.121 / dt), 1)))
        target[1::2] = 0
        blocks.append(np.tile(target, (round(0.126 / dt), 1)))
    return np.concatenate(blocks).astype(np.float32)


def cpu_run(model, targets, steps):
    data = mujoco.MjData(model)
    dt = model.opt.timestep
    start = time.perf_counter()
    for index in range(steps):
        goal = targets[index % len(targets)]
        data.ctrl += np.clip(goal - data.ctrl, -TARGET_RATE * dt, TARGET_RATE * dt)
        mujoco.mj_step(model, data)
    return data, time.perf_counter() - start


def device_trial(model, targets, nworld, repeats, parity_steps, device):
    dt = model.opt.timestep
    cold = time.perf_counter()
    memory_before = device.free_memory
    with wp.ScopedDevice(device):
        state = mujoco.MjData(model)
        gpu_model = mjw.put_model(model)
        gpu = mjw.put_data(model, state, nworld=nworld, nconmax=20, njmax=144)
        controls = wp.array(targets, dtype=wp.float32)
        track = Track(courses()["mixed"])
        tape_ends = track.tape_starts + track.tape_directions * track.tape_lengths[:, None]
        segments = wp.array(np.column_stack((track.tape_starts, tape_ends)).astype(np.float32), dtype=wp.vec4)
        frames = wp.zeros((nworld, 4), dtype=wp.float32)
        progress, rewards = (wp.zeros(nworld, dtype=wp.float32) for _ in range(2))
        flags = wp.zeros(nworld, dtype=wp.bool)
        left, right = (model.site(name).id for name in ("ir_left_IV", "ir_right_I"))

        def update(reset):
            wp.launch(apply_targets, dim=(nworld, model.nu), inputs=[gpu.time, controls, gpu.ctrl, dt, TARGET_RATE * dt])
            mjw.step(gpu_model, gpu)
            wp.launch(observe, dim=nworld, inputs=[gpu.qpos, gpu.site_xpos, segments, left, right,
                                                   frames, progress, rewards, flags, gpu.time, reset])
            if reset:
                mjw.reset_data(gpu_model, gpu, flags)
                wp.launch(clear_after_reset, dim=nworld, inputs=[flags, frames, progress])

        wp.synchronize_device()
        allocated_ms = (time.perf_counter() - cold) * 1000
        first = time.perf_counter()
        update(False)
        wp.synchronize_device()
        first_step_ms = (time.perf_counter() - first) * 1000
        for _ in range(parity_steps - 1):
            update(False)
        wp.synchronize_device()
        measured = gpu.qpos.numpy()[0].copy()
        measured_sites = gpu.site_xpos.numpy()[0, [left, right]].copy()
        measured_ir = frames.numpy()[0, :2].copy()
        contact_count = np.count_nonzero(gpu.contact.worldid.numpy()[:int(gpu.nacon.numpy()[0])] == 0)
        cpu, cpu_time = cpu_run(model, targets, parity_steps)
        xyz_error = float(np.linalg.norm(cpu.qpos[:3] - measured[:3]))
        joint_error = float(np.max(np.abs(cpu.qpos[7:] - measured[7:])))
        ir_site_error = float(np.max(np.linalg.norm(cpu.site_xpos[[left, right]] - measured_sites, axis=1)))
        cpu_ir = np.clip((0.0295 - track.darkness_distance(cpu.site_xpos[[left, right], :2])) / 0.024, 0, 1)
        ir_value_error = float(np.max(np.abs(cpu_ir - measured_ir)))
        orientation_dot = np.clip(np.abs(np.dot(cpu.qpos[3:7], measured[3:7])), 0, 1)
        orientation_error = float(2 * np.arccos(orientation_dot))
        warm = time.perf_counter()
        preset = np.full(nworld, 0.2, dtype=np.float32)
        preset[::2] = 4.0
        wp.copy(gpu.time, wp.array(preset, dtype=wp.float32))
        update(True)
        wp.synchronize_device()
        clock_after = gpu.time.numpy()
        reset_valid = bool(np.allclose(clock_after[::2], 0) and np.allclose(frames.numpy()[::2], 0)
                           and np.allclose(clock_after[1::2], preset[1::2] + dt))
        with wp.ScopedCapture() as capture:
            for _ in range(8):
                update(True)
        wp.capture_launch(capture.graph)
        wp.synchronize_device()
        graph_ms = (time.perf_counter() - warm) * 1000
        start = time.perf_counter()
        for _ in range(repeats):
            wp.capture_launch(capture.graph)
        wp.synchronize_device()
        duration = time.perf_counter() - start
        gpu_steps = nworld * repeats * 8
        peak_memory_delta = max(0, memory_before - device.free_memory)
        return dict(worlds=nworld, physics_steps_per_s=gpu_steps / duration,
                    simulated_seconds_per_s=gpu_steps * dt / duration, timed_wall_s=duration,
                    allocation_ms=allocated_ms, first_step_ms=first_step_ms, graph_setup_ms=graph_ms,
                    device_memory_delta_mib=peak_memory_delta / 2**20,
                    masked_reset_verified=reset_valid,
                    cpu_reference_physics_steps_per_s=parity_steps / cpu_time,
                    parity=dict(steps=parity_steps, body_xyz_error_m=xyz_error, body_angle_error_rad=orientation_error,
                                max_joint_error_rad=joint_error, max_ir_site_error_m=ir_site_error,
                                max_ir_darkness_error=ir_value_error,
                                cpu_contacts=int(cpu.ncon), gpu_contacts=int(contact_count),
                                within_prototype_limits=bool(xyz_error < .02 and orientation_error < .2 and
                                                             joint_error < .15 and ir_site_error < .02 and
                                                             ir_value_error < .02 and cpu.ncon == contact_count)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worlds", nargs="+", type=int, default=[64, 128, 256, 512, 1024])
    parser.add_argument("--repeats", type=int, default=160)
    parser.add_argument("--parity-steps", type=int, default=160)
    parser.add_argument("--output", type=Path, default=Path("dist/sim/gpu-benchmark.json"))
    args = parser.parse_args()
    if min(*args.worlds, args.repeats, args.parity_steps) <= 0:
        parser.error("positive world, repeat, and parity-step counts are required")
    if not wp.is_cuda_available():
        parser.exit(2, "CUDA device unavailable; no GPU result recorded\n")
    device = wp.get_device("cuda:0")
    model = mujoco.MjModel.from_xml_path(str(MODEL))
    targets = waveform(model.opt.timestep)
    runs = []
    for worlds in args.worlds:
        metrics = device_trial(model, targets, worlds, args.repeats, args.parity_steps, device)
        runs.append(metrics)
        print(f"{worlds:4} worlds  {metrics['physics_steps_per_s']:10.0f} physics steps/s  parity={metrics['parity']}", flush=True)
    report = dict(device=device.name, mujoco=mujoco.__version__, warp=wp.__version__,
                  physics_timestep_s=model.opt.timestep, runs=runs)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
