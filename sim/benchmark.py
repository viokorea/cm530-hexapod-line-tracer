"""Compare half-step CM-530 steering on a shared set of MuJoCo courses."""

import argparse
from collections import Counter
from dataclasses import asdict, replace
import json
from pathlib import Path
from statistics import median

import mujoco
import numpy as np

from controller import DARK, SAMPLE_COUNT, SAMPLE_GAP, WHITE, LineController, SweepHint, filtered_darkness
from track import Track, courses
from train import Gait, HIP_SIGN, LEG_NAMES, MODEL, SENSOR_EDGE_WIDTH, TICK, TRACK_HALF_WIDTH, TRIPODS, TrackEnv


FINISH_HALF_WIDTH = 0.08


class Trial:
    tape_half_width = TRACK_HALF_WIDTH
    sensor_edge_width = SENSOR_EDGE_WIDTH
    follow_gait = None

    def __init__(self, track, gait, seed, derivative_gain=0, *, cpg=False, contact_metrics=False,
                 model_path=MODEL, white=WHITE, dark=DARK, env_factory=TrackEnv,
                 preserve_recovery_travel=False):
        self.preserve_recovery_travel = preserve_recovery_travel
        self.track = track
        self.gait = gait
        self.env = env_factory(model_path=model_path)
        self.white = white
        self.dark = dark
        self.env.reset(seed=seed)
        self.env.target_rate *= gait.motor_speed / Gait().motor_speed
        self.start_time = self.env.data.time
        self.controller = LineController(gait.stride, derivative_gain)
        self.landed_target = np.zeros_like(self.env.data.ctrl)
        self.sweep_hint = 0
        self.chassis_id = self.env.model.body("chassis").id
        self.cpg = cpg
        self.position = self.env.data.qpos[:2].copy()
        self.segment, self.progress, self.lateral = track.progress(self.position, 0)
        self.initial_progress = self.max_progress = self.progress
        self.events = Counter()
        self.phase_seconds = Counter()
        self.lateral_errors = []
        self.hip_errors = []
        self.min_upright = 1.0
        self.half_steps = 0
        self.outcome = None
        self.readings = None
        self.feet = np.array([self.env.model.geom(f"{leg}_foot").id for leg in LEG_NAMES])
        self.contact_metrics = contact_metrics
        self.sweep_slip = 0.0
        self.contact_pairs = 0

    @property
    def elapsed(self):
        return float(self.env.data.time - self.start_time)

    def adc(self):
        distance = self.track.darkness_distance(self.env.data.site_xpos[self.env.ir_ids, :2])
        darkness = np.clip((self.tape_half_width + self.sensor_edge_width - distance) / (2 * self.sensor_edge_width)
                           + self.env.sensor_bias, 0, 1)
        return np.rint(self.white - darkness * (self.white - self.dark)).astype(int)

    def sample_landed(self):
        start = self.elapsed
        for _ in range(2):
            samples = []
            for _ in range(SAMPLE_COUNT):
                self.env._advance(self.landed_target, SAMPLE_GAP)
                samples.append(self.adc())
            readings = filtered_darkness(samples, self.white, self.dark)
            if max(readings) >= self.controller.line_minimum:
                break
        self.phase_seconds["ir"] += self.elapsed - start
        return readings

    def move(self, tripod, travel, gait=None, *, cpg=False):
        gait = gait or self.gait
        self.sweep_hint = 0
        start = self.elapsed
        sweep_end = start

        def sweep(target, duration):
            nonlocal sweep_end
            sweep_start = self.elapsed
            self.phase_seconds["lift"] += sweep_start - start
            watch = SweepHint(self.white, self.dark) if min(travel) > 0 else None
            # Follow the firmware's 8 ms polling slices, quantized to MuJoCo ticks.
            steps = max(1, round(duration / self.env.step_time))
            chunk = round(SAMPLE_GAP / self.env.step_time)
            previous = self.support() if self.contact_metrics else None
            for tick in range(0, steps, chunk):
                self.env._advance(target, min(chunk, steps - tick) * self.env.step_time)
                if watch:
                    watch.observe(self.adc())
                if self.contact_metrics:
                    current = self.support()
                    in_contact = previous[0] & current[0]
                    self.sweep_slip += float(np.linalg.norm(current[1] - previous[1], axis=1)[in_contact].sum())
                    self.contact_pairs += int(in_contact.sum())
                    previous = current
            if watch:
                self.sweep_hint = watch.direction
            sweep_end = self.elapsed
            self.phase_seconds["sweep"] += sweep_end - sweep_start

        stride = np.repeat(travel, 3)
        if cpg:
            self.landed_target = self.move_oscillator(tripod, stride, gait)
            self.phase_seconds["cpg"] += self.elapsed - start
        else:
            self.landed_target = self.env._half_cycle(tripod, stride, gait, sweep, sample_wait=0)
            self.phase_seconds["land"] += self.elapsed - sweep_end

    def support(self):
        data = self.env.data
        contacts = data.contact.geom
        ground_contacts = contacts[np.any(contacts == self.env.ground_id, axis=1)]
        return np.isin(self.feet, ground_contacts), data.geom_xpos[self.feet, :2]

    def move_oscillator(self, tripod, stride, gait):
        initial = self.env.hip_ticks
        lifting = TRIPODS == tripod
        final = np.where(lifting, stride, -stride)
        duration = gait.lift_wait + gait.land_wait + gait.sweep_settle + gait.sweep_per_tick * max(abs(final - initial))
        samples = max(1, round(duration / SAMPLE_GAP))
        target = np.zeros(12)
        watch = SweepHint(self.white, self.dark)
        for phase in np.linspace(0, np.pi, samples + 1)[1:]:
            fraction = 0.5 * (1 - np.cos(phase))
            target[::2] = HIP_SIGN * TICK * (initial + fraction * (final - initial))
            target[1::2] = -lifting.astype(float) * gait.lift * TICK * np.sin(phase)
            self.env._advance(target, SAMPLE_GAP)
            watch.observe(self.adc())
        target[1::2] = 0
        self.env.hip_ticks = final
        self.sweep_hint = watch.direction
        return target

    def observe(self):
        if self.readings is None:
            self.readings = self.sample_landed()
        return self.readings

    def step(self, time_limit, adjustment=(0, 0, 1)):
        readings = self.observe()
        if self.elapsed >= time_limit:
            self.outcome = "timeout"
            return
        self.readings = None
        was_searching = bool(self.controller.search_steps)
        state, travel = self.controller.decide(*readings, self.sweep_hint)
        if not was_searching and (self.controller.search_steps or state == "no_direction"):
            self.events["line_losses"] += 1
        if was_searching and not self.controller.search_steps:
            self.events["reacquisitions"] += 1
        if travel is None:
            self.outcome = state
            return
        self.events[state] += 1
        gait = self.gait
        if state == "follow":
            gait = self.follow_gait or gait
            residual, stride_delta, time_scale = adjustment
            base = (travel[0] + travel[1]) // 2 + stride_delta
            limit = self.controller.correction_limit
            correction = np.clip((travel[0] - travel[1]) // 2 + residual, -limit, limit)
            travel = tuple(int(np.clip(value, 4, 56)) for value in (base + correction, base - correction))
            if not self.preserve_recovery_travel:
                self.controller.last_travel = travel
            if time_scale != 1:
                gait = replace(gait, lift_wait=gait.lift_wait * time_scale, land_wait=gait.land_wait * time_scale,
                               sweep_settle=gait.sweep_settle * time_scale, sweep_per_tick=gait.sweep_per_tick * time_scale)
        self.move(self.half_steps % 2, travel, gait, cpg=self.cpg and state == "follow")
        self.record_motion(time_limit)

    def record_motion(self, time_limit):
        self.half_steps += 1
        previous, self.position = self.position, self.env.data.qpos[:2].copy()
        self.segment, self.progress, self.lateral = self.track.progress(self.position, self.segment)
        self.max_progress = max(self.max_progress, self.progress)
        self.lateral_errors.append(self.lateral)
        actual_hips = self.env.data.qpos[7::2]
        self.hip_errors.append(float(np.max(np.abs(actual_hips - self.landed_target[::2])) / TICK))
        upright = self.env.data.xmat[self.chassis_id, 8]
        self.min_upright = min(self.min_upright, upright)
        if self.env.data.qpos[2] < 0.065 or upright < 0.65:
            self.outcome = "fallen"
        elif self.elapsed <= time_limit and self.track.crossed_finish(previous, self.position, self.segment, FINISH_HALF_WIDTH):
            self.outcome = "finished"
        elif self.elapsed >= time_limit:
            self.outcome = "timeout"

    def run(self, time_limit):
        while self.outcome is None:
            self.step(time_limit)
        return self.result()

    def result(self):
        elapsed = self.elapsed
        advanced = max(0.0, self.progress - self.initial_progress)
        return {
            "outcome": self.outcome,
            "sim_seconds": elapsed,
            "finish_seconds": elapsed if self.outcome == "finished" else None,
            "half_steps": self.half_steps,
            "track_length_m": self.track.length,
            "progress_m": self.progress,
            "max_progress_m": self.max_progress,
            "progress_m_per_s": advanced / elapsed,
            "mean_lateral_error_m": float(np.mean(self.lateral_errors)) if self.lateral_errors else None,
            "mean_max_hip_error_ticks": float(np.mean(self.hip_errors)) if self.hip_errors else None,
            "min_upright_cosine": self.min_upright,
            "phase_seconds": dict(self.phase_seconds),
            "sweep_slip_per_contact_sample_m": self.sweep_slip / self.contact_pairs if self.contact_pairs else None,
            "line_losses": self.events["line_losses"],
            "reacquisitions": self.events["reacquisitions"],
            "corner_half_steps": self.events["corner"],
            "recovery_half_steps": sum(self.events[key] for key in ("backtrack", "search_pivot", "search_arc")),
        }


def evaluate(track_names, controllers, seeds, time_limit, mirror=False, gait=Gait(), contact_metrics=False):
    suite = courses()
    trials = []
    for name in track_names:
        points = np.asarray(suite[name]) * [1, -1 if mirror else 1]
        track = Track(points)
        for controller in controllers:
            for seed in seeds:
                trial = Trial(track, gait, seed, derivative_gain=0.25 if controller == "pd" else 0.0,
                              contact_metrics=contact_metrics)
                trials.append({"track": name, "controller": controller, "seed": seed, **trial.run(time_limit)})
    return trials


def summarize(trials):
    groups = {}
    for trial in trials:
        groups.setdefault((trial["track"], trial["controller"]), []).append(trial)
    for (track, controller), group in groups.items():
        finishes = [trial["finish_seconds"] for trial in group if trial["finish_seconds"] is not None]
        yield {
            "track": track,
            "controller": controller,
            "finished": len(finishes),
            "trials": len(group),
            "median_finish_seconds": median(finishes) if finishes else None,
            "median_progress_m_per_s": median(trial["progress_m_per_s"] for trial in group),
            "outcomes": dict(Counter(trial["outcome"] for trial in group)),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    available = list(courses())
    parser.add_argument("--tracks", nargs="+", choices=available, default=available)
    parser.add_argument("--controllers", nargs="+", choices=("v16", "pd"), default=["v16", "pd"])
    parser.add_argument("--seeds", nargs="+", type=int, default=list(range(100, 108)))
    parser.add_argument("--time-limit", type=float, default=90)
    parser.add_argument("--mirror", action="store_true", help="Reflect the courses left-to-right")
    parser.add_argument("--contacts", action="store_true", help="Measure foot movement while in contact during sweep")
    parser.add_argument("--output", type=Path, default=Path("dist/sim/benchmark.json"))
    args = parser.parse_args()
    if not np.isfinite(args.time_limit) or args.time_limit <= 0 or min(args.seeds) < 0:
        parser.error("--time-limit must be finite and positive and seeds must be nonnegative")

    gait = Gait()
    trials = evaluate(args.tracks, args.controllers, args.seeds, args.time_limit, args.mirror, gait, args.contacts)
    summary = list(summarize(trials))
    for row in summary:
        seconds = row["median_finish_seconds"]
        finish_time = f"{seconds:.2f} s" if seconds is not None else "--"
        print(f"{row['track']:8} {row['controller']:3} {row['finished']:2}/{row['trials']} finished, "
              f"median finish {finish_time}, progress {row['median_progress_m_per_s']:.3f} m/s, {row['outcomes']}")
    output = {"mujoco_version": mujoco.__version__, "gait": asdict(gait),
              "mirrored": args.mirror, "time_limit_s": args.time_limit,
              "finish_gate_half_width_m": FINISH_HALF_WIDTH, "summary": summary, "trials": trials}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
