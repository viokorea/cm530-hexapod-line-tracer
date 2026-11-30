"""Compare half-step CM-530 steering on a shared set of MuJoCo courses."""

import argparse
from collections import Counter
from dataclasses import asdict
import json
from pathlib import Path
from statistics import median

import mujoco
import numpy as np

from controller import DARK, SAMPLE_COUNT, SAMPLE_GAP, WHITE, LineController, SweepHint, filtered_darkness
from track import Track, courses
from train import Gait, SENSOR_EDGE_WIDTH, TRACK_HALF_WIDTH, TrackEnv


FINISH_HALF_WIDTH = 0.08


class Trial:
    def __init__(self, track, gait, seed, derivative_gain):
        self.track = track
        self.gait = gait
        self.env = TrackEnv()
        self.env.reset(seed=seed)
        self.env.target_rate *= gait.motor_speed / Gait().motor_speed
        self.start_time = self.env.data.time
        self.controller = LineController(gait.stride, derivative_gain)
        self.landed_target = np.zeros_like(self.env.data.ctrl)
        self.sweep_hint = 0
        self.chassis_id = self.env.model.body("chassis").id

    @property
    def elapsed(self):
        return float(self.env.data.time - self.start_time)

    def adc(self):
        distance = self.track.darkness_distance(self.env.data.site_xpos[self.env.ir_ids, :2])
        darkness = np.clip((TRACK_HALF_WIDTH + SENSOR_EDGE_WIDTH - distance) / (2 * SENSOR_EDGE_WIDTH)
                           + self.env.sensor_bias, 0, 1)
        return np.rint(WHITE - darkness * (WHITE - DARK)).astype(int)

    def sample_landed(self):
        for _ in range(2):
            samples = []
            for _ in range(SAMPLE_COUNT):
                self.env._advance(self.landed_target, SAMPLE_GAP)
                samples.append(self.adc())
            readings = filtered_darkness(samples)
            if max(readings) >= self.controller.line_minimum:
                break
        return readings

    def move(self, tripod, travel):
        self.sweep_hint = 0

        def sweep(target, duration):
            watch = SweepHint() if min(travel) > 0 else None
            # Follow the firmware's 8 ms polling slices, quantized to MuJoCo ticks.
            steps = max(1, round(duration / self.env.step_time))
            chunk = round(SAMPLE_GAP / self.env.step_time)
            for start in range(0, steps, chunk):
                self.env._advance(target, min(chunk, steps - start) * self.env.step_time)
                if watch:
                    watch.observe(self.adc())
            if watch:
                self.sweep_hint = watch.direction

        self.landed_target = self.env._half_cycle(
            tripod, np.repeat(travel, 3), self.gait, sweep, sample_wait=0
        )

    def run(self, time_limit):
        position = self.env.data.qpos[:2].copy()
        segment, progress, _ = self.track.progress(position, 0)
        initial_progress = progress
        max_progress = progress
        events = Counter()
        lateral_errors = []
        half_steps = 0
        outcome = "timeout"
        while self.elapsed < time_limit:
            readings = self.sample_landed()
            if self.elapsed >= time_limit:
                break
            was_searching = bool(self.controller.search_steps)
            state, travel = self.controller.decide(*readings, self.sweep_hint)
            if not was_searching and (self.controller.search_steps or state == "no_direction"):
                events["line_losses"] += 1
            if was_searching and not self.controller.search_steps:
                events["reacquisitions"] += 1
            if travel is None:
                outcome = state
                break
            events[state] += 1
            self.move(half_steps % 2, travel)
            half_steps += 1
            previous, position = position, self.env.data.qpos[:2].copy()
            segment, progress, lateral = self.track.progress(position, segment)
            max_progress = max(max_progress, progress)
            lateral_errors.append(lateral)
            if self.env.data.qpos[2] < 0.065 or self.env.data.xmat[self.chassis_id, 8] < 0.65:
                outcome = "fallen"
                break
            if self.elapsed <= time_limit and self.track.crossed_finish(previous, position, segment, FINISH_HALF_WIDTH):
                outcome = "finished"
                break

        elapsed = self.elapsed
        advanced = max(0.0, progress - initial_progress)
        return {
            "outcome": outcome,
            "sim_seconds": elapsed,
            "finish_seconds": elapsed if outcome == "finished" else None,
            "half_steps": half_steps,
            "track_length_m": self.track.length,
            "progress_m": progress,
            "max_progress_m": max_progress,
            "progress_m_per_s": advanced / elapsed,
            "mean_lateral_error_m": float(np.mean(lateral_errors)) if lateral_errors else None,
            "line_losses": events["line_losses"],
            "reacquisitions": events["reacquisitions"],
            "corner_half_steps": events["corner"],
            "recovery_half_steps": sum(events[key] for key in ("backtrack", "search_pivot", "search_arc")),
        }


def evaluate(track_names, controllers, seeds, time_limit, mirror=False, gait=Gait()):
    suite = courses()
    trials = []
    for name in track_names:
        points = np.asarray(suite[name]) * [1, -1 if mirror else 1]
        track = Track(points)
        for controller in controllers:
            for seed in seeds:
                trial = Trial(track, gait, seed, derivative_gain=0.25 if controller == "pd" else 0.0)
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
    parser.add_argument("--output", type=Path, default=Path("dist/sim/benchmark.json"))
    args = parser.parse_args()
    if not np.isfinite(args.time_limit) or args.time_limit <= 0 or min(args.seeds) < 0:
        parser.error("--time-limit must be finite and positive and seeds must be nonnegative")

    gait = Gait()
    trials = evaluate(args.tracks, args.controllers, args.seeds, args.time_limit, args.mirror, gait)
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
