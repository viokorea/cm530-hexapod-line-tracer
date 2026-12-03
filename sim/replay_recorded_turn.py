"""Replay a recorded B spin and a separate line-follow run on the ROBOTIS Twin."""

from argparse import ArgumentParser
from functools import partial
from hashlib import sha256
from itertools import product
from pathlib import Path
import re

import numpy as np

from analyze_ir_diagnostic import analyze
from benchmark import Trial
from field_replay import logged_commands
from frozen_ppo import TrainingFieldEnv
from physics_study import Physics, candidate, dump
from screen_home_lap import models_for
from track import Track, courses
from train import Gait


def spin_samples(text):
    burst = next(row for row in analyze(text)["bursts"] if "turn_cw" in row["motions"])
    rows = [row for row in burst["rows"] if row["motion"] == "turn_cw"]
    groups = []
    previous = ""
    for row in rows:
        phase = row["phase"]
        if phase.startswith("lift_") and phase != previous:
            groups.append([])
        if groups:
            groups[-1].append(row)
        previous = phase
    if not groups or burst["calibration"] is None:
        raise ValueError("need labeled spin samples with active calibration")
    white_i, white_iv, black_i, black_iv = burst["calibration"]
    white, black = np.array([white_iv, white_i]), np.array([black_iv, black_i])
    ordered = [row for group in groups for row in group]
    darkness = np.clip((white - np.array([[row["iv"], row["i"]] for row in ordered])) / (white-black), 0, 1)
    evaluation_points = np.concatenate([index + (np.arange(len(group))+.5)/len(group)
                                        for index, group in enumerate(groups)])
    return evaluation_points, darkness, len(groups)


def replay(model, commands, *, land=.07, rate=1, seed=1211, sample_wait=0):
    environment = partial(TrainingFieldEnv, profile="v16-land-retry", rf_rate=rate, drop_landing=False)
    trial = Trial(Track(courses()["straight"]), Gait(stride=32, land_wait=land), seed,
                  model_path=model, env_factory=environment)
    env = trial.env
    pose, ir = [], []

    def record():
        info = env._info()
        pose.append([trial.elapsed, info["x"], info["y"], info["yaw"]])
        ir.append(env.data.site_xpos[env.ir_ids, :2].copy())

    record()
    for n, travel in enumerate(commands):
        if sample_wait:
            env._advance(trial.landed_target, sample_wait)
        trial.move(n % 2, travel)
        record()
        if env.failed_phase:
            break
    env.close()
    outcome = env.failed_phase
    pose = np.asarray(pose)
    yaw = np.unwrap(pose[:, 3])
    return pose, np.asarray(ir), np.rad2deg(yaw-yaw[0]), outcome


def fit_early_optics(positions, samples, measured):
    step = np.arange(len(positions))
    rays = np.array([np.interp(samples, step, values) for values in positions.reshape(len(step), -1).T]).T
    rays = rays.reshape(-1, 2, 2)
    centers = rays.mean(axis=1, keepdims=True)
    relative = rays-centers
    early = samples < 8
    best = None
    for direction, offset, halfwidth, edge, spacing in product(
            range(-12,13,4), range(-20,21,4), (8,9.5,11,14,17.5), (8,12,16), (22,26,29)):
        radians = np.deg2rad(direction)
        normal = np.array([-np.sin(radians), np.cos(radians)])
        adjusted = centers + relative * spacing/29
        distance = np.abs((adjusted-centers[0]) @ normal - offset/1000)
        prediction = np.clip((halfwidth/1000 + edge/1000 - distance) / (2*edge/1000),0,1)
        error = float(np.sqrt(np.mean((prediction[early]-measured[early])**2)))
        if best is None or error < best["early_rmse"]:
            best = {"early_rmse": error,
                    "late_rmse": float(np.sqrt(np.mean((prediction[~early]-measured[~early])**2))),
                    "line_yaw_deg": direction, "line_offset_mm": offset, "tape_width_mm": 2*halfwidth,
                    "sensor_edge_mm": edge, "sensor_spacing_mm": spacing, "predicted_iv_i": prediction.tolist()}
    return best


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--spin", required=True, type=Path)
    parser.add_argument("--lap", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--observed-degrees", default=328, type=float)
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True)
    points, measured, steps = spin_samples(args.spin.read_text(errors="replace"))
    models_b = models_for(args.source / "models", out/"home-b", -12, 29)
    models_lap = models_for(args.source / "models", out/"home-reference", 0, 29)
    lap_text = args.lap.read_text(errors="replace")
    calibrated = lap_text.rsplit("IR calibration applied",1)[-1]
    body = calibrated.split("Line demo started.",1)[1].split("Line demo stopped.",1)[0]
    lap = logged_commands("Line demo started." + body + "qLine demo stopped.")

    spin_runs = []
    for shape, friction in product(("edge","pad"),(.06,.10,.12,.18,.30,.48,.9)):
        model = out/f"b-{shape}-{friction}.xml"
        model.write_text(candidate(models_b/"nominal.xml", Physics(sliding=friction, shape=shape,
                                                                   dim=6 if shape=="pad" else 3)),encoding="utf-8")
        for speed in (1,.70):
            pose, ir, yaw, stop = replay(model, [(56,-56)]*steps, rate=speed)
            row = {"shape":shape, "sliding":friction, "rf_rate":speed, "turn_deg":abs(float(yaw[-1])),
                   "fault":stop, "pose":pose.tolist(), "yaw_deg":yaw.tolist()}
            if stop is None:
                row.update(fit_early_optics(ir, points, measured))
            spin_runs.append(row)

    reference = []
    for name, model, speed in (("nominal","nominal",1),("pad","pad",1),("rf-lag","mid",.64),("low-grip","edge",1)):
        pose, ir, yaw, stop = replay(models_lap/(model+".xml"),lap,rate=speed,sample_wait=.056)
        reference.append({"case":name, "fault":stop, "executed":len(pose)-1, "pose":pose.tolist(),
                          "distance_m":float(np.linalg.norm(np.diff(pose[:,:3][:,1:],axis=0),axis=1).sum()),
                          "end_pose":pose[-1].tolist()})
    dump(out/"replay.json", {"spin_hash":sha256(args.spin.read_bytes()).hexdigest(),
         "lap_hash":sha256(args.lap.read_bytes()).hexdigest(), "spin_half_steps":steps,
         "lapped_commands":lap, "spin_sample_half_step":points.tolist(), "measured_iv_i":measured.tolist(),
         "observed_spin_degrees_estimate":args.observed_degrees, "spin_runs":spin_runs,"track_replay":reference})


if __name__=="__main__":
    main()
