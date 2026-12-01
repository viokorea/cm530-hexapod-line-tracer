"""Build the lab-01 geometry candidate and run a paired E17 simulation pilot."""

import argparse
from functools import partial
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import torch
from stable_baselines3 import PPO

from benchmark import Trial, summarize
from lab_cad_physics import build_cad_model, check_cad_home, motion_probe
from learning import METHODS, PolicyEnv, policy_cases
from optimize import HOLDOUT_CASES, HOLDOUT_SCALE
from track import Track, courses
from train import Gait, LEG_NAMES, MODEL, TrackEnv


def build_model(output, ir_spacing_mm):
    tree = ET.parse(MODEL)
    root = tree.getroot()
    root.set("model", "CM-530 lab-01 geometry candidate")
    chassis = root.find("./worldbody/body[@name='chassis']")
    chassis_z = 0.110 + 0.025  # frame clearance + inherited box half-height
    chassis.set("pos", f"0 0 {chassis_z:.6f}")
    foot_x = 0.030  # approximate HOME horizontal offset from side photos
    foot_drop = np.sqrt(0.120**2 - foot_x**2)
    knee_z = foot_drop - chassis_z  # put the HOME contact point on the ground
    for leg in LEG_NAMES:
        hip = chassis.find(f"./body[@name='{leg}_hip_link']")
        hip.find("geom").set("fromto", f"0 0 0 0.060 0 {knee_z:.6f}")
        knee = hip.find("body")
        knee.set("pos", f"0.060 0 {knee_z:.6f}")
        foot = knee.find(f"./geom[@name='{leg}_foot']")
        radius = float(foot.get("size"))
        center = f"{foot_x:.6f} 0 {radius - foot_drop:.6f}"
        foot.set("pos", center)
        knee.find("geom").set("fromto", f"0 0 0 {center}")
    half_gap = ir_spacing_mm / 2000
    for name, y in (("ir_left_IV", half_gap), ("ir_right_I", -half_gap)):
        chassis.find(f"./site[@name='{name}']").set("pos", f"0.112 {y} {0.085 - chassis_z:.6f}")
    tree.write(output, encoding="unicode")


def check_home(path, ir_spacing_mm):
    env = TrackEnv(model_path=path)
    model, data = env.model, env.data
    mujoco.mj_forward(model, data)
    feet = [model.geom(f"{leg}_foot").id for leg in LEG_NAMES]
    knees = [model.joint(f"{leg}_knee").id for leg in LEG_NAMES]
    contacts = data.geom_xpos[feet] - np.column_stack((np.zeros((6, 2)), model.geom_size[feet, 0]))
    np.testing.assert_allclose(contacts[:, 2], 0, atol=2e-6)
    np.testing.assert_allclose(np.linalg.norm(contacts - data.xanchor[knees], axis=1), 0.120, atol=2e-6)
    np.testing.assert_allclose(np.linalg.norm(np.diff(data.site_xpos[env.ir_ids], axis=0)), ir_spacing_mm / 1000, atol=2e-6)
    env.reset(seed=42)
    ground_contacts = data.contact.geom[np.any(data.contact.geom == env.ground_id, axis=1)]
    planted = int(np.count_nonzero(np.isin(feet, ground_contacts)))
    if planted != 6 or not np.isfinite(data.qpos).all():
        raise ValueError(f"HOME failed after settling: {planted}/6 feet in contact")
    return {"settled_feet": planted, "settled_chassis_clearance_m": float(data.qpos[2] - 0.025),
            "settled_ir_site_height_m": data.site_xpos[env.ir_ids, 2].tolist()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--steps", type=int, default=4096)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--gait-report", type=Path)
    parser.add_argument("--cad-reference", type=Path, help="Articulated CAD inspection MJCF to import")
    parser.add_argument("--probe-only", action="store_true", help="Build model and measure open-loop motion")
    parser.add_argument("--ir-spacing-mm", type=float, default=29,
                        help="Optical-center spacing hypothesis. Lab-01 front photo suggests about 29 mm.")
    args = parser.parse_args()
    if args.steps < 128 or args.steps % 128 or args.seed < 0:
        parser.error("--steps must be a positive multiple of 128 and --seed nonnegative")
    if not np.isfinite(args.ir_spacing_mm) or args.ir_spacing_mm <= 0:
        parser.error("--ir-spacing-mm must be positive and finite")
    args.output.mkdir(parents=True)
    candidate = args.output / "cm530_lab01.xml"
    if args.cad_reference:
        build_cad_model(args.cad_reference, candidate, args.ir_spacing_mm)
        home = check_cad_home(candidate, args.ir_spacing_mm)
    else:
        build_model(candidate, args.ir_spacing_mm)
        home = check_home(candidate, args.ir_spacing_mm)
    print(f"HOME check passed: {home}", flush=True)
    if args.cad_reference or args.probe_only:
        probes = motion_probe(candidate)
        (args.output / "motion-probe.json").write_text(
            json.dumps(probes, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
    if args.probe_only:
        return

    white, dark = np.array([475, 465]), np.array([276, 183])
    calibrated = partial(Trial, model_path=candidate, white=white, dark=dark)
    time_limit = 90
    gait = Gait()
    frames, cpg = METHODS["e4"]
    env = PolicyEnv(frames, cpg, time_limit, trial_factory=calibrated, gait=gait)
    torch.set_num_threads(1)
    policy = PPO("MlpPolicy", env, n_steps=128, batch_size=64, learning_rate=3e-4, gamma=0.98,
                 policy_kwargs={"net_arch": [32, 32]}, seed=args.seed, device="cpu")
    print(f"Starting E4 residual PPO on lab-01 candidate ({args.steps} decisions)", flush=True)
    policy.learn(args.steps)
    policy.save(args.output / "e4-lab01")
    print("Checkpoint saved. Evaluating paired holdout cases.", flush=True)

    cases, scale = HOLDOUT_CASES, HOLDOUT_SCALE
    suite = courses(scale)
    trials = []
    baselines = [("e0-original", Trial, gait), ("e0-lab01", calibrated, gait)]
    if args.gait_report:
        selected = json.loads(args.gait_report.read_text(encoding="utf-8"))["selected"]["gait"]
        baselines.append(("e2-lab01", calibrated, Gait(**selected)))
    for name, factory, baseline_gait in baselines:
        for track, seed, mirror in cases:
            course = Track(suite[track] * [1, -1 if mirror else 1])
            result = factory(course, baseline_gait, seed).run(time_limit)
            trials.append({"controller": name, "track": track, "seed": seed, "mirrored": mirror, **result})
    trials.extend({"controller": "e4-lab01", **row} for row in
                  policy_cases(env, lambda observation: policy.predict(observation, deterministic=True)[0], cases, scale))
    summary = list(summarize(trials))
    report = {"session": "lab-01", "seed": args.seed, "ppo_decisions": policy.num_timesteps,
              "model_sha256": hashlib.sha256(candidate.read_bytes()).hexdigest(), "home": home,
              "cad_reference": str(args.cad_reference) if args.cad_reference else None,
              "ir_spacing_mm": args.ir_spacing_mm, "ir_white_iv_i": white.tolist(), "ir_dark_iv_i": dark.tolist(),
              "gait_report": str(args.gait_report) if args.gait_report else None,
              "suite": "holdout", "course_scale": scale, "time_limit_s": time_limit,
              "summary": summary, "trials": trials}
    (args.output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
