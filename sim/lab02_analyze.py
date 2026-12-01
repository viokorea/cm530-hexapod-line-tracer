"""Analyze one Lab-02 capture without modifying its raw inputs."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import subprocess

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from fit_servo import fit
from benchmark import Trial
from controller import DARK as V16_DARK, WHITE as V16_WHITE
from robust_study import BoundedTrackEnv
from track import Track
from train import Gait, HIP_SIGN, TARGET_RATE, TICK
from lab02_twin import (IDS, HIP_IDS, POSE_COLUMNS, Twin, axes_from_home, feedback_at, fit_axis,
                        hold, link_angle, pose_file, pose_values, telemetry, wrap, yaw)
from lab02_vision import TAG_LEGS, camera_values, checked_transform, extract, load_tags, rows, write_csv
from lab_video import phase_deltas
from live_pose import calibration
from physics_study import Physics, candidate, dump
from identify_physics import provenance

VERSION = 1
TABLES = ("commands", "joint_feedback", "servo_response", "pose_stream", "phase_events", "job_events",
          "sync_events", "actions", "ir", "ir_raw", "gate_events", "buffer_events", "motion_faults", "ax_diagnostics")
CANDIDATES = {"v10": Physics(), "low-grip-edge": Physics(sliding=.06),
              "pad": Physics(sliding=.12, shape="pad", dim=6), "high-torsion-edge": Physics(sliding=.12, dim=4, torsion_m=.015)}


def images_for_overlay(video, fps, config, ground, skeleton, path):
    read = cv2.VideoCapture(str(video))
    width, height = config.get("image_size") or config["image_size_px"]
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
    if not writer.isOpened():
        read.release()
        raise ValueError("OpenCV cannot encode the overlay MP4")
    matrix, distortion = camera_values(config)
    rvec = cv2.Rodrigues(ground[0])[0]
    colors = {"observed": (80, 250, 80), "estimated": (30, 180, 255)}
    try:
        for segments in skeleton:
            ok, image = read.read()
            if not ok:
                raise ValueError("source video became unreadable during overlay export")
            for group, p0, p1 in segments:
                pixels = cv2.projectPoints(np.array([p0, p1]), rvec, ground[1], matrix, distortion)[0]
                a, b = (tuple(int(round(v)) for v in pixel[0]) for pixel in pixels)
                if all(abs(v) < 100000 for v in (*a, *b)):
                    cv2.line(image, a, b, colors[group], 2, cv2.LINE_AA)
                    cv2.circle(image, b, 3, colors[group], -1)
            cv2.putText(image, "Green: tag observation   Amber: model/estimated", (12, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1, cv2.LINE_AA)
            writer.write(image)
    finally:
        writer.release()
        read.release()


def playback(path, skeleton, pts):
    data = json.dumps([[[kind, np.asarray(a).round(5).tolist(), np.asarray(b).round(5).tolist()]
                         for kind, a, b in frame] for frame in skeleton])
    times = json.dumps((pts - pts[0]).tolist())
    path.write_text(f"""<!doctype html><meta charset="utf-8"><title>Lab-02 3D playback</title>
<canvas id="scene" width="900" height="570" style="background:#121820"></canvas><br>
<button id="play">Play / pause</button> <input id="index" type="range" min="0" step="1">
<span id="status"></span><p>Drag to orbit. Green = observed tags. Amber = model estimates.</p>
<script>
const frames={data}, times={times}, slider=document.getElementById('index');
const canvas=document.getElementById('scene'), ctx=canvas.getContext('2d');
let az=0.45, pitch=0.65, playing=false, start=0;
slider.max=frames.length-1; slider.value=0;
function draw(){{
  const i=Number(slider.value), f=frames[i]; ctx.clearRect(0,0,900,570);
  document.getElementById('status').textContent=times[i].toFixed(3)+' s';
  if(!f.length) return;
  const center=f[0][1];
  function project(p){{
    const [x,y,z]=p.map((v,j)=>v-center[j]);
    const depth=x*Math.sin(az)+y*Math.cos(az);
    return [450+1000*(x*Math.cos(az)-y*Math.sin(az)), 285+1000*(depth*Math.sin(pitch)-z*Math.cos(pitch))];
  }}
  for(const [kind,a,b] of f){{
    ctx.strokeStyle=kind==='observed'?'#57df88':'#ffae4f'; ctx.lineWidth=3;
    ctx.beginPath(); ctx.moveTo(...project(a)); ctx.lineTo(...project(b)); ctx.stroke();
  }}
}}
canvas.onpointerdown=(e)=>canvas.setPointerCapture(e.pointerId);
canvas.onpointermove=(e)=>{{if(e.buttons){{az+=e.movementX*.012; pitch+=e.movementY*.012; draw();}}}};
slider.oninput=()=>{{playing=false; draw();}};
document.getElementById('play').onclick=()=>{{
  playing=!playing; if(!playing)return;
  if(Number(slider.value)===frames.length-1)slider.value=0;
  start=performance.now()-times[slider.value]*1000;
  function step(now){{if(!playing)return; let i=Number(slider.value);
    while(i+1<times.length&&times[i+1]<(now-start)/1000)i++;
    slider.value=i; draw(); if(i+1<times.length)requestAnimationFrame(step);else playing=false;
  }}requestAnimationFrame(step);
}};draw();
</script>""", encoding="utf-8")


def pose_rows(frames, pts, clock, body_mount, output):
    body_rows, relatives, tags, links = [], [], [], []
    for frame, (records, stamp) in enumerate(zip(frames, pts)):
        mcu = None
        if clock and clock["interpolation_window_s"][0] <= stamp <= clock["interpolation_window_s"][1]:
            mcu = stamp * clock["mcu_ms_per_video_s"] + clock["offset_ms"]
        body_tag = records[0][0]
        body = body_tag @ body_mount if body_tag is not None else None
        inverse = np.linalg.inv(body) if body is not None else None
        body_rows.append((frame, stamp, mcu, body))
        relative = {}
        for tag, (pose, error, pixels, status, corners) in records.items():
            tags.append((frame, stamp, mcu, tag, status, error, pixels,
                         json.dumps(corners.tolist()) if corners is not None else None, *pose_values(pose)))
            if tag in TAG_LEGS:
                in_body = None if pose is None or inverse is None else inverse @ pose
                links.append((frame, stamp, mcu, tag, TAG_LEGS[tag], int(in_body is not None), *pose_values(in_body)))
                if in_body is not None:
                    relative[tag] = in_body
        relatives.append(relative)
    write_csv(output / "visual_tags.csv", ("frame", "video_pts_s", "mcu_ms", "tag_id", "status",
              "reprojection_px", "min_edge_px", "corners_px", *POSE_COLUMNS), tags)
    write_csv(output / "link_pose.csv", ("frame", "video_pts_s", "mcu_ms", "tag_id", "leg", "valid", *POSE_COLUMNS), links)
    pose_file(output / "pose.csv", body_rows)
    return body_rows, relatives


def kinematic(body_rows, relatives, home, twin, samples, commands, gap, output):
    joined, errors, skeleton = [], defaultdict(list), []
    mounts = twin.tag_mounts(home) if twin else {}
    for (index, stamp, mcu, body), relative in zip(body_rows, relatives):
        segments = []
        skeleton.append(segments)
        if body is not None:
            for tag_pose in relative.values():
                center = tag_pose[:3, 3]
                endpoint = center + .014 * tag_pose[:3, 0]
                segments.append(("observed", (body @ [*center, 1])[:3], (body @ [*endpoint, 1])[:3]))
        encoders = {j: feedback_at(samples, j, mcu, gap) for j in IDS} if mcu is not None else {}
        goals = hold(commands, mcu) if mcu is not None else {}
        valid = set()
        if twin and body is not None:
            twin.apply_base(body)
            valid = twin.apply_encoders(encoders)
            mujoco.mj_forward(twin.model, twin.data)
        for i, joint in enumerate(IDS):
            tag, leg = 5 + i//2, TAG_LEGS[5 + i//2]
            visual = None
            enc = encoders.get(joint)
            goal, speed = goals.get(joint, (None, None))
            tag_error, orientation_error = None, None
            mapped = twin.mapped(joint, enc) if twin else None
            if i % 2 == 0 and str(tag) in home and tag in relative:
                visual = link_angle(relative[tag], home[str(tag)])
                if joint in valid and tag in mounts:
                    predicted = twin.predict_tag(mounts[tag])
                    observed = body @ relative[tag]
                    tag_error = float(np.linalg.norm(predicted[:3, 3] - observed[:3, 3]))
                    orientation_error = float(Rotation.from_matrix(predicted[:3, :3].T @ observed[:3, :3]).magnitude())
            if twin and body is not None and i % 2 == 0:
                knee = IDS[i + 1]
                if joint in valid:
                    segments.append(("estimated", twin.anchor(joint), twin.anchor(knee)))
                    if knee in valid:
                        segments.append(("estimated", twin.anchor(knee), twin.data.geom_xpos[twin.geoms[leg]].copy()))
                elif visual is not None and tag in mounts:
                    home_ref = twin.entries[joint].get("q_ref_rad")
                    if home_ref is not None:
                        twin.data.qpos[twin.qadr[joint]] = home_ref + visual
                        mujoco.mj_forward(twin.model, twin.data)
                        segments.append(("estimated", twin.anchor(joint), twin.anchor(knee)))
            goal_error = None if goal is None or enc is None else enc - goal
            vis_error = None if visual is None or mapped is None else float(wrap(mapped -
                         twin.entries[joint]["q_ref_rad"] - visual))
            joined.append((index, stamp, mcu, joint, goal, speed, enc, mapped, visual, goal_error, vis_error,
                           tag_error, orientation_error))
            for label, value in (("goal_error_ticks", goal_error), ("encoder_vs_visual_rad", vis_error),
                                 ("virtual_tag_position_m", tag_error), ("virtual_tag_orientation_rad", orientation_error)):
                if value is not None:
                    errors[(joint, label)].append(value)
    write_csv(output / "joined_joints.csv", ("frame", "video_pts_s", "mcu_ms", "joint_id", "goal_ticks", "speed",
              "present_ticks_interp", "mapped_rad", "visual_home_relative_rad", "present_minus_goal_ticks",
              "encoder_minus_visual_rad", "virtual_tag_position_residual_m", "virtual_tag_orientation_residual_rad"), joined)
    write_csv(output / "joint_residuals.csv", ("joint_id", "metric", "n", "rms"),
              ((joint, label, len(values), np.sqrt(np.mean(np.square(values)))) for (joint, label), values in errors.items()))
    return skeleton


def stage_metrics(output, bodies, clock, tables):
    phases = output / "halfsteps.csv"
    legacy = [(index, stamp, (0, *body[:3, 3], yaw(body)) if body is not None else None)
              for index, stamp, mcu, body in bodies if mcu is not None]
    phase_deltas(legacy, clock, tables, phases)
    deltas = rows(phases)
    tagged = [(row["halfstep"], int(row["halfstep"]) % 2, row["start_ms"], row["end_ms"],
               row["duration_ms"], row["body_dx_m"], row["body_dy_m"], row["dyaw_rad"], row["valid"]) for row in deltas]
    write_csv(phases, ("halfstep", "tripod", "start_ms", "end_ms", "duration_ms",
                       "body_dx_m", "body_dy_m", "dyaw_rad", "valid"), tagged)


def run_diagnostics(tables, output, report):
    phase_names = ("lift", "sweep", "land")
    gates = defaultdict(list)
    for row in tables["gate_events"]:
        if row["error_ticks"]:
            gates[(int(row["phase"]), int(row["joint_id"]))].append(float(row["error_ticks"]))
    report["phase_gate"] = [{"phase": phase_names[phase], "joint_id": joint, "n": len(values),
                             "abs_error_p95_ticks": float(np.percentile(np.abs(values), 95))}
                            for (phase, joint), values in sorted(gates.items()) if 0 <= phase < len(phase_names)]
    report["buffer_events"] = tables["buffer_events"]
    report["motion_faults"] = tables["motion_faults"]
    phases = rows(output / "halfsteps.csv")
    valid = [phase for phase in phases if phase["valid"] == "1"]
    report["halfstep_ab"] = {
        str(tripod): {key: (float(np.mean(values)) if values else None)
                      for key in ("body_dx_m", "body_dy_m", "dyaw_rad", "duration_ms")
                      for values in [[float(row[key]) for row in valid if int(row["tripod"]) == tripod]]}
        for tripod in (0, 1)}
    report["valid_halfsteps"] = len(valid)
    if len(valid) >= 4 and report.get("condition") in ("fixed", "follow"):
        y = np.cumsum([float(row["body_dy_m"]) for row in valid])
        t = np.array([float(row["end_ms"]) for row in valid])
        if np.ptp(t):
            baseline = np.polyval(np.polyfit(t-t[0], y, 1), t-t[0])
            report["body_frame_weaving_mm"] = {
                "detrended_rms": rms((1000 * (y - baseline)).tolist()),
                "net_lateral_sum": float(y[-1] * 1000),
                "definition": "halfstep local lateral increments; excludes within-halfstep motion"}
    actions, optical, gate = (tables[name] for name in ("actions", "ir_raw", "gate_events"))
    if not (actions or optical or gate):
        return
    fig, axes = plt.subplots(3, 1, figsize=(9, 6), sharex=True, layout="constrained")
    for side in ("left_adc", "right_adc"):
        sample = [(int(row["time_ms"]), int(row[side])) for row in optical if row[side]]
        if sample:
            axes[0].plot(*np.asarray(sample).T, ".", label=side)
    axes[0].set_ylabel("Raw ADC")
    if optical:
        axes[0].legend()
    if actions:
        axes[1].step([int(row["time_ms"]) for row in actions],
                     [int(row["left_ticks"]) - int(row["right_ticks"]) for row in actions], where="post")
    axes[1].set_ylabel("Left − right travel (ticks)")
    valid_gate = [(int(row["time_ms"]), int(row["error_ticks"])) for row in gate if row["error_ticks"]]
    if valid_gate:
        axes[2].axhspan(-10, 10, alpha=.12)
        axes[2].plot(*np.asarray(valid_gate).T, ".")
    axes[2].set(xlabel="MCU timestamp (ms)", ylabel="Gate error (ticks)")
    fig.savefig(output / "ir-steering-gate.png", dpi=130)
    plt.close(fig)


def replay_inputs(body_rows, samples, groups, tables, metadata):
    if metadata.get("firmware_profile") != "lab02":
        raise ValueError("free replay requires Lab-02 actual C send timestamps")
    if metadata.get("incomplete_job"):
        raise ValueError("collector ended before completion of a firmware job")
    if int(metadata.get("serial", {}).get("missing_packets", 0)):
        raise ValueError("sequence gap in capture; command completeness unknown")
    if any(int(row["rows_dropped"]) for row in tables["buffer_events"]):
        raise ValueError("buffer overflow; motion inputs may be incomplete")
    jobs = [r for r in tables["job_events"] if int(r["job"]) in (3, 4) and int(r["result"]) == 0]
    end_jobs = [r for r in tables["job_events"] if int(r["job"]) in (3, 4) and int(r["result"]) != 0]
    if len(jobs) != 1 or len(end_jobs) != 1 or len(tables["buffer_events"]) != 1:
        raise ValueError("free replay needs exactly one bounded motion, ending status and buffer summary")
    commands = {time: values for time, values in groups.items() if set(values) == set(IDS)}
    if len(commands) != len(groups) or not commands:
        raise ValueError("free replay needs complete 12-servo goal packets")
    start = min(commands)
    initial = {}
    for joint in IDS:
        times, ticks = samples.get(joint, ([], []))
        candidates = [value for t, value in zip(times, ticks) if 0 <= start - t <= 5000 and value is not None]
        if candidates:
            initial[joint] = candidates[-1]
    body_samples = [(abs(t - start), pose) for _, _, t, pose in body_rows if pose is not None and
                    t is not None and 0 <= start - t <= 80]
    if set(initial) != set(IDS) or not body_samples:
        raise ValueError("record monitor 1 100 within 5 s before motion and keep the body tag visible at launch")
    ending = max((int(r["time_ms"]) for r in tables["phase_events"] if int(r["phase"]) == 2), default=max(commands))
    times = [(frame, t) for frame, _, t, _ in body_rows if t is not None and start <= t <= ending]
    if not times:
        raise ValueError("no synchronized frames in the motion interval")
    if tables["buffer_events"] and not any(int(r["rows_used"]) >= 12 for r in tables["buffer_events"]):
        raise ValueError("missing buffered movement rows")
    return min(body_samples, key=lambda x: x[0])[1], initial, commands, times


def replay_all(args, body_rows, samples, commands, tables, metadata, entries, home, report):
    if args.body_is_tag:
        raise ValueError("record the body-origin mounting transform before free replay")
    body, initial, sent, times = replay_inputs(body_rows, samples, commands, tables, metadata)
    params = json.loads(args.actuator.read_text(encoding="utf-8")) if args.actuator else {}
    names = args.candidate if args.candidate else ["as-supplied"]
    matches = {frame: pose for frame, _, _, pose in body_rows if pose is not None}
    results, plots = {}, {}
    for name in names:
        if name == "as-supplied":
            model = mujoco.MjModel.from_xml_path(str(args.model))
        else:
            model = mujoco.MjModel.from_xml_string(candidate(args.model, CANDIDATES[name]))
        twin = Twin(model, entries)
        mounts = twin.tag_mounts(home)
        virtual_tags = []
        predicted = []
        for frame, time, pose, joints in twin.replay(body, initial, sent, times, params):
            predicted.append((frame, time, pose, joints))
            mujoco.mj_kinematics(twin.model, twin.data)
            for tag, mount in mounts.items():
                virtual_tags.append((frame, time, tag, *pose_values(twin.predict_tag(mount))))
        if mounts:
            write_csv(args.output / f"command-tags-{name}.csv", ("frame", "mcu_ms", "tag_id", *POSE_COLUMNS),
                      virtual_tags)
        xy_error, yaw_error, joint_error = [], [], defaultdict(list)
        trace = []
        for frame, stamp, pose, joints in predicted:
            truth = matches.get(frame)
            if truth is not None:
                xy_error.append(np.linalg.norm(truth[:2, 3] - pose[:2, 3]))
                yaw_error.append(wrap(yaw(truth) - yaw(pose)))
            for key, q in joints.items():
                present = twin.mapped(key, feedback_at(samples, key, stamp, args.max_gap_ms))
                if present is not None:
                    joint_error[key].append(present - q)
                trace.append((frame, stamp, key, q, present))
        write_csv(args.output / f"command-replay-{name}.csv", ("frame", "mcu_ms", *POSE_COLUMNS),
                  ((f, t, *pose_values(pose)) for f, t, pose, _ in predicted))
        write_csv(args.output / f"command-joints-{name}.csv", ("frame", "mcu_ms", "joint_id", "predicted_rad",
                  "measured_rad_interp"), trace)
        plots[name] = [(t, pose) for _, t, pose, _ in predicted]
        results[name] = {"xy_rms_m": rms(xy_error), "yaw_rms_deg": float(np.rad2deg(rms(yaw_error))) if yaw_error else None,
                         "matched_body_frames": len(xy_error),
                         "joint_rms_rad": {key: {"n": len(value), "rms": rms(value)} for key, value in joint_error.items()}}
    report["actuator_parameters"] = params
    report["command_replay_mode"] = "free dynamics, measured initial state once, logged commands only"
    report["command_replay"] = results
    if args.track:
        points = json.loads(args.track.read_text(encoding="utf-8"))["xy_m"]
        report["autonomous_v16"] = {}
        for name in names:
            path = args.model
            if name != "as-supplied":
                path = args.output / f"candidate-{name}.xml"
                path.write_text(candidate(args.model, CANDIDATES[name]), encoding="utf-8")
            autonomous, reason = autonomous_replay(path, entries, points, body, initial, params, sent, times)
            write_csv(args.output / f"autonomous-v16-{name}.csv", ("frame", "mcu_ms", *POSE_COLUMNS),
                      ((frame, stamp, *pose_values(pose)) for frame, stamp, pose in autonomous))
            plots[f"autonomous:{name}"] = [(stamp, pose) for _, stamp, pose in autonomous]
            overlap = [(matches[f], pose) for f, _, pose in autonomous if f in matches]
            report["autonomous_v16"][name] = {
                "outcome": reason, "matched_frames": len(overlap),
                "xy_rms_m": rms([np.linalg.norm(real[:2, 3]-sim[:2, 3]) for real, sim in overlap]),
                "ir_calibration": "compiled v16 endpoints; edge model uncalibrated",
                "aligned_sampling": "nearest simulated phase endpoint within 80 ms",
                "actuator_scope": "command delay and target-rate proxy; no additional position lag"}
    return plots


def autonomous_replay(path, entries, points, body, initial, params, sent, times):
    from functools import partial

    track = Track(points)
    env_factory = partial(BoundedTrackEnv, feedback_gate=True, delay_ms=params.get("command_delay_ms", 0))
    trial = Trial(track, Gait(), 530, model_path=path, env_factory=env_factory, white=V16_WHITE, dark=V16_DARK)
    env = trial.env
    twin = Twin(env.model, entries)
    twin.data = env.data
    mujoco.mj_resetData(env.model, env.data)
    twin.apply_base(body)
    if twin.apply_encoders(initial) != set(IDS):
        raise ValueError("autonomous replay requires all 12 calibrated initial joints")
    env.data.ctrl[:] = env.data.qpos[7:]
    env.requested = env.active_target = env.data.ctrl.copy()
    env.pending.clear()
    env.hip_ticks = env.data.qpos[7::2] / (TICK * HIP_SIGN)
    trial.landed_target = env.data.ctrl.copy()
    env.target_rate[:] = TARGET_RATE * params.get("rate_scale", 1)
    env.sensor_bias[:] = 0
    env.model.geom_friction[env.ground_id, 0] = .9
    mujoco.mj_forward(env.model, env.data)
    trial.position = env.data.qpos[:2].copy()
    trial.segment, trial.progress, trial.lateral = track.progress(trial.position, 0)
    trial.initial_progress = trial.max_progress = trial.progress
    trial.start_time = 0
    start = min(sent)
    elapsed_limit = (times[-1][1] - start) / 1000
    history = [(start, twin.body())]
    while trial.outcome is None and trial.elapsed < elapsed_limit:
        trial.step(elapsed_limit)
        history.append((start + 1000 * trial.elapsed, twin.body()))
        if env.failed_phase:
            trial.outcome = "feedback_stop"
    t = np.array([stamp for stamp, _ in history])
    aligned = []
    for frame, stamp in times:
        index = int(np.argmin(abs(t-stamp)))
        if abs(t[index]-stamp) <= 80:
            aligned.append((frame, stamp, history[index][1]))
    return aligned, trial.outcome or "observation_window"


def rms(values):
    return float(np.sqrt(np.mean(np.square(values)))) if values else None


def path_plot(path, bodies, predicted):
    fig, axes = plt.subplots(1, 2, figsize=(9, 4), layout="constrained")
    if predicted:
        first = min(trace[0][0] for trace in predicted.values())
        last = max(trace[-1][0] for trace in predicted.values())
    else:
        first, last = -np.inf, np.inf
    measured = [(mcu if mcu is not None else stamp*1000, body) for _, stamp, mcu, body in bodies
                if body is not None and (not predicted or mcu is not None and first <= mcu <= last)]
    datasets = {"vision": measured, **predicted}
    origin = min((trace[0][0] for trace in datasets.values() if trace), default=0)
    for name, trace in datasets.items():
        if trace:
            t = [(stamp - origin)/1000 for stamp, _ in trace]
            xy = np.array([p[:2, 3] for _, p in trace])
            axes[0].plot(*xy.T, label=name)
            axes[1].plot(t, np.rad2deg(np.unwrap([yaw(p) for _, p in trace])), label=name)
    axes[0].set(xlabel="World X (m)", ylabel="World Y (m)", aspect="equal")
    axes[1].set(xlabel="Aligned time (s)", ylabel="Yaw (deg)")
    for axis in axes:
        if axis.lines:
            axis.legend(fontsize=7)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--tags", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--video", type=Path)
    parser.add_argument("--mode", choices=("qc", "vision", "kinematic", "dynamics", "all"), default="all")
    parser.add_argument("--model", type=Path)
    parser.add_argument("--candidate", nargs="+", choices=tuple(CANDIDATES))
    parser.add_argument("--joints", type=Path, help="HOME/sign/range file in live_pose format")
    parser.add_argument("--home-axis", type=Path)
    parser.add_argument("--home-window", type=float, nargs=2, metavar=("VIDEO_START", "VIDEO_END"))
    parser.add_argument("--fit-axis", type=int, choices=tuple(TAG_LEGS))
    parser.add_argument("--track", type=Path, help="surveyed track xy_m JSON; enables separate autonomous v16 simulation")
    parser.add_argument("--actuator", type=Path, help="frozen, separately justified delay/rate/lag JSON")
    parser.add_argument("--fit-servo", action="store_true", help="exploratory supported fit on calibration runs")
    parser.add_argument("--max-gap-ms", type=float, default=120)
    parser.add_argument("--no-overlay", action="store_true")
    args = parser.parse_args()
    if not args.run.is_dir() or args.max_gap_ms <= 0 or (args.fit_axis and not args.home_axis):
        parser.error("provide a run directory, positive max gap, and --home-axis for axis fitting")
    if args.mode in ("kinematic", "dynamics") and (not args.model or not args.joints):
        parser.error("explicit kinematic/dynamics mode requires --model and --joints")
    try:
        execute(args)
    except (ValueError, KeyError, TypeError, OSError, cv2.error) as error:
        parser.exit(2, f"Lab-02: {error}\n")


def execute(args):
    config = json.loads(args.calibration.read_text(encoding="utf-8-sig"))
    metadata_file = args.run / "metadata.yaml"
    metadata = (yaml.safe_load(metadata_file.read_text(encoding="utf-8")) or {}) if metadata_file.is_file() else {}
    video = args.video or (args.run / metadata.get("video", "overhead.mp4"))
    tags = load_tags(args.tags)
    args.body_is_tag = tags[0].get("tag_from_body") is None
    body_mount = np.eye(4) if args.body_is_tag else checked_transform(tags[0]["tag_from_body"])
    if args.output.resolve().is_relative_to(args.run.resolve()):
        raise ValueError("put the derived output outside the raw run directory")
    if args.fit_servo or args.fit_axis or args.home_window:
        if metadata.get("role") != "calibration":
            raise ValueError("record role=calibration before collecting any calibration used for fitting")
    if args.candidate and not args.model:
        raise ValueError("--candidate requires the unmodified v10 source XML in --model")
    args.output.mkdir(parents=True, exist_ok=False)
    sync = args.run / "sync_events.csv"
    pts, frames, ground, clock, report = extract(video, config, tags, args.calibration.parent,
                                                  sync if args.mode != "vision" else None)
    tables = {kind: rows(args.run / f"{kind}.csv") for kind in TABLES}
    boots = {int(row["boot_index"]) for table in tables.values() for row in table}
    report["boot_indices"] = sorted(boots)
    if len(boots) > 1 or metadata.get("serial", {}).get("resets"):
        clock = None
        report["sync_issue"] = "multiple boot segments; split and resynchronize"
    dump(args.output / "sync_quality.json", {**report, "clock": clock})
    bodies, relatives = pose_rows(frames, pts, clock, body_mount, args.output)
    report.update(schema_version=VERSION, run_id=metadata.get("run_id"), role=metadata.get("role"),
                  condition=metadata.get("condition"), serial=metadata.get("serial"), firmware_commit=metadata.get("firmware_commit"),
                  body_origin="tag-center proxy" if args.body_is_tag else "surveyed tag-to-body transform",
                  valid_counts={str(key): dict(Counter(frame[key][3] for frame in frames if key in frame)) for key in tags},
                  missing_evidence=["foot slip", "contact forces", "independent system identification validation"],
                  sources=[provenance(path) for path in (video, args.calibration, args.tags, args.model, args.home_axis,
                          args.joints, args.actuator, args.track, metadata_file,
                          args.calibration.parent / config["ground_reference_image"] if config.get("ground_reference_image") else None,
                          *(args.run / f"{name}.csv" for name in TABLES)) if path and path.is_file()])
    git = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True, check=False) if Path(".git").exists() else None
    report["analysis_commit"] = git.stdout.strip() if git and git.returncode == 0 else None
    report["libraries"] = {"opencv": cv2.__version__, "mujoco": mujoco.__version__}
    if args.mode == "qc":
        dump(args.output / "report.json", report)
        return
    home = json.loads(args.home_axis.read_text(encoding="utf-8")) if args.home_axis else {}
    for tag, entry in home.items():
        if not np.isclose(entry["actual_black_size_m"], tags[int(tag)]["actual_black_size_m"], atol=.0001):
            raise ValueError(f"tag {tag} edge size changed since HOME capture")
    if args.home_window:
        lo, hi = args.home_window
        home = axes_from_home([rel for time, rel in zip(pts, relatives) if lo <= time <= hi], tags)
        if not home:
            raise ValueError("HOME window needs at least five frames with body and thigh visible")
    if args.fit_axis:
        if args.body_is_tag:
            raise ValueError("axis calibration requires the surveyed tag_from_body frame")
        if clock is None:
            raise ValueError("synchronize the supported axis step before calibrating it")
        tag = args.fit_axis
        servo = [row for row in tables["servo_response"] if int(row["joint_id"]) == HIP_IDS[tag-5]]
        if not servo or str(tag) not in home:
            raise ValueError("axis calibration needs the joint-specific supported run and HOME reference")
        start, end = int(servo[0]["time_ms"]), int(servo[-1]["time_ms"])
        paired = [(time, r[tag]) for (_, _, time, _), r in zip(bodies, relatives)
                  if time is not None and start <= time <= end and tag in r]
        entry = fit_axis([pose for _, pose in paired], home[str(tag)])
        readings, _, _ = telemetry(tables, clock["boot_index"])
        hip = HIP_IDS[tag-5]
        pairs = [(present, link_angle(pose, entry)) for time, pose in paired
                 if (present := feedback_at(readings, hip, time, 60)) is not None]
        if len(pairs) >= 8:
            ticks, rotations = np.asarray(pairs).T
            if np.ptp(ticks) >= 10:
                unwrapped = np.unwrap(rotations)
                slope, intercept = np.polyfit(ticks, unwrapped, 1)
                entry["encoder_vs_visual_fit"] = {"radians_per_tick_signed": float(slope),
                    "rms_rad": rms((unwrapped - (slope*ticks + intercept)).tolist()), "n": len(pairs),
                    "interpretation": "supported observation; manually review before editing joint mapping"}
        home[str(tag)] = entry
    if args.home_window or args.fit_axis:
        report["home_axis_fit"] = home
        dump(args.output / "home-axis.json", home)
    samples, groups = {}, {}
    groups_ok = True
    if clock:
        try:
            samples, groups, report["discarded_feedback_rows"] = telemetry(tables, clock["boot_index"])
        except ValueError as error:
            groups_ok = False
            report["telemetry_issue"] = str(error)
        if (args.run / "phase_events.csv").exists():
            stage_metrics(args.output, bodies, clock, args.run / "phase_events.csv")
        run_diagnostics(tables, args.output, report)
    if args.fit_servo:
        if metadata.get("condition") != "supported" or len(boots) > 1:
            raise ValueError("supported actuator fitting requires a single-boot run recorded as supported")
        pairs = defaultdict(list)
        for row in tables["servo_response"]:
            if row["valid"] == "1":
                pairs[row["joint_id"]].append(tuple(float(row[key]) for key in
                     ("time_ms", "goal_ticks", "present_ticks", "speed")) +
                     (float(row["goal_sent_ms"]) if row["goal_sent_ms"] else float("nan"),))
        if not pairs:
            raise ValueError("no valid supported servo samples")
        dump(args.output / "supported-servo-fit.json",
             {key: fit(values) for key, values in pairs.items()})
    entries = calibration(args.joints) if args.joints else None
    twin = Twin(mujoco.MjModel.from_xml_path(str(args.model)), entries) if args.model and entries and not args.body_is_tag else None
    if args.model and entries and args.body_is_tag:
        report["kinematic_issue"] = "survey tag_from_body for chassis FK"
    skeleton = kinematic(bodies, relatives, home, twin, samples, groups, args.max_gap_ms, args.output)
    predicted = {}
    if args.mode in ("all", "dynamics"):
        try:
            if not clock or not groups_ok or not twin:
                raise ValueError("free replay needs synchronized timestamps, complete motion telemetry and --model/--joints")
            predicted = replay_all(args, bodies, samples, groups, tables, metadata, entries, home, report)
        except ValueError as error:
            report["command_replay_issue"] = str(error)
    playback(args.output / "skeleton-3d.html", skeleton, pts)
    if not args.no_overlay:
        images_for_overlay(video, report["fps_median"], config, ground, skeleton, args.output / "skeleton-overlay.mp4")
        report["overlay_timing"] = "CFR preview; CSV and 3D player use source PTS"
    path_plot(args.output / "trajectory.png", bodies, predicted)
    dump(args.output / "report.json", report)
    if args.mode == "dynamics" and not predicted:
        raise ValueError(report.get("command_replay_issue", "free replay produced no predictions"))
    if args.mode == "kinematic" and (not clock or not twin):
        raise ValueError(report.get("kinematic_issue") or report["sync_issue"])


if __name__ == "__main__":
    main()
