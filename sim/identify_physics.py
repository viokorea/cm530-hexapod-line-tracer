"""Aggregate S1/S2 and screen physical candidates against existing Lab-01 measurements."""
import argparse
from collections import Counter, defaultdict
import csv
import gzip
from hashlib import sha256
import json
from pathlib import Path
from statistics import median

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import theilslopes

from fit_servo import fit, replay
from physics_study import dump


def jsonl(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def provenance(path, root=None):
    name = path.relative_to(root) if root else path
    return {"path": name.as_posix(), "sha256": sha256(path.read_bytes()).hexdigest()}


def servo_data(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return np.array([tuple(float(r[key]) for key in ("time_ms", "goal_ticks", "present_ticks", "speed")) +
                        (float(r["goal_sent_ms"]) if r["goal_sent_ms"] else np.nan,)
                         for r in csv.DictReader(stream) if r["valid"] == "1"])


def replay_servo(rows, parameters):
    time, goal, present, speed, sent = rows.T
    changed = np.r_[True, (np.diff(goal) != 0) | (np.diff(speed) != 0)]
    command_times = np.where(np.isfinite(sent[changed]), sent[changed], time[changed]) - time[0]
    model = replay(time - time[0], goal[changed], speed[changed], present[0], parameters, command_times)[:, 0]
    return model, float(np.sqrt(np.mean((model - present) ** 2)))


def servo_analysis(lab, output):
    runs = {"lf-hip-video-175350": "analysis/replayed-servo_response.csv",
            "lf-hip-video-repeat-180700": "servo_response.csv", "rf-hip-step-181354": "servo_response.csv",
            "lf-knee-step-181540": "servo_response.csv"}
    report = {}
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
    original_fit = None
    for ax, (run, filename) in zip(axes.flat, runs.items()):
        path = lab / "runs" / run / filename
        rows = servo_data(path)
        result = fit(rows.tolist())
        parameters = tuple(result[key] for key in ("command_delay_ms", "rate_scale", "position_lag_ms"))
        estimate, _ = replay_servo(rows, parameters)
        t = rows[:, 0] - rows[0, 0]
        ax.step(t, rows[:, 1], where="post", color="0.7", label="logged goal")
        ax.plot(t, rows[:, 2], ".", label="encoder")
        ax.plot(t, estimate, label="same-run fit")
        report[run] = {"input": provenance(path, lab), "condition": "supported", **result,
                       "role": "fit" if original_fit is None else "single-run diagnostic"}
        if run == "lf-hip-video-repeat-180700":
            cross, error = replay_servo(rows, original_fit)
            ax.plot(t, cross, "--", label="first-run parameters")
            report[run].update(role="exploratory out-of-run replay; same-run fit shown separately",
                               first_run_rmse_ticks=error, compatible_at_2_ticks=error <= 2)
        if original_fit is None:
            original_fit = parameters
        ax.set(title=run, xlabel="Time since first sample (ms)", ylabel="Encoder ticks")
        ax.legend(fontsize=8)
    fig.savefig(output / "servo-step-replay.png", dpi=145)
    plt.close(fig)
    return report


def robust_motion(t, x, y, heading):
    velocity = np.array([theilslopes(position, t).slope for position in (x, y)])
    direction = velocity / max(np.linalg.norm(velocity), 1e-9)
    position = np.column_stack((x, y))
    relative = position - position[0]
    along = relative @ direction
    lateral = relative @ np.array([-direction[1], direction[0]])
    yaw = np.rad2deg(np.unwrap(heading))
    return {"speed_mm_s": float(np.linalg.norm(velocity) * 1000),
            "yaw_deg_s": float(theilslopes(yaw, t).slope),
            "t_s": t - t[0], "along_mm": along * 1000, "lateral_mm": lateral * 1000,
            "relative_yaw_deg": yaw - yaw[0]}


def sim_motion(trace):
    t, x, y, yaw = np.asarray([[row[key] for key in ("time_s", "x", "y", "yaw")] for row in trace["poses"]]).T
    return robust_motion(t, x, y, yaw)


def read_video(path):
    groups = defaultdict(list)
    with path.open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            groups[row["segment"]].append([float(row[k]) for k in ("video_seconds", "tag_x_m", "tag_y_m", "yaw_deg")])
    return {name: robust_motion(t, x, y, np.deg2rad(yaw))
            for name, points in groups.items() for t, x, y, yaw in [np.asarray(points).T]}


def screen(s1, video, output):
    with gzip.open(s1 / "traces.jsonl.gz", "rt", encoding="utf-8") as stream:
        traces = [json.loads(line) for line in stream]
    rows = jsonl(s1 / "summary.jsonl")
    assert len(rows) == len(traces) and all(t["run"] == i for i, t in enumerate(traces, 1))
    motions = {}
    groups = defaultdict(list)
    for row, trace in zip(rows, traces):
        if row.get("gate") or row["outcome"] != "budget_complete":
            continue
        motion = sim_motion(trace)
        motions[trace["run"]] = motion
        groups[row["case"]].append((row, motion, trace["run"]))
    low, high = sorted(video[key]["speed_mm_s"] for key in ("straight_1", "straight_2"))
    corner = abs(video["corner"]["yaw_deg_s"])
    result = []
    for name, runs in groups.items():
        straight = [(row, m, n) for row, m, n in runs if row["command"] == "straight"]
        pivot = [(row, m, n) for row, m, n in runs if row["command"] in ("left", "right")]
        if len(straight) != 3 or len(pivot) != 6:
            continue
        speed = median(m["speed_mm_s"] for _, m, _ in straight)
        yaw = median(abs(m["yaw_deg_s"]) for _, m, _ in pivot)
        speed_gap = max(low - speed, speed - high, 0)
        yaw_gap = abs(yaw - corner)
        row, _, run = next(r for r in straight if r[0]["seed"] == 531)
        result.append({"case": name, "model_sha256": row["model_sha256"], "physics": row["physics"],
                       "straight_mm_s": speed, "pivot_deg_s": yaw,
                       "speed_outside_interval_mm_s": speed_gap, "yaw_residual_deg_s": yaw_gap,
                       "standard_screen": speed_gap <= 5 and yaw_gap <= 4,
                       "tight_screen": speed_gap <= 0 and yaw_gap <= 2,
                       "wide_screen": speed_gap <= 10 and yaw_gap <= 8,
                       "descriptor_distance": float(np.hypot(speed_gap / 5, yaw_gap / 4)),
                       "straight_error_p95_ticks": median(r["error_p95_ticks"] for r, _, _ in straight),
                       "straight_slip_m_s": median(r["slip_m_s_median"] for r, _, _ in straight),
                       "centered_straight_trace": run})
    result.sort(key=lambda x: (x["descriptor_distance"], x["case"]))
    fig, ax = plt.subplots(figsize=(8, 5), layout="constrained")
    ax.axvspan(low, high, alpha=.13, label="Two video straight windows")
    ax.axhspan(corner - 4, corner + 4, color="tab:orange", alpha=.14, label="Corner screen")
    for matched in (False, True):
        chosen = [r for r in result if r["standard_screen"] == matched]
        ax.scatter([r["straight_mm_s"] for r in chosen], [r["pivot_deg_s"] for r in chosen],
                   label="Within standard screen" if matched else "Outside standard screen", s=24)
    ax.set(xlabel="Simulated straight planar speed (mm/s)", ylabel="Simulated absolute pivot speed (deg/s)")
    ax.legend()
    fig.savefig(output / "candidate-screen.png", dpi=145)
    plt.close(fig)
    return result, motions, traces


def phase_plot(traces, selected, output):
    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True, layout="constrained")
    for case, run in selected.items():
        phases = [p for half in traces[run - 1]["half_steps"][:6] for p in half["phases"]]
        indices = range(len(phases))
        axes[0].plot(indices, [p["actual_ticks"][0] - p["goal_ticks"][0] for p in phases],
                     marker=".", label=case)
        axes[1].plot(indices, [sum(c["wrench"][0] for c in p["contacts"] if c["foot"]) for p in phases],
                     marker=".", label=case)
        axes[2].plot(indices, [1000 * p["y"] for p in phases], marker=".", label=case)
    axes[0].axhspan(-10, 10, alpha=.13, label="10-tick reference")
    for ax, label in zip(axes, ("LF hip actual − target (ticks)", "Foot normal force sum (N)", "Body y (mm)")):
        ax.set_ylabel(label)
        ax.legend(fontsize=7)
    axes[-1].set_xticks(range(18), ["lift", "sweep", "land"] * 6, rotation=45)
    axes[-1].set_xlabel("Phase boundary, first six half-steps")
    fig.savefig(output / "phase-aligned.png", dpi=145)
    plt.close(fig)


def overlay(video, simulation, output):
    fig, axes = plt.subplots(2, 3, figsize=(13, 6), layout="constrained")
    for j, (xkey, ykey, title, xlabel, ylabel) in enumerate((
        ("along_mm", "lateral_mm", "Planar displacement", "Along fitted direction (mm)", "Lateral from fitted direction (mm)"),
        ("t_s", "lateral_mm", "Lateral motion", "Relative time (s)", "Lateral displacement (mm)"),
        ("t_s", "relative_yaw_deg", "Yaw", "Relative time (s)", "Yaw change (deg)"))):
        for row, (data, group) in enumerate(((video, "Lab video"), (simulation, "MuJoCo"))):
            ax = axes[row, j]
            for name, motion in data.items():
                ax.plot(motion[xkey], motion[ykey], label=name, linewidth=1)
            ax.set(title=f"{group}: {title}", xlabel=xlabel, ylabel=ylabel)
            ax.legend(fontsize=7)
    fig.savefig(output / "trajectory-comparison.png", dpi=145)
    plt.close(fig)


def s1_plot(rows, output):
    fig, axes = plt.subplots(1, 3, figsize=(13, 4), layout="constrained")
    for ax, (command, metric, title) in zip(axes, (
        ("straight", "progress_mm_s", "Straight progress (mm/s)"),
        ("left", "yaw_deg_s", "Pivot yaw (deg/s)"),
        ("straight", "error_p95_ticks", "Straight tracking p95 (ticks)"))):
        values = np.array([[median(r[metric] for r in rows
                 if r["command"] == command and r["case"] == f"fric-{mu}-torque-{cap}")
                 for mu in (0.06, 0.12, 0.24, 0.48, 0.9)] for cap in (0.2, 0.4, 0.8)])
        img = ax.imshow(values, aspect="auto")
        for (j, i), value in np.ndenumerate(values):
            ax.text(i, j, f"{value:.1f}", ha="center", va="center",
                    color="white" if value < np.mean([values.min(), values.max()]) else "black")
        ax.set(title=title, xlabel="Sliding coefficient", ylabel="Torque cap (N·m)",
               xticks=range(5), xticklabels=(.06, .12, .24, .48, .9),
               yticks=range(3), yticklabels=(.2, .4, .8))
        fig.colorbar(img, ax=ax)
    fig.savefig(output / "s1-contact-actuation.png", dpi=145)
    plt.close(fig)


def s2_plot(rows, output):
    fig, axes = plt.subplots(1, 3, figsize=(13, 4), layout="constrained")
    for ax, geometry in zip(axes, ("v9", "v10", "cv-asymmetric")):
        for command in ("straight", "closed"):
            for mu in (.12, .48, .9):
                values = [r["detrended_rms_mm"] for r in rows if r["case"] == "geometry" and
                          r["geometry"] == geometry and r["command"] == command and
                          r["physics"]["sliding"] == mu and r["detrended_rms_mm"] is not None]
                ax.scatter([mu] * len(values), values, color={"straight": "C0", "closed": "C1"}[command],
                                    s=26, alpha=.7, marker="o" if command == "straight" else "s",
                                    label=command if mu == .12 else None)
        ax.set(title=geometry, xlabel="Sliding coefficient", ylabel="Detrended lateral RMS (mm)", ylim=(0, 6))
        ax.legend()
    fig.savefig(output / "s2-weaving.png", dpi=145)
    plt.close(fig)


def optics_plot(rows, output):
    fig, axes = plt.subplots(2, 3, figsize=(13, 7), layout="constrained")
    for axes_row, mu in zip(axes, (.12, .48)):
        for ax, gain in zip(axes_row, (.65, 1.0, 1.35)):
            for spacing in (10, 29):
                for delay in (0, 32, 80):
                    values = [median(r["detrended_rms_mm"] for r in rows if r["case"] == "optics" and
                                     r["physics"]["sliding"] == mu and r["ir_gain"] == gain and
                                     r["spacing_mm"] == spacing and r["ir_delay_ms"] == delay and r["offset_mm"] == offset)
                              for offset in (35, 65, 95)]
                    ax.plot((35, 65, 95), values, marker="o", color="C0" if spacing == 10 else "C1",
                            linestyle={0: "-", 32: "--", 80: ":"}[delay],
                            label=f"{spacing} mm gap / {delay} ms")
            ax.set(title=f"μ={mu:g}, correction scale {gain:g}",
                   xlabel="Sensor forward offset (mm)", ylabel="Median detrended lateral RMS (mm)", ylim=(0, 4.3))
    axes[0, 2].legend(fontsize=7)
    fig.savefig(output / "s2-optics-interaction.png", dpi=145)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("lab", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    s1, s2 = (args.study / stage for stage in ("s1", "s2"))
    video_path = args.lab / "analysis-20261201/opencv-v10/video_motion.csv"
    video = read_video(video_path)
    candidates, simulated, traces = screen(s1, video, args.output)
    chosen = list(dict.fromkeys([r["case"] for r in candidates[:4]] + ["baseline"]))
    overlay({k: m for k, m in video.items() if k != "corner"},
            {r["case"]: simulated[r["centered_straight_trace"]] for r in candidates if r["case"] in chosen},
            args.output)
    phase_plot(traces, {r["case"]: r["centered_straight_trace"] for r in candidates
                       if r["case"] in {"baseline", "fric-0.06-torque-0.8", "speed-torque-0.48-0.4"}},
               args.output)
    first, second = jsonl(s1 / "summary.jsonl"), jsonl(s2 / "summary.jsonl")
    s1_plot(first, args.output)
    s2_plot(second, args.output)
    optics_plot(second, args.output)
    report = {"lab_video_input": provenance(video_path, args.lab),
              "inputs": [provenance(p, args.study) for p in (s1 / "summary.jsonl", s1 / "traces.jsonl.gz",
                                                            s2 / "summary.jsonl", s2 / "kinematics.json")],
              "outcomes": {"s1": dict(Counter(r["outcome"] for r in first)),
                           "s2": dict(Counter(r["outcome"] for r in second))},
              "video": {k: {f: m[f] for f in ("speed_mm_s", "yaw_deg_s")} for k, m in video.items()},
              "measurements_missing": ["loaded joint trace", "synchronized gait phase", "tape-centerline relation",
                                       "foot slip", "surface coefficients", "independent loaded run"],
              "screen_counts": {key: sum(c[key] for c in candidates)
                                for key in ("tight_screen", "standard_screen", "wide_screen")},
              "candidates": candidates, "servo": servo_analysis(args.lab, args.output)}
    dump(args.output / "identification.json", report)
    print(report["outcomes"], report["screen_counts"])


if __name__ == "__main__":
    main()
