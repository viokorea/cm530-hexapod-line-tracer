"""Archive completed robustness runs without constructing an environment or training."""

import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
from math import isclose
from pathlib import Path
from statistics import mean, median

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt
import numpy as np


ENVIRONMENTS = ("nominal", "slow-actuation", "low-grip-ir", "forced-loss", "combined", "speed-envelope")
LABELS = ("Nominal", "Slow servo", "Grip + IR", "Forced loss", "Combined", "Speed hypothesis")
OUTCOMES = ("finished", "timeout", "recovery_exhausted", "feedback_stop", "fallen", "no_direction", "corner_limit")
TRIAL_FIELDS = (
    "track", "seed", "mirrored", "outcome", "sim_seconds", "finish_seconds", "half_steps",
    "track_length_m", "max_progress_m", "mean_lateral_error_m", "mean_max_hip_error_ticks",
    "line_losses", "reacquisitions", "disturbance_applied", "recovery_after_disturbance_half_steps",
    "landed_above_10_tick_fraction", "landed_below_three_support_fraction",
    "feedback_stop_phase", "feedback_retries",
)


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_rows(path, rows):
    columns = list(dict.fromkeys(field for row in rows for field in row))
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def summarize(trials, limit):
    outcomes = Counter(row["outcome"] for row in trials)
    finishes = [row["finish_seconds"] for row in trials if row["outcome"] == "finished"]
    if any((row["finish_seconds"] is not None) != (row["outcome"] == "finished") for row in trials):
        raise ValueError("Outcome and finish time disagree")
    if outcomes.keys() - set(OUTCOMES):
        raise ValueError(f"Unrecognized outcomes: {outcomes}")
    return {
        "trials": len(trials),
        **{outcome: outcomes[outcome] for outcome in OUTCOMES},
        "median_finish_s": median(finishes) if finishes else None,
        "penalized_mean_s": (sum(finishes) + (len(trials) - len(finishes)) * limit) / len(trials),
        "progress_fraction": mean(min(1, max(0, row["max_progress_m"] / row["track_length_m"])) for row in trials),
        "tracking_violation_fraction": mean(row["landed_above_10_tick_fraction"] for row in trials),
        "low_support_fraction": mean(row["landed_below_three_support_fraction"] for row in trials),
        "forced_losses": sum(row["disturbance_applied"] for row in trials),
        "recoveries": sum(row["recovery_after_disturbance_half_steps"] is not None for row in trials),
    }


def selected_trial(row):
    return {field: row.get(field) for field in TRIAL_FIELDS}


def holdouts(root):
    data = []
    trials = []
    cases = None
    for path in sorted(root.glob("*/report.json")):
        report = read(path)
        run = path.parent.name
        if report["seconds"] != 90:
            raise ValueError(f"Incomparable time limit in {run}")
        gate = report.get("feedback_gate", False)
        variant = {
            "run": run,
            "controller": report["controller"],
            "cli_seed": report["seed"],
            "feedback_retries_allowed": report.get("max_feedback_retries", 2) if gate else None,
            "recovery_protected": report.get("guarded_recovery", False),
            "training_domain": report.get("training_domain", "train") if (path.parent / "policy.zip").exists() else None,
            "trained_in_run": (path.parent / "policy.zip").exists(),
            "checkpoint": (path.parent / "policy.zip").relative_to(root).as_posix() if (path.parent / "policy.zip").exists()
            else report["checkpoint"],
            "checkpoint_decisions": report["training_decisions"],
        }
        for scenario, group in report["results"].items():
            rows = group["trials"]
            if scenario not in ENVIRONMENTS or len(rows) != 12:
                raise ValueError(f"Unexpected holdout size or scenario in {run}/{scenario}")
            keys = {(row["track"], row["seed"], row["mirrored"]) for row in rows}
            if len(keys) != 12 or {row["seed"] for row in rows} != {310, 311}:
                raise ValueError(f"Unexpected trial identities in {run}/{scenario}")
            if cases is None:
                cases = keys
            if cases != keys:
                raise ValueError(f"Holdout starts differ in {run}/{scenario}")
            summary = summarize(rows, report["seconds"])
            given = group["summary"]
            for field in ("finished", "trials", "penalized_mean_s", "tracking_violation_fraction", "low_support_fraction"):
                if not isclose(summary[field], given[field], abs_tol=1e-9):
                    raise ValueError(f"Summary mismatch in {run}/{scenario}/{field}")
            data.append({**variant, "scenario": scenario, **summary})
            trials.extend({"run": run, "scenario": scenario, **selected_trial(row)} for row in rows)
    return data, trials


def gait_searches(root):
    data = []
    trials = []
    for path in sorted(root.glob("*/search.json")):
        report = read(path)
        selected = report["selected"]
        for split in ("development", "validation"):
            for index, candidate in enumerate(report[split]):
                tag = {"search": path.parent.name, "split": split, "candidate": index,
                       "baseline": index == 0, "selected": split == "validation" and candidate == selected}
                rows = candidate["trials"]
                if len(rows) != 6:
                    raise ValueError(f"Unexpected CMA evaluation size in {path.parent.name}/{split}/{index}")
                summary = summarize(rows, 90)
                if candidate["failures"] != summary["trials"] - summary["finished"]:
                    raise ValueError(f"CMA failure count mismatch in {path.parent.name}/{split}/{index}")
                data.append({**tag, "score": candidate["score"], **candidate["gait"], **summary})
                trials.extend({**tag, "scenario": row["scenario"], **selected_trial(row)} for row in rows)
    return data, trials


def holdout_plot(rows, output):
    runs = list(dict.fromkeys(row["run"] for row in rows))
    by_cell = {(row["run"], row["scenario"]): row for row in rows}
    figure, panels = plt.subplots(1, 2, figsize=(14, 0.34 * len(runs) + 2.1), layout="constrained")
    for panel, key, heading, scale, color in zip(
        panels, ("finished", "penalized_mean_s"), ("Finishes (out of 12)", "Mean including failed runs (s)"),
        ((0, 12), (0, 90)), ("YlGn", "YlOrRd")
    ):
        values = np.array([[by_cell.get((run, scenario), {}).get(key, np.nan)
                            for scenario in ENVIRONMENTS] for run in runs])
        palette = plt.get_cmap(color).copy()
        palette.set_bad("#ededed")
        image = panel.imshow(values, aspect="auto", vmin=scale[0], vmax=scale[1], cmap=palette)
        panel.set(title=heading, xticks=range(len(LABELS)), xticklabels=LABELS, yticks=range(len(runs)),
                  yticklabels=runs if key == "finished" else [])
        panel.tick_params(axis="x", labelrotation=20, labelsize=8)
        panel.tick_params(axis="y", labelsize=8)
        for y, x in np.ndindex(values.shape):
            amount = values[y, x]
            label = "-" if np.isnan(amount) else f"{amount:.0f}" if key == "finished" else f"{amount:.1f}"
            panel.text(x, y, label, va="center", ha="center", fontsize=8,
                       color="white" if amount > scale[1] * 0.75 else "#20252b")
        figure.colorbar(image, ax=panel, orientation="horizontal", shrink=0.6, pad=0.05)
    figure.suptitle("Lab-01 v10 robustness archive | All held-out runs | Missing cells were not run")
    figure.savefig(output, dpi=135)
    plt.close(figure)


def gait_plot(rows, output):
    figure, panels = plt.subplots(2, 2, figsize=(10, 6), layout="constrained", sharey=True)
    searches = list(dict.fromkeys(row["search"] for row in rows))
    for y, search in enumerate(searches):
        for x, split in enumerate(("development", "validation")):
            scores = [row for row in rows if row["search"] == search and row["split"] == split]
            ax = panels[y, x]
            ax.bar([row["candidate"] for row in scores], [row["finished"] for row in scores],
                   color=["#298654" if row["selected"] else "#ab6419" if row["baseline"] else "#5487ac" for row in scores])
            ax.set(title=f"{search} / {split}", xlabel="Candidate index", ylabel="Finishes (out of 6)",
                   xticks=[row["candidate"] for row in scores], ylim=(0, 6.5))
            ax.grid(axis="y", alpha=0.2)
    figure.suptitle("CMA-ES archived search trials | Orange: baseline | Green: selected validation candidate")
    figure.savefig(output, dpi=140)
    plt.close(figure)


def speed_plot(rows, output):
    figure, axis = plt.subplots(figsize=(7.8, 4.5), layout="constrained")
    axis.axhspan(13.7, 31.6, color="#d3e7ed", alpha=0.7, label="v16 video estimates (closed loop)")
    for rate in sorted({row["target_rate_multiplier"] for row in rows}):
        samples = sorted((row for row in rows if row["target_rate_multiplier"] == rate),
                         key=lambda row: row["friction"])
        axis.plot([row["friction"] for row in samples], [row["speed_mm_s"] for row in samples],
                  marker="o", label=f"Open loop, target-rate multiplier {rate:g}")
    axis.set(title="Archived v10 speed sensitivity", xlabel="Simulated contact friction coefficient",
             ylabel="Median planar speed (mm/s)")
    axis.grid(alpha=0.25)
    axis.legend(fontsize=8)
    figure.savefig(output, dpi=145)
    plt.close(figure)


def reproduction_commands(raw):
    model = "ARCHIVE/inputs/cm530-v10.xml"
    commands = {}
    for path in sorted(raw.glob("*/report.json")):
        run = path.parent.name
        report = read(path)
        controller = report["controller"]
        command = ["python", "sim/robust_study.py", controller, "--model", model,
                   "--output", f"NEW_OUTPUT/{run}", "--seed", str(report["seed"]),
                   "--seconds", str(report["seconds"]), "--scenarios", *report["results"]]
        if (path.parent / "policy.zip").exists():
            command += ["--steps", str(report["training_decisions"]),
                        "--training-domain", report.get("training_domain", "train")]
        elif report["checkpoint"]:
            reference = report["checkpoint"].replace(chr(92), "/")
            if "cad-v10-seed43" in reference:
                checkpoint = "ARCHIVE/inputs/e4-v10-seed43.zip"
            else:
                checkpoint = "ARCHIVE/raw/" + reference.split("robust-offline/", 1)[1]
            command += ["--checkpoint", checkpoint]
        if controller == "e2":
            command += ["--gait-report", "ARCHIVE/inputs/e2-prior-optimization.json"]
        if run.startswith("cma-"):
            search = "cma-feedback-search" if run in ("cma-feedback-selected", "cma-adaptive") else "cma-search"
            command += ["--gait", f"ARCHIVE/raw/{search}/gait.json"]
        if report.get("guarded_recovery"):
            command.append("--guarded-recovery")
        if report.get("feedback_gate"):
            command += ["--feedback-gate", "--max-feedback-retries", str(report.get("max_feedback_retries", 2))]
        commands[run] = command
    for path in sorted(raw.glob("*/search.json")):
        run = path.parent.name
        report = read(path)
        command = ["python", "sim/robust_gait_search.py", "--model", model,
                   "--output", f"NEW_OUTPUT/{run}", "--generations", "2", "--workers", "3"]
        if report.get("feedback_gate", run == "cma-feedback-search"):
            command.append("--feedback-gate")
        commands[run] = command
    return commands


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    runs, trials = holdouts(args.raw)
    candidates, search_trials = gait_searches(args.raw)
    if not runs or not candidates:
        raise ValueError("An archive requires both holdout and search reports")
    for name, rows in (("holdout-summary", runs), ("holdout-trials", trials),
                       ("cma-candidates", candidates), ("cma-trials", search_trials)):
        write_rows(args.output / f"{name}.csv", rows)
    sensitivity = read(args.raw / "speed-sensitivity.json")
    write_rows(args.output / "speed-sensitivity.csv", sensitivity)
    speed_plot(sensitivity, args.output / "speed-sensitivity.png")
    probe = read(args.raw / "walk-probe.json")
    write_rows(args.output / "open-loop-probes.csv",
               [{"scenario": scenario, **sample} for scenario, samples in probe.items() for sample in samples])
    holdout_plot(runs, args.output / "holdout-comparison.png")
    gait_plot(candidates, args.output / "cma-comparison.png")
    files = [path for path in sorted(args.raw.rglob("*")) if path.is_file()]
    archive = {path.relative_to(args.raw).as_posix():
               {"sha256": sha256(path.read_bytes()).hexdigest(), "bytes": path.stat().st_size} for path in files}
    inventory = {"holdout_reports": len({r["run"] for r in runs}), "holdout_scenario_rows": len(runs),
                 "holdout_trials": len(trials), "holdout_outcomes": dict(Counter(r["outcome"] for r in trials)),
                 "cma_candidates": len(candidates), "cma_trials": len(search_trials),
                 "cma_outcomes": dict(Counter(r["outcome"] for r in search_trials)), "files": archive}
    (args.output / "inventory.json").write_text(json.dumps(inventory, indent=2) + "\n", encoding="utf-8")
    commands = reproduction_commands(args.raw)
    (args.output / "reproduce.json").write_text(json.dumps(commands, indent=2) + "\n", encoding="utf-8")
    print({key: value for key, value in inventory.items() if key != "files"})


if __name__ == "__main__":
    main()
