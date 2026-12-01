"""Compare matched Lab-02 OFF/ON runs or score frozen candidates on independent runs."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read_reports(directories):
    reports = [json.loads((path / "report.json").read_text(encoding="utf-8")) for path in directories]
    ids = [report.get("run_id") for report in reports]
    if any(not key for key in ids) or len(set(ids)) != len(ids):
        raise ValueError("use distinct real run IDs; sections of one run are not independent")
    return reports


def score(reports, config):
    requested_roles = set(config["roles"])
    if not requested_roles or not requested_roles <= {"calibration", "development", "validation"}:
        raise ValueError("pre-register calibration, development, or validation role")
    if "validation" in requested_roles and len(requested_roles) > 1:
        raise ValueError("reserve validation reports for separate scoring of frozen candidates")
    if any(r.get("role") not in requested_roles for r in reports):
        raise ValueError("report role differs from the registered split")
    scales = config["measurement_scales"]
    if (not scales or not set(scales) <= {"xy_rms_m", "yaw_rms_deg"} or
            any(not np.isfinite(v) or v <= 0 for v in scales.values())):
        raise ValueError("register positive reference scales for observed body XY and/or yaw")
    if "xy_rms_m" not in scales or "yaw_rms_deg" not in scales:
        raise ValueError("candidate screening requires both observed body XY and yaw")
    names = set.intersection(*(set(r.get("command_replay", {})) for r in reports))
    if not names:
        raise ValueError("no shared free-replay candidates across the registered runs")
    outcomes = {}
    for name in sorted(names):
        contributions = {}
        for r in reports:
            result = r["command_replay"][name]
            if not result.get("matched_body_frames") or any(result.get(key) is None for key in scales):
                continue
            z = np.array([result[key] / uncertainty for key, uncertainty in scales.items()])
            # Balanced per-run robust score. Aux derivations do not double count body XY/yaw.
            contributions[r["run_id"]] = float(np.mean(np.sqrt(1+z*z)-1))
        outcomes[name] = {"per_run_score": contributions, "expected_runs": len(reports),
                          "score": float(np.mean(list(contributions.values()))) if len(contributions) == len(reports) else None}
    return outcomes


def paired(off, on, output):
    if off["condition"] != "fixed" or on["condition"] != "follow":
        raise ValueError("compare one fixed straight run with one follow run")
    sources = (off, on)
    labels = [r["run_id"] for r in sources]
    metrics = {"weaving_rms_mm": [r.get("body_frame_weaving_mm", {}).get("detrended_rms") for r in sources],
               "A_dy_mm": [r.get("halfstep_ab", {}).get("0", {}).get("body_dy_m") for r in sources],
               "B_dy_mm": [r.get("halfstep_ab", {}).get("1", {}).get("body_dy_m") for r in sources]}
    for key in ("A_dy_mm", "B_dy_mm"):
        metrics[key] = [1000*x if x is not None else None for x in metrics[key]]
    fig, ax = plt.subplots(figsize=(7, 4), layout="constrained")
    for i, (key, values) in enumerate(metrics.items()):
        for j, value in enumerate(values):
            if value is not None:
                ax.bar(i+j*.32, value, width=.28, color=f"C{j}", label=labels[j] if i == 0 else None)
    ax.set_xticks(np.arange(len(metrics))+.16, list(metrics))
    ax.set_ylabel("Millimetres")
    handles, labels_present = ax.get_legend_handles_labels()
    if handles:
        ax.legend(handles, labels_present)
    fig.savefig(output / "off-on.png", dpi=130)
    plt.close(fig)
    return {"runs": labels, "off_on": metrics, "on_minus_off": {
        key: values[1]-values[0] if None not in values else None for key, values in metrics.items()},
        "matched_conditions": "operator must verify same surface, voltage, starting pose and logging detail"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reports", nargs="+", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--objective", type=Path, help="preregistered roles and measurement_scales for frozen model scoring")
    args = parser.parse_args()
    try:
        reports = read_reports(args.reports)
        if not args.objective and len(reports) != 2:
            raise ValueError("provide two reports for a paired contrast or register an --objective")
        args.output.mkdir(parents=True, exist_ok=False)
        if args.objective:
            config = json.loads(args.objective.read_text(encoding="utf-8"))
            result = {"objective": config, "frozen_candidate_scores": score(reports, config),
                      "scope": "observed body XY/yaw compatibility; no parameter optimization or validation claim"}
        else:
            result = paired(*reports, args.output)
        (args.output / "comparison.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    except (ValueError, KeyError, OSError) as error:
        parser.exit(2, f"Lab-02: {error}\n")


if __name__ == "__main__":
    main()
