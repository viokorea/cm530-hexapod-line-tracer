"""Export candidate lap telemetry and summarize turns, IR ranges and stops."""

from argparse import ArgumentParser
from collections import Counter
from csv import DictWriter
import json
from pathlib import Path
import re
from statistics import median

from analyze_ir_diagnostic import ACTIVE, BLACK, PAIR, WHITE


ADC = re.compile(r"TRACK ADC I/IV=" + PAIR + r" dark% I/IV=" + PAIR + r"(.*)")
STRIDE = re.compile(r"stride L/R=" + PAIR)
CANDIDATE = re.compile(r"^Lap candidate (\S+)")
LAP_RESULT = re.compile(r"^Lap:\s*(\d+(?:\.\d+)?)\s+(finished|lost|stopped|timeout)\b", re.M)
FIELDS = ("file", "candidate", "run", "decision", "line", "adc_I", "adc_IV", "dark_I", "dark_IV",
          "command", "reacquired", "left_ticks", "right_ticks")


def parse(text, file, lap_result=""):
    candidate = file.parent.name
    active = pending_white = pending_black = None
    settings = None
    runs = []
    for number, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        if match := CANDIDATE.match(line):
            candidate = match[1]
        elif match := ACTIVE.search(line):
            active = [int(v) for v in match.groups()]
            pending_white = pending_black = None
        elif match := WHITE.match(line):
            pending_white = [int(v) for v in match.groups()]
            pending_black = None
        elif match := BLACK.match(line):
            pending_black = [int(v) for v in match.groups()]
        elif "IR calibration applied" in line and pending_white and pending_black:
            active = pending_white + pending_black
        elif " follow stride " in line:
            settings = line
        elif "Line demo started" in line:
            runs.append({"candidate": candidate, "settings": settings, "calibration_I_IV_white_black": active,
                         "rows": [], "faults": [], "retries": [], "terminated": False})
        elif runs and not runs[-1]["terminated"]:
            run = runs[-1]
            if "Line demo stopped" in line:
                run["terminated"] = True
            elif match := ADC.search(line):
                adc_i, adc_iv, dark_i, dark_iv = map(int, match.groups()[:4])
                suffix = match[5]
                command = "follow"
                if "CORNER:" in suffix:
                    command = ("corner_left" if "LEFT" in suffix else "corner_right" if "RIGHT" in suffix
                               else "corner_limit")
                elif "LOST:" in suffix:
                    command = "lost"
                elif not STRIDE.search(suffix):
                    command = "unknown"
                stride = STRIDE.search(suffix)
                run["rows"].append(dict(zip(FIELDS, (
                    str(file), candidate, len(runs), len(run["rows"]) + 1, number, adc_i, adc_iv, dark_i, dark_iv,
                    command, "REACQUIRED" in suffix, int(stride[1]) if stride else None,
                    int(stride[2]) if stride else None))))
            elif "FAST gait lag" in line or "Motion stopped" in line or "Motion canceled" in line:
                run["faults"].append({"line": number, "message": line})
            elif "retry passed" in line or "land resend" in line:
                run["retries"].append({"line": number, "message": line})
    # The capture records one manual lap result on exit. Keep it at file level for multi-run logs.
    match = LAP_RESULT.search(lap_result)
    result = {"seconds": float(match[1]), "outcome": match[2]} if match else None
    return runs, result


def summarize(run):
    rows = run["rows"]
    commands = Counter(row["command"] for row in rows)
    pivots = []
    for row in rows:
        direction = row["command"]
        if direction in ("corner_left", "corner_right"):
            decision = row["decision"]
            if pivots and pivots[-1]["direction"] == direction and pivots[-1]["end_decision"] == decision - 1:
                pivots[-1]["end_decision"] = decision
            else:
                pivots.append({"direction": direction, "start_decision": decision, "end_decision": decision})
    ir = {}
    for command in commands:
        selected = [r for r in rows if r["command"] == command]
        ir[command] = {key: [min(r[key] for r in selected), median(r[key] for r in selected),
                             max(r[key] for r in selected)] for key in ("adc_I", "adc_IV", "dark_I", "dark_IV")}
    return {**{key: value for key, value in run.items() if key != "rows"}, "decisions": len(rows),
            "commands": dict(commands), "pivot_bursts": pivots,
            "reacquired": sum(row["reacquired"] for row in rows),
            "both_light_below_13": sum(max(r["dark_I"], r["dark_IV"]) < 13 for r in rows),
            "both_dark_at_least_70": sum(min(r["dark_I"], r["dark_IV"]) >= 70 for r in rows),
            "adc_dark_min_median_max": ir}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path, nargs="+", help="Console logs or folders containing console.log")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    files = sorted({file.resolve() for path in args.inputs
                    for file in (path.rglob("console.log") if path.is_dir() else [path])})
    if not files:
        parser.error("No console.log files found")
    args.output.mkdir(parents=True, exist_ok=True)
    report = {}
    with (args.output / "decisions.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = DictWriter(stream, FIELDS)
        writer.writeheader()
        for file in files:
            result_file = file.with_name("result.txt")
            runs, lap = parse(file.read_text(errors="replace"), file,
                              result_file.read_text(errors="replace") if result_file.is_file() else "")
            summaries = [summarize(run) for run in runs]
            report[str(file)] = {"recorded_lap": lap, "runs": summaries}
            for run in runs:
                writer.writerows(run["rows"])
            print(f"{file.parent.name}: {len(runs)} runs, {sum(s['decisions'] for s in summaries)} decisions")
    (args.output / "summary.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
