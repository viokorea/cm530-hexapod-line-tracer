"""Make a portable browser report from the generated field-study files."""
import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--screen", type=Path, required=True)
    parser.add_argument("--replay", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    data = json.loads(args.screen.read_text(encoding="utf-8"))
    replay = json.loads(args.replay.read_text(encoding="utf-8"))
    data.update(replay=replay["summary"], replay_runs=len(replay["runs"]),
                replay_commands=replay["commands"], replay_pivots=replay["pivots"])
    raw = json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    template = Path(__file__).with_name("field_dashboard.html").read_text(encoding="utf-8")
    if template.count("__FIELD_STUDY_DATA__") != 1:
        raise ValueError("dashboard template must contain a single insertion point")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(template.replace("__FIELD_STUDY_DATA__", raw), encoding="utf-8")


if __name__ == "__main__":
    main()
