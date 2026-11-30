"""Display and export body-relative encoder poses from the read-only lab monitor."""

import argparse
import csv
from collections import defaultdict
from contextlib import nullcontext
import math
from pathlib import Path
import sys
import time

import mujoco
import yaml

from lab_collect import JOINTS


MODEL = Path(__file__).with_name("cm530_hexapod.xml")
RAD_PER_TICK = math.radians(300) / 1023
STALE_NS = 400_000_000


def initial_calibration():
    return [dict(joint_id=id, leg=name.split("_")[0], role=name.split("_")[1], mjcf_joint=name,
                 sign=None, neutral_ticks=None, q_ref_rad=None, cw_limit_ticks=None, ccw_limit_ticks=None,
                 observed_min_ticks=None, observed_max_ticks=None, proposed_soft_min_ticks=None,
                 proposed_soft_max_ticks=None, approved=False, notes="", firmware_commit=None)
            for id, name in JOINTS.items()]


def calibration(path):
    entries = yaml.safe_load(path.read_text(encoding="utf-8"))["joints"] if path else initial_calibration()
    if len(entries) != len(JOINTS) or {item["joint_id"] for item in entries} != set(JOINTS):
        raise ValueError("calibration must contain the 12 known joint IDs exactly once")
    for item in entries:
        if item["mjcf_joint"] != JOINTS[item["joint_id"]] or item.get("sign") not in (None, -1, 1):
            raise ValueError(f"invalid model mapping for servo {item['joint_id']}")
        if item.get("neutral_ticks") is not None and not 0 <= item["neutral_ticks"] <= 1023:
            raise ValueError("neutral position must be 0–1023 ticks")
        if item.get("q_ref_rad") is not None and not math.isfinite(item["q_ref_rad"]):
            raise ValueError("reference angle must be finite")
    return {item["joint_id"]: item for item in entries}


def angle(entry, ticks):
    mapping = entry.get("sign"), entry.get("neutral_ticks"), entry.get("q_ref_rad")
    if ticks is None or None in mapping:
        return None
    sign, neutral, reference = mapping
    return reference + sign * (ticks - neutral) * RAD_PER_TICK


def tick_sample(row):
    ticks = int(row["present_ticks"]) if row.get("valid") == "1" and row.get("present_ticks") else None
    return ticks if ticks is not None and 0 <= ticks <= 1023 else None


class PoseState:
    def __init__(self, model, entries):
        self.model = model
        self.data = mujoco.MjData(model)
        self.entries = entries
        self.addresses = {id: int(model.joint(item["mjcf_joint"]).qposadr[0]) for id, item in entries.items()}
        self.latest = {}
        self.observed = {}
        self.boot = None

    def update(self, row):
        joint = int(row["joint_id"])
        if joint not in self.entries:
            return
        if self.boot != row["boot_index"]:
            self.latest.clear()
            self.boot = row["boot_index"]
        ticks = tick_sample(row)
        self.latest[joint] = row
        if ticks is not None:
            low, high = self.observed.get(joint, (ticks, ticks))
            self.observed[joint] = min(low, ticks), max(high, ticks)

    def project(self, now):
        for id, row in self.latest.items():
            if now - int(row["host_monotonic_ns"]) > STALE_NS:
                continue
            radians = angle(self.entries[id], tick_sample(row))
            if radians is not None:
                self.data.qpos[self.addresses[id]] = radians
        mujoco.mj_forward(self.model, self.data)

    def table(self, now):
        lines = ["Body-relative only | base position and attitude unknown | stale poses are held, not estimated",
                 " ID Joint       Ticks    Deg  Neutral tick/deg  Torque   Limits     Observed    Soft limits  Age ms   Status"]
        for id, entry in self.entries.items():
            row = self.latest.get(id)
            ticks = tick_sample(row) if row else None
            radians = angle(entry, ticks)
            age = max(0, (now - int(row["host_monotonic_ns"])) / 1e6) if row else None
            status = "missing" if row is None else "stale" if age > STALE_NS / 1e6 else "invalid" if ticks is None else "valid"
            if status == "valid" and radians is None:
                status = "unmapped"
            cw, ccw = (entry.get(k) for k in ("cw_limit_ticks", "ccw_limit_ticks"))
            outside = ticks is not None and cw is not None and ccw is not None and not cw <= ticks <= ccw
            soft = (entry.get("proposed_soft_min_ticks"), entry.get("proposed_soft_max_ticks"))
            outside |= bool(ticks is not None and entry.get("approved") and None not in soft and not soft[0] <= ticks <= soft[1])
            limit = f"{cw}..{ccw}" if None not in (cw, ccw) else "-"
            observed = "..".join(map(str, self.observed[id])) if id in self.observed else "-"
            soft_label = "..".join(map(str, soft)) if None not in soft else "-"
            deg = f"{math.degrees(radians):.1f}" if status == "valid" else "-"
            neutral_tick = entry.get("neutral_ticks")
            reference = entry.get("q_ref_rad")
            neutral = f"{neutral_tick if neutral_tick is not None else '-'}/" + (
                f"{math.degrees(reference):.1f}" if reference is not None else "-")
            torque = row["torque_enabled"] if row and row["torque_enabled"] else "-"
            age_label = f"{age:.0f}" if age is not None else "-"
            lines.append(f"{id:3} {JOINTS[id]:10} {str(ticks if ticks is not None else '-'):>5} {deg:>6} "
                         f"{neutral:16} {torque:^7} {limit:10} {observed:11} {soft_label:12} {age_label:>6}  {status}{' OUTSIDE' if outside else ''}")
        return "\n".join(lines)


def limits(path, entries):
    if not path.is_file():
        return
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if row.get("valid") != "1" or not row.get("ccw_limit_ticks"):
                continue
            entry = entries.get(int(row["joint_id"]))
            if entry is not None:
                entry.update(cw_limit_ticks=int(row["cw_limit_ticks"]), ccw_limit_ticks=int(row["ccw_limit_ticks"]))


def frames_for_capture(rows):
    snapshots = defaultdict(dict)
    recent = None
    for row in rows:
        key = tuple(row[field] for field in ("boot_index", "monitor_index", "snapshot_id"))
        joint = int(row["joint_id"])
        if joint in JOINTS and tick_sample(row) is not None:
            snapshots[key][joint] = row
        recent = key
    if recent is None or set(snapshots[recent]) != set(JOINTS):
        raise ValueError("the latest snapshot is incomplete; collect another read-only snapshot")
    return snapshots[recent]


def capture_pose(rows, output, name, notes):
    current = frames_for_capture(rows)
    if output.exists():
        with output.open(newline="", encoding="utf-8") as stream:
            if any(item["pose_name"] == name for item in csv.DictReader(stream)):
                raise ValueError(f"pose name already recorded: {name}")
    output.parent.mkdir(parents=True, exist_ok=True)
    header = not output.exists()
    with output.open("a", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        if header:
            writer.writerow(("pose_name", "joint_id", "time_ms", "present_ticks", "notes"))
        for id, row in current.items():
            writer.writerow((name, id, row["time_ms"], tick_sample(row), notes))


def follow_stream(path, state, viewer):
    with path.open(newline="", encoding="utf-8") as stream:
        header = next(csv.reader([stream.readline()]))
        printed = 0
        while viewer.is_running():
            while True:
                offset = stream.tell()
                line = stream.readline()
                if not line.endswith("\n"):
                    stream.seek(offset)
                    break
                row = next(csv.reader([line]))
                if len(row) == len(header):
                    state.update(dict(zip(header, row)))
            now = time.monotonic_ns()
            if now - printed > 500_000_000:
                printed = now
                limits(path.with_name("joint_limits.csv"), state.entries)
                print(("\033[H\033[J" if sys.stdout.isatty() else "") + state.table(now), flush=True)
            with viewer.lock():
                state.project(now)
            viewer.sync()
            time.sleep(0.035)


def show_offline(rows, state, viewer):
    if not rows:
        return
    origin = int(rows[0]["host_monotonic_ns"])
    started = time.monotonic_ns()
    for row in rows:
        stamp = int(row["host_monotonic_ns"])
        if viewer:
            if not viewer.is_running():
                break
            time.sleep(min(1, max(0, (started + stamp - origin - time.monotonic_ns()) / 1e9)))
        state.update(row)
        with viewer.lock() if viewer else nullcontext():
            state.project(stamp)
        if viewer:
            viewer.sync()
    if state.latest:
        print(state.table(max(int(row["host_monotonic_ns"]) for row in state.latest.values())))
    while viewer and viewer.is_running():
        viewer.sync()
        time.sleep(.05)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stream", type=Path, help="Collector's pose_stream.csv")
    parser.add_argument("--calibration", type=Path)
    parser.add_argument("--follow", action="store_true", help="Follow a live collector without opening its serial port")
    parser.add_argument("--view", action="store_true", help="Open MuJoCo's interactive body-relative viewer")
    parser.add_argument("--camera", choices=("orbit", "top", "side", "front"), default="orbit")
    parser.add_argument("--capture-name")
    parser.add_argument("--set-neutral", action="store_true", help="Use a captured reference as measured neutral ticks")
    parser.add_argument("--notes", default="")
    parser.add_argument("--export-calibration", type=Path)
    parser.add_argument("--firmware-commit")
    args = parser.parse_args()
    if args.follow and (not args.view or args.capture_name or args.export_calibration):
        parser.error("--follow requires --view; run capture/export separately")
    if args.set_neutral and (not args.capture_name or not args.export_calibration):
        parser.error("--set-neutral requires --capture-name and --export-calibration")
    entries = calibration(args.calibration)
    limits(args.stream.with_name("joint_limits.csv"), entries)
    state = PoseState(mujoco.MjModel.from_xml_path(str(MODEL)), entries)
    if args.view:
        from mujoco.viewer import launch_passive
        window = launch_passive(state.model, state.data)
    else:
        window = nullcontext()
    with window as viewer:
        if viewer:
            with viewer.lock():
                viewer.cam.azimuth, viewer.cam.elevation = {"orbit": (135, -30), "top": (90, -89.5),
                                                           "side": (90, 0), "front": (0, 0)}[args.camera]
        if args.follow:
            follow_stream(args.stream, state, viewer)
            return
        with args.stream.open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        if not rows:
            parser.error("pose_stream.csv has no snapshots")
        if args.capture_name:
            capture_pose(rows, args.stream.with_name("reference_poses.csv"), args.capture_name, args.notes)
        if args.set_neutral:
            for id, row in frames_for_capture(rows).items():
                entries[id]["neutral_ticks"] = tick_sample(row)
        show_offline(rows, state, viewer)
    if args.export_calibration:
        for id, entry in entries.items():
            if id in state.observed:
                observed = [entry.get("observed_min_ticks"), entry.get("observed_max_ticks")]
                values = [*state.observed[id], *(v for v in observed if v is not None)]
                entry.update(observed_min_ticks=min(values), observed_max_ticks=max(values))
            if args.firmware_commit:
                entry["firmware_commit"] = args.firmware_commit
        for entry in entries.values():
            if not entry.get("approved"):
                entry.update(proposed_soft_min_ticks=None, proposed_soft_max_ticks=None)
        args.export_calibration.write_text(yaml.safe_dump({"joints": list(entries.values())}, sort_keys=False), encoding="utf-8")


if __name__ == "__main__":
    main()
