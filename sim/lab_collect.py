"""Collect CM-530 serial bytes and decode lab-cal protocol 1 into per-run CSVs."""

import argparse
import csv
from datetime import datetime, timezone
from importlib.util import find_spec
import json
from pathlib import Path
import re
import subprocess
import threading
import time


BAUD = 57600
JOINTS = {16: "LF_hip", 6: "LF_knee", 12: "LM_hip", 1: "LM_knee", 5: "LR_hip", 9: "LR_knee",
          4: "RR_hip", 14: "RR_knee", 11: "RM_hip", 10: "RM_knee", 2: "RF_hip", 3: "RF_knee"}
PREFIX = ("time_ms", "seq", "boot_index", "host_monotonic_ns")
RECORDS = {
    "D": ("ax_diagnostics", ("joint_id", "present_ticks", "present_speed_raw", "present_load_raw",
                             "voltage_decivolt", "read_duration_ms")),
    "Q": ("gate_events", ("halfstep", "phase", "attempt", "joint_id", "error_ticks", "within_tolerance")),
    "O": ("buffer_events", ("rows_used", "rows_dropped", "capacity")),
    "E": ("motion_faults", ("halfstep", "phase", "reason")),
    "U": ("ir_raw", ("left_adc", "right_adc")),
    "I": ("ir", ("left_adc", "right_adc")),
    "S": ("servo_response", ("joint_id", "goal_ticks", "present_ticks", "speed", "valid")),
    "C": ("commands", ("halfstep", "phase", "joint_id", "goal_ticks", "speed")),
    "J": ("joint_feedback", ("halfstep", "phase", "joint_id", "present_ticks", "valid")),
    "P": ("phase_events", ("halfstep", "phase", "event", "fsm_state")),
    "Y": ("sync_events", ("event_id", "led_state")),
    "A": ("actions", ("halfstep", "left_ticks", "right_ticks")),
    "R": ("job_events", ("job", "result")),
    "L": ("joint_limits", ("joint_id", "cw_limit_ticks", "ccw_limit_ticks", "valid")),
    "M": ("pose_stream", ("snapshot_id", "joint_id", "present_ticks", "torque_enabled", "valid", "error")),
    "T": ("torque_events", ("joint_id", "torque_enabled", "present_ticks")),
}
EXTRAS = {"I": ("sample_index", "sensor", "offset_mm", "height_mm", "surface"),
          "S": ("joint", "goal_sent_ms"), "M": ("run_id", "monitor_index", "goal_ticks")}
JOBS = ("idle", "ir", "servo", "gait", "track", "home", "sync", "monitor", "teach", "video_wait")
RESULTS = ("start", "done", "abort", "fault", "limit", "bad_command")
NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}\Z")


def source_commit():
    root = Path(__file__).resolve().parent.parent
    try:
        if (root / ".git").exists():
            commit = subprocess.run(["git", "-C", str(root), "rev-parse", "HEAD"],
                                    capture_output=True, text=True, check=False).stdout.strip()
        else:
            commit = (root / "SOURCE_COMMIT.txt").read_text(encoding="ascii").strip()
        return commit if re.fullmatch(r"[a-f0-9]{40}", commit) else None
    except OSError:
        return None


def write_metadata(path, metadata):
    staging = path.with_suffix(".tmp")
    staging.write_text(json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    staging.replace(path)


class Capture:
    def __init__(self, directory, metadata, *, display=False):
        self.directory = directory
        self.metadata = metadata
        self.display = display
        self.streams = []
        self.files = {}
        self.raw = (directory / "serial_raw.log").open("wb")
        self.csv = {kind: self.writer(name, PREFIX + fields + EXTRAS.get(kind, ()))
                    for kind, (name, fields) in RECORDS.items()}
        self.host = self.writer("host_events", ("host_monotonic_ns", "kind", "text"))
        self.legacy = self.writer("legacy_ir", ("host_monotonic_ns", "sample", "position", "motion", "phase", "ir_I", "ir_IV"))
        self.host_ir = self.writer("host_ir", ("host_monotonic_ns", "sample_index", "left_adc", "right_adc",
                                               "sensor", "offset_mm", "height_mm", "surface"))
        self.quiet_ir = False
        self.stats = dict(packets=0, missing_packets=0, malformed_packets=0, duplicate_or_out_of_order=0,
                          resets=0, initial_seq=None, serial_bytes=0, buffered_tail_bytes=0, host_ir_samples=0)
        self.last = None
        self.boot = 0
        self.seen_boot_marker = False
        self.ir_index = 0
        self.goals = {}
        self.job_start_ms = None
        self.job_bytes = 0
        self.jobs = []
        self.monitor_index = 0
        write_metadata(directory / "metadata.yaml", metadata)

    def writer(self, name, header):
        stream = (self.directory / f"{name}.csv").open("w", encoding="utf-8", newline="")
        self.streams.append(stream)
        self.files[name] = stream
        writer = csv.writer(stream)
        writer.writerow(header)
        stream.flush()
        return writer

    def handle(self, raw, stamp):
        self.raw.write(raw)
        self.stats["serial_bytes"] += len(raw)
        if not raw.endswith(b"\n"):
            self.stats["buffered_tail_bytes"] += len(raw)
            return
        if not raw.startswith(b"@L,"):
            if raw.strip() == b"CM530 LAB02 BOOT":
                if self.last is not None or self.seen_boot_marker:
                    self.new_boot()
                self.seen_boot_marker = True
            text = raw.decode("utf-8", errors="replace").strip()
            ir = re.fullmatch(r"IR I=(\d+) IV=(\d+)", text)
            if ir:
                self.stats["host_ir_samples"] += 1
                self.host_ir.writerow((stamp, self.stats["host_ir_samples"], ir[2], ir[1], self.metadata.get("sensor"),
                                       self.metadata.get("offset_mm"), self.metadata.get("height_mm"), self.metadata.get("surface")))
                if self.display and not self.quiet_ir:
                    print(text, flush=True)
            elif re.fullmatch(r"\d+,[a-z_]+,[a-z_]+,[a-z_]+,\d+,\d+", text):
                self.legacy.writerow((stamp, *text.split(",")))
            elif self.display and text:
                print(text, flush=True)
            return
        try:
            _, seq_text, time_text, kind, *values = raw.decode("ascii").strip().split(",")
            seq, mcu = int(seq_text), int(time_text)
            fields = [int(value) for value in values]
            if (kind not in self.csv or len(fields) != len(RECORDS[kind][1]) or
                    not 0 <= seq <= 0xFFFFFFFF or not 0 <= mcu <= 0xFFFFFFFF):
                raise ValueError("bad frame")
            if kind == "R" and (not 0 <= fields[0] < len(JOBS) or not 0 <= fields[1] < len(RESULTS)):
                raise ValueError("bad job status")
            if (kind in ("C", "J") and fields[2] not in JOINTS) or (kind == "S" and fields[0] not in JOINTS):
                raise ValueError("unknown joint ID")
            if (kind == "D" and fields[0] not in JOINTS) or (kind == "Q" and fields[3] not in JOINTS):
                raise ValueError("unknown diagnostic joint ID")
            if (kind in ("L", "T") and fields[0] not in JOINTS) or (kind == "M" and fields[1] not in JOINTS):
                raise ValueError("unknown monitor joint ID")
        except (ValueError, UnicodeDecodeError):
            self.stats["malformed_packets"] += 1
            return
        if self.last is None:
            self.stats["initial_seq"] = seq
        else:
            previous_seq, previous_time = self.last
            gap = (seq - previous_seq) & 0xFFFFFFFF
            if seq == 0 and previous_time - mcu > 200 and gap >= 0x80000000:
                self.new_boot()
            elif not 0 < gap < 0x80000000:
                self.stats["duplicate_or_out_of_order"] += 1
                return
            else:
                self.stats["missing_packets"] += gap - 1
        self.last = seq, mcu
        self.stats["packets"] += 1
        self.job_bytes += len(raw)
        extras = ()
        if kind == "R":
            job, result = JOBS[fields[0]], RESULTS[fields[1]]
            if result == "start":
                self.job_start_ms = mcu
                self.job_bytes = len(raw)
                self.ir_index = 0
                self.goals.clear()
                if job == "monitor":
                    self.monitor_index += 1
            elif self.job_start_ms is not None:
                duration = (mcu - self.job_start_ms) & 0xFFFFFFFF
                self.jobs.append(dict(job=job, result=result, duration_ms=duration, telemetry_bytes=self.job_bytes,
                                      minimum_uart_wire_ms=round(self.job_bytes * 10_000 / BAUD, 2)))
                self.job_start_ms = None
            if self.display:
                print(f"[MCU {mcu} ms] {job} {result}", flush=True)
        elif kind == "I":
            self.ir_index += 1
            extras = (self.ir_index, self.metadata.get("sensor"), self.metadata.get("offset_mm"), self.metadata.get("height_mm"),
                      self.metadata.get("surface"))
        elif kind == "C":
            self.goals[fields[2], fields[3]] = mcu
        elif kind == "S":
            joint, goal, present, speed, valid = fields
            fields[2] = present if valid else ""
            extras = (JOINTS[joint], self.goals.get((joint, goal)))
        elif kind == "D":
            fields[1:5] = [value if value >= 0 else "" for value in fields[1:5]]
        elif kind == "Q" and fields[-1] == -1:
            fields[-2] = ""
        elif kind == "U":
            fields = [value if value >= 0 else "" for value in fields]
        elif kind == "J" and not fields[-1]:
            fields[-2] = ""
        elif kind == "L" and not fields[-1]:
            fields[1:3] = "", ""
        elif kind == "M":
            fields[2] = fields[2] if fields[4] else ""
            fields[3] = fields[3] if fields[3] in (0, 1) else ""
            extras = (self.metadata.get("run_id"), self.monitor_index, "")
        self.csv[kind].writerow((mcu, seq, self.boot, stamp, *fields, *extras))
        if kind in ("L", "M", "R", "T", "Y"):
            self.files[RECORDS[kind][0]].flush()
        if kind == "R":
            self.raw.flush()
            if fields[1] != 0:
                for stream in self.streams:
                    stream.flush()

    def new_boot(self):
        self.boot += 1
        self.stats["resets"] += 1
        self.last = None
        self.goals.clear()
        self.job_start_ms = None

    def close(self):
        self.raw.close()
        for stream in self.streams:
            stream.close()
        self.metadata.update(ended_utc=datetime.now(timezone.utc).isoformat(), serial=self.stats, jobs=self.jobs,
                             incomplete_job=self.job_start_ms is not None)
        write_metadata(self.directory / "metadata.yaml", self.metadata)


def encode_command(text, profile):
    if text == "home":
        text = "o"
    if (text in ("m", "I") and profile in ("lab-cal", "lab-readonly", "lab02")) or (
            text in ("v", "R", "K") and profile in ("lab-cal", "lab02")):
        return text.encode("ascii")
    if text in ("?", "q", "i", "p") or (text == "o" and profile != "lab-readonly") or (
            profile in ("v16", "e2-cma") and text in ("g", "s", "x", "w", "t", "r")):
        return text.encode("ascii")
    verbs = {"lab-cal": "ir|servo|gait|track|sync|monitor", "lab02": "ir|servo|fixed|follow|sync|monitor", "lab-readonly": "ir|sync|monitor"}.get(profile)
    if verbs and re.fullmatch(rf"(?:{verbs})(?: [-+]?\d{{1,5}}){{1,4}}", text):
        return f"!{text}\n".encode("ascii")
    raise ValueError("Use home, i, q, p, ?, mark TEXT or a command from the lab cheat sheet")


def live_capture(capture, port_name, profile, manual_teach=False):
    import serial

    stop = threading.Event()
    errors = []
    with serial.serial_for_url(port_name, baudrate=BAUD, timeout=0.1, write_timeout=0.5) as port:
        def receive():
            pending = bytearray()
            try:
                while not stop.is_set():
                    chunk = port.read(port.in_waiting or 1)
                    if chunk:
                        pending.extend(chunk)
                        while (end := pending.find(b"\n")) >= 0:
                            capture.handle(bytes(pending[:end + 1]), time.monotonic_ns())
                            del pending[:end + 1]
                        if len(pending) > 8192:
                            capture.handle(bytes(pending), time.monotonic_ns())
                            pending.clear()
            except Exception as error:
                errors.append(error)
                print(f"Serial capture stopped: {error}", flush=True)
            finally:
                if pending:
                    capture.handle(bytes(pending), time.monotonic_ns())

        reader = threading.Thread(target=receive, name="cm530-serial")
        reader.start()
        try:
            while not errors:
                text = input("lab> ").strip()
                if text == "quit":
                    break
                if text.startswith("mark "):
                    capture.host.writerow((time.monotonic_ns(), "mark", text[5:]))
                elif text == "ir100":
                    capture.host.writerow((time.monotonic_ns(), "send", "ir100 (100 polls)"))
                    capture.files["host_events"].flush()
                    start = capture.stats["host_ir_samples"]
                    capture.quiet_ir = True
                    try:
                        for index in range(100):
                            if errors:
                                break
                            port.write(b"i")
                            time.sleep(0.35 if index == 0 else 0.035)
                            if index == 0 and capture.stats["host_ir_samples"] == start:
                                break
                        time.sleep(0.2)
                        print(f"IR samples: {capture.stats['host_ir_samples'] - start}/100", flush=True)
                    finally:
                        capture.quiet_ir = False
                elif text:
                    try:
                        teach = re.fullmatch(r"(release|lock) (\d{1,2})", text)
                        if teach:
                            joint = int(teach[2])
                            if not manual_teach or profile not in ("lab-cal", "lab02") or joint not in JOINTS:
                                raise ValueError("Manual teach requires --allow-manual-teach and a known joint ID")
                            if input(f"Support body and limb. Type SUPPORTED {joint} to confirm: ").strip() != f"SUPPORTED {joint}":
                                continue
                            command = f"!{teach[1]} {joint} 5300\n".encode("ascii")
                        else:
                            command = encode_command(text, profile)
                    except ValueError as error:
                        print(error)
                        continue
                    capture.host.writerow((time.monotonic_ns(), "send", text))
                    capture.files["host_events"].flush()
                    port.write(command)
        except (KeyboardInterrupt, EOFError):
            pass
        finally:
            try:
                capture.host.writerow((time.monotonic_ns(), "send", "q (collector exit)"))
                port.write(b"q")
                # A full lab motion buffer takes several seconds to drain at 57600 8N1.
                time.sleep(10 if profile == "lab02" else 7 if profile == "lab-cal" else 0.3)
            except (OSError, serial.SerialException, KeyboardInterrupt):
                pass
            finally:
                stop.set()
                reader.join()
        if errors:
            raise errors[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port")
    source.add_argument("--replay", type=Path)
    parser.add_argument("--root", type=Path, default=Path("real_data"))
    parser.add_argument("--session", required=True)
    parser.add_argument("--run", required=True)
    parser.add_argument("--profile", choices=("lab-cal", "lab-readonly", "lab02", "v16", "e2-cma"), default="lab-cal")
    parser.add_argument("--firmware-commit", required=True)
    parser.add_argument("--robot-id", default="cm530")
    parser.add_argument("--battery-v", type=float)
    parser.add_argument("--surface")
    parser.add_argument("--sensor", choices=("left", "right"))
    parser.add_argument("--offset-mm", type=float)
    parser.add_argument("--height-mm", type=float)
    parser.add_argument("--video", default="overhead.mp4")
    parser.add_argument("--role", choices=("calibration", "development", "validation", "reference"))
    parser.add_argument("--condition", choices=("home", "supported", "fixed", "pivot-left", "pivot-right", "follow", "ir"))
    parser.add_argument("--notes", default="")
    parser.add_argument("--allow-manual-teach", action="store_true")
    args = parser.parse_args()
    if not NAME.fullmatch(args.session) or not NAME.fullmatch(args.run):
        parser.error("session and run IDs must be simple names")
    if args.replay and not args.replay.is_file():
        parser.error("replay file does not exist")
    if args.port and find_spec("serial") is None:
        parser.error("install the serial collector dependency with: python -m pip install pyserial==3.5")
    path = args.root / args.session / "runs" / args.run
    try:
        path.mkdir(parents=True, exist_ok=False)
    except FileExistsError:
        parser.error(f"run already exists: {path}")
    metadata = dict(session_id=args.session, run_id=args.run, role=args.role, condition=args.condition, firmware_profile=args.profile,
                    firmware_commit=args.firmware_commit, robot_id=args.robot_id, battery_v=args.battery_v,
                    surface=args.surface, sensor=args.sensor, offset_mm=args.offset_mm, height_mm=args.height_mm, video=args.video,
                    host_monotonic_clock="time.monotonic_ns reception; not MCU sample time", baud=BAUD,
                    started_utc=datetime.now(timezone.utc).isoformat(), notes=args.notes,
                    source=str(args.replay) if args.replay else args.port)
    metadata["collector_commit"] = source_commit()
    capture = Capture(path, metadata, display=bool(args.port))
    try:
        if args.replay:
            with args.replay.open("rb") as stream:
                for raw in stream:
                    capture.handle(raw, time.monotonic_ns())
        else:
            live_capture(capture, args.port, args.profile, args.allow_manual_teach)
    finally:
        capture.close()
    print(f"{path} | {capture.stats}")


if __name__ == "__main__":
    main()
