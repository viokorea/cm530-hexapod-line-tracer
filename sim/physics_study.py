"""Run registered S0/S1/S2 physics diagnostics without changing the baseline simulator."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from functools import partial
from hashlib import sha256
from itertools import product
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from benchmark import Trial
from robust_study import BoundedTrackEnv, DARK, WHITE
from track import Track, courses
from train import Gait, HIP_SIGN, LEG_NAMES, TARGET_RATE, TICK, TRIPODS, TrackEnv


@dataclass(frozen=True)
class Physics:
    sliding: float | None = None
    torsion_m: float = 0.005
    rolling_m: float = 0.0001
    dim: int = 3
    shape: str = "edge"
    time_constant: float = 0.02
    torque_nm: float = 0.8
    rate: float = 1.0
    delay_ms: int = 0
    bias: float = 0.0
    speed_torque: bool = False


def dump(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def candidate(source, physics, angles=None):
    tree = ET.parse(source)
    if angles:
        for leg, angle in angles.items():
            tree.find(f".//body[@name='{leg}_hip_link']").set("euler", f"0 0 {np.deg2rad(angle)}")
    if physics.sliding is not None:
        pairs = ET.SubElement(tree.getroot(), "contact")
        for leg in LEG_NAMES:
            ET.SubElement(pairs, "pair", geom1="ground", geom2=f"{leg}_foot",
                          condim=str(physics.dim), friction=f"{physics.sliding} {physics.sliding} "
                          f"{physics.torsion_m} {physics.rolling_m} {physics.rolling_m}",
                          solref=f"{physics.time_constant} 1")
            if physics.shape == "pad":
                foot = tree.find(f".//geom[@name='{leg}_foot']")
                endpoints = np.fromstring(foot.attrib.pop("fromto"), sep=" ").reshape(2, 3)
                foot.set("pos", " ".join(map(str, endpoints.mean(axis=0))))
                foot.set("type", "box")
                foot.set("size", f"0.004 {np.ptp(endpoints[:, 1])/2} 0.0015")
    return ET.tostring(tree.getroot(), encoding="unicode")


def contact_rows(env, data=None):
    model = env.model
    data = env.data if data is None else data
    foot_ids = [model.geom(f"{leg}_foot").id for leg in LEG_NAMES]
    rows = []
    for i, contact in enumerate(data.contact):
        g1, g2 = contact.geom
        if env.ground_id not in (g1, g2):
            continue
        other = g2 if g1 == env.ground_id else g1
        wrench = np.zeros(6)
        mujoco.mj_contactForce(model, data, i, wrench)
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_GEOM, other, velocity, 0)
        point_velocity = velocity[3:] + np.cross(velocity[:3], contact.pos - data.geom_xpos[other])
        local_velocity = contact.frame.reshape(3, 3) @ point_velocity
        rows.append({"geom": model.geom(other).name, "foot": other in foot_ids,
                     "dim": int(contact.dim), "friction": contact.friction.tolist(),
                     "wrench": wrench.tolist(), "slip_m_s": float(np.linalg.norm(local_velocity[1:]))})
    return rows


def audit(source, output):
    cases = {}
    for name in ("original", "floor_only", "both", "priority", "pair3", "pair4", "pair6"):
        dim = int(name[-1]) if name.startswith("pair") else 3
        physics = Physics(sliding=0.1 if name.startswith("pair") else None, dim=dim)
        path = output / f"{name}.xml"
        path.write_text(candidate(source, physics), encoding="utf-8")
        env = TrackEnv(model_path=path)
        env.reset(seed=530)
        model = env.model
        feet = [model.geom(f"{leg}_foot").id for leg in LEG_NAMES]
        reset_floor = float(model.geom_friction[env.ground_id, 0])
        if name in ("floor_only", "both", "priority"):
            model.geom_friction[env.ground_id, 0] = 0.1
        if name == "both":
            model.geom_friction[feet, 0] = 0.1
        if name == "priority":
            model.geom_priority[env.ground_id] = 1
        env._advance(np.zeros(12), 0.25)
        rows = contact_rows(env)
        assert rows and all(row["foot"] for row in rows)
        expected = max(0.9, reset_floor) if name == "original" else (0.9 if name == "floor_only" else 0.1)
        assert all(np.isclose(r["friction"][0], expected) and r["dim"] == dim for r in rows)
        assert sum(r["wrench"][0] for r in rows) > 0 and np.isfinite([r["wrench"] for r in rows]).all()
        assert dim > 3 or all(not any(r["wrench"][3:]) for r in rows)
        env.data.xfrc_applied[model.body("chassis").id, 5] = 0.03
        loaded = []
        for _ in range(25):
            env._advance(np.zeros(12), model.opt.timestep)
            loaded.append(contact_rows(env))
        yaw_load = max(loaded, key=lambda batch: max((abs(r["wrench"][3]) for r in batch), default=0))
        if dim > 3:
            assert max(abs(r["wrench"][3]) for r in yaw_load) > 1e-8
        cases[name] = {"contacts_under_imposed_yaw_torque": yaw_load,"floor_after_reset": reset_floor, "floor_used": model.geom_friction[env.ground_id].tolist(),
                       "feet_used": model.geom_friction[feet].tolist(), "contacts": rows}
    model = mujoco.MjModel.from_xml_path(str(source))
    assert model.opt.timestep == 0.004 and np.array_equal(model.jnt_qposadr[1:], np.arange(7, 19))
    assert np.allclose(model.jnt_axis[1::2], [0, 0, 1]) and np.allclose(model.jnt_axis[2::2], [0, 1, 0])
    assert tuple(HIP_SIGN) == (-1, -1, -1, 1, 1, 1)
    dump(output / "audit.json", {"source_sha256": sha256(source.read_bytes()).hexdigest(),
         "mujoco": mujoco.__version__, "step_s": model.opt.timestep, "tick_deg": np.rad2deg(TICK),
         "mass_kg": float(model.body_mass.sum()), "foot_sizes_m": model.geom_size[feet].tolist(),
         "joint_axes": model.jnt_axis.tolist(), "hip_sign": HIP_SIGN.tolist(),
         "actuator_forcerange_nm": model.actuator_forcerange.tolist(),
         "geom_priority": model.geom_priority.tolist(), "ir_xyz_m": [model.site(n).pos.tolist()
         for n in ("ir_left_IV", "ir_right_I")], "gait": asdict(Gait()), "cases": cases})


class InstrumentedEnv(BoundedTrackEnv):
    def __init__(self, physics, *, model_path, gate):
        super().__init__(model_path=model_path, delay_ms=physics.delay_ms, feedback_gate=gate)
        self.physics = physics
        self.model.actuator_forcerange[:, :] = np.array([-1, 1]) * physics.torque_nm
        self.phase_rows = []
        self.snapshot = mujoco.MjData(self.model)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed, options=options)
        # Set matched starts and servo settings before settling at HOME.
        mujoco.mj_resetData(self.model, self.data)
        start = (seed - 531) * 0.004 if seed < 600 else (seed - 631) * 0.008
        yaw = (seed - 531) * 0.025 if seed < 600 else (seed - 631) * 0.04 - 0.01
        self.data.qpos[1] = start
        self._add_yaw(yaw)
        self.sensor_bias[:] = 0
        self.target_rate[:] = self.physics.rate * TARGET_RATE
        weak_side = slice(0, 6) if seed % 2 else slice(6, 12)
        self.target_rate[weak_side] *= 1 - self.physics.bias
        self.model.geom_friction[self.ground_id, 0] = 0.9
        mujoco.mj_forward(self.model, self.data)
        self._advance(np.zeros(12), 0.25)
        return self._observation(self._read_ir()), self._info()

    def _add_yaw(self, yaw):
        self.data.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]

    def _advance(self, target, duration):
        if not self.physics.speed_torque:
            return super()._advance(target, duration)
        # Hypothetical linear torque-speed envelope normalized to the manual's no-load speed.
        no_load = 59 * 2 * np.pi / 60
        for _ in range(max(1, round(duration / self.step_time))):
            velocity = np.abs(self.data.qvel[6:])
            cap = self.physics.torque_nm * np.clip(1 - velocity / no_load, 0.02, 1)
            self.model.actuator_forcerange[:] = np.column_stack((-cap, cap))
            super()._advance(target, self.step_time)

    def _half_cycle(self, tripod, stride, gait, sweep, sample_wait=0):
        def check(phase, active, target):
            passed = not self.feedback_gate or self._check_phase(phase, active, target)
            # mj_step leaves position-dependent derived fields at the preceding integration state.
            mujoco.mj_copyData(self.snapshot, self.model, self.data)
            mujoco.mj_forward(self.model, self.snapshot)
            contacts = contact_rows(self, self.snapshot)
            self.phase_rows.append({
                "phase": phase, "time_s": float(self.data.time), **self._info(),
                "goal_ticks": (target / TICK).tolist(), "control_ticks": (self.data.ctrl / TICK).tolist(),
                "actual_ticks": (self.data.qpos[7:] / TICK).tolist(),
                "torque_nm": self.snapshot.actuator_force.tolist(), "contacts": contacts, "passed": passed})
            return passed

        return TrackEnv._half_cycle(self, tripod, stride, gait, sweep, sample_wait, phase_check=check)


class MeasurementTrial(Trial):
    def __init__(self, route, source, settings, seed):
        self.settings = settings
        self.adc_samples = []
        self.actual_travel = None
        physics = Physics(**settings["physics"])
        super().__init__(route, Gait(), seed, model_path=source, white=WHITE, dark=DARK,
                         env_factory=partial(InstrumentedEnv, physics, gate=settings.get("gate", False)))
        self.base_adc = super().adc()
        self.env.model.site_pos[self.env.ir_ids, 0] = settings.get("offset_mm", 65) / 1000
        self.env.model.site_pos[self.env.ir_ids, 1] = np.array([1, -1]) * settings.get("spacing_mm", 29) / 2000
        mujoco.mj_forward(self.env.model, self.env.data)
        self.base_adc = super().adc()

    def adc(self):
        current = super().adc()
        now = self.env.data.time
        self.adc_samples.append((now, current))
        cutoff = now - self.settings.get("ir_delay_ms", 0) / 1000
        for timestamp, readings in reversed(self.adc_samples):
            if timestamp <= cutoff + 1e-9:
                return readings
        return self.base_adc

    def move(self, tripod, travel, gait=None, *, cpg=False):
        # Intervention scales only the follow-state proportional correction, retaining the v16 FSM.
        gain = self.settings.get("ir_gain", 1)
        if gain != 1 and self.settings["command"] == "closed" and self.controller.correction:
            base = sum(travel) // 2
            correction = int(np.clip(round((travel[0] - travel[1]) / 2 * gain), -18, 18))
            travel = (base + correction, base - correction)
            self.controller.last_travel = travel
        self.actual_travel = travel
        super().move(tripod, travel, gait, cpg=cpg)


def measurement(job):
    source, settings, seed = job
    command = settings["command"]
    route = Track(courses()[settings.get("route", "straight")])
    trial = MeasurementTrial(route, source, settings, seed)
    env = trial.env
    poses = [{**env._info(), "time_s": 0.0, "lateral": 0.0, "heading_error": 0.0}]
    history = []
    for index in range(settings.get("half_steps", 32)):
        env.phase_rows.clear()
        trial.actual_travel = None
        if command == "closed":
            trial.observe()
            readings = trial.readings.tolist()
            trial.step(float("inf"))
        else:
            readings = trial.sample_landed().tolist()
            travel = {"straight": (30, 30), "left": (-56, 56), "right": (56, -56)}[command]
            trial.move(index % 2, travel)
            trial.record_motion(float("inf"))
            if trial.outcome == "finished":
                trial.outcome = None
        phase_trace = list(env.phase_rows)
        if env.failed_phase:
            trial.outcome = "feedback_stop"
        pose = env._info()
        direction = route.directions[trial.segment]
        delta = np.array([pose["x"], pose["y"]]) - route.starts[trial.segment]
        lateral = direction[0] * delta[1] - direction[1] * delta[0]
        heading = pose["yaw"] - np.arctan2(direction[1], direction[0])
        poses.append({**pose, "time_s": trial.elapsed, "lateral": float(lateral),
                      "heading_error": float(np.arctan2(np.sin(heading), np.cos(heading)))})
        history.append({"half_step": index, "tripod": index % 2, "darkness_pct": readings,
                        "travel_ticks": trial.actual_travel, "phases": phase_trace})
        if trial.outcome:
            break
    start_dir = route.directions[0]
    poses[0]["lateral"] = float((poses[0]["y"] - route.starts[0, 1]) * start_dir[0] -
                               (poses[0]["x"] - route.starts[0, 0]) * start_dir[1])
    poses[0]["heading_error"] = poses[0]["yaw"] - float(np.arctan2(start_dir[1], start_dir[0]))
    return summarize(trial, settings, seed, poses, history), {"poses": poses, "half_steps": history}


def summarize(trial, settings, seed, poses, history):
    times = np.array([p["time_s"] for p in poses])
    xy = np.array([[p["x"], p["y"]] for p in poses])
    lateral = np.array([p["lateral"] for p in poses])
    yaw = np.unwrap([p["yaw"] for p in poses])
    elapsed = times[-1]
    phases = [phase for half in history for phase in half["phases"]]
    errors = [np.max(np.abs(np.subtract(p["goal_ticks"], p["actual_ticks"]))) for p in phases]
    slips = [c["slip_m_s"] for p in phases for c in p["contacts"] if c["foot"] and c["wrench"][0] > 0.05]
    forces = [sum(c["wrench"][0] for c in p["contacts"] if c["foot"]) for p in phases]
    supports = [len({c["geom"] for c in p["contacts"] if c["foot"] and c["wrench"][0] > 0.05}) for p in phases]
    travels = [h["travel_ticks"] for h in history if h["travel_ticks"] is not None]
    steering = np.sign([t[0] - t[1] for t in travels])
    steering = steering[steering != 0]
    path = np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()
    oscillation = None
    frequency = None
    pitch_m = None
    if len(times) >= 17 and trial.outcome in (None, "finished"):
        drift = np.polyval(np.polyfit(times, lateral, 1), times)
        oscillation = lateral - drift
        dt = np.median(np.diff(times))
        grid = np.arange(times[0], times[-1] + 1e-9, dt)
        sampled = np.interp(grid, times, oscillation)
        amplitudes = abs(np.fft.rfft((sampled - sampled.mean()) * np.hanning(len(sampled))))
        frequency = float(np.fft.rfftfreq(len(sampled), dt)[1 + np.argmax(amplitudes[1:])])
        pitch_m = float(path / elapsed / frequency)
    dy = np.diff(lateral)
    dyaw = np.diff(yaw)
    phase_slopes = {name: (float(np.mean(values)) if len(values) else None)
                    for name, values in (("A_dy_mm", 1000 * dy[::2]), ("B_dy_mm", 1000 * dy[1::2]),
                                         ("A_dyaw_deg", np.rad2deg(dyaw[::2])),
                                         ("B_dyaw_deg", np.rad2deg(dyaw[1::2])))}
    return {**settings, "seed": seed, "outcome": trial.outcome or "budget_complete",
            "feedback_phase": trial.env.failed_phase, "feedback_retries": trial.env.feedback_retries,
            "steps": trial.half_steps, "elapsed_s": elapsed,
            "progress_mm_s": 1000 * (trial.progress - trial.initial_progress) / elapsed,
            "yaw_deg_s": float(np.rad2deg(yaw[-1] - yaw[0]) / elapsed),
            "path_efficiency": float((trial.progress - trial.initial_progress) / path) if path else None,
            "cross_track_rms_mm": float(1000 * np.sqrt(np.mean(lateral ** 2))),
            "cross_track_drift_mm_s": float(1000 * (lateral[-1] - lateral[0]) / elapsed),
            "detrended_rms_mm": float(1000 * np.sqrt(np.mean(oscillation ** 2))) if oscillation is not None else None,
            "robust_pp_mm": float(1000 * np.ptp(np.percentile(oscillation, [5, 95]))) if oscillation is not None else None,
            "peak_hz": frequency, "spatial_period_m": pitch_m, "steering_reversals": int(np.count_nonzero(np.diff(steering))),
            "error_p95_ticks": float(np.percentile(errors, 95)) if errors else None,
            "error_max_ticks": float(max(errors)) if errors else None,
            "error_above_10_fraction": float(np.mean(np.array(errors) > 10)) if errors else None,
            "slip_m_s_median": float(np.median(slips)) if slips else None,
            "support_n_median": float(np.median(supports)) if supports else None,
            "normal_force_n_median": float(np.median(forces)) if forces else None,
            "phase_seconds": dict(trial.phase_seconds), "events": dict(trial.events), **phase_slopes}


def s1_grid():
    cells = {}
    for friction, torque in product((0.06, 0.12, 0.24, 0.48, 0.9), (0.2, 0.4, 0.8)):
        cells[f"fric-{friction}-torque-{torque}"] = Physics(sliding=friction, torque_nm=torque)
    for friction, shape, dim in product((0.12, 0.48, 0.9), ("edge", "pad"), (3, 4, 6)):
        cells[f"shape-{friction}-{shape}-dim{dim}"] = Physics(sliding=friction, shape=shape, dim=dim)
    for friction, torsion in product((0.12, 0.48, 0.9), (0.0005, 0.015)):
        cells[f"twist-{friction}-{torsion}"] = Physics(sliding=friction, dim=4, torsion_m=torsion)
    for rolling in (0.00001, 0.001):
        cells[f"roll-{rolling}"] = Physics(sliding=0.48, dim=6, rolling_m=rolling)
    for constant in (0.008, 0.04, 0.08):
        cells[f"time-{constant}"] = Physics(sliding=0.48, time_constant=constant)
    for rate, delay, torque in product((0.35, 0.60, 1.0), (0, 24, 48), (0.4, 0.8)):
        cells[f"servo-{rate}-{delay}-{torque}"] = Physics(sliding=0.48, rate=rate, delay_ms=delay, torque_nm=torque)
    for friction, torque in product((0.12, 0.48, 0.9), (0.4, 0.8)):
        cells[f"speed-torque-{friction}-{torque}"] = Physics(sliding=friction, torque_nm=torque, speed_torque=True)
    for bias in (0.15, 0.30):
        cells[f"bias-{bias}"] = Physics(sliding=0.48, bias=bias)
    cells["baseline"] = Physics()
    for name, physics in cells.items():
        for command in ("straight", "left", "right"):
            yield {"case": name, "geometry": "v10", "command": command, "physics": asdict(physics)}
    for name in ("baseline", "servo-0.35-48-0.4", "servo-0.6-24-0.8", "speed-torque-0.48-0.4"):
        for command in ("straight", "left", "right"):
            yield {"case": name, "geometry": "v10", "command": command, "physics": asdict(cells[name]),
                   "gate": True}


def run_suite(output, sources, grid, workers, seeds=(530, 531, 532)):
    import csv
    import gzip

    jobs = []
    model_hashes = {}
    for settings in grid:
        variant = (settings["geometry"], tuple(settings["physics"].items()))
        if variant not in model_hashes:
            source, angles = sources[variant[0]]
            name = f"model-{len(model_hashes):03}.xml"
            xml = candidate(source, Physics(**settings["physics"]), angles)
            (output / name).write_text(xml, encoding="utf-8")
            model_hashes[variant] = (name, sha256(xml.encode()).hexdigest())
        name, digest = model_hashes[variant]
        settings = {**settings, "model_sha256": digest}
        jobs.extend((output / name, settings, seed) for seed in seeds)
    dump(output / "plan.json", {"git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
         "script_sha256": sha256(Path(__file__).read_bytes()).hexdigest(), "mujoco": mujoco.__version__,
         "sources": {name: {"path": str(path), "sha256": sha256(path.read_bytes()).hexdigest(), "angles": angles}
                     for name, (path, angles) in sources.items()},
         "jobs": [[str(path), settings, seed] for path, settings, seed in jobs]})
    with ProcessPoolExecutor(max_workers=workers) as pool, (output / "summary.jsonl").open("w", encoding="utf-8") as summary, \
            gzip.open(output / "traces.jsonl.gz", "wt", encoding="utf-8") as raw:
        rows = []
        for index, (row, trace) in enumerate(pool.map(measurement, jobs, chunksize=2), 1):
            summary.write(json.dumps(row, allow_nan=False) + "\n")
            raw.write(json.dumps({"run": index, **trace}, allow_nan=False) + "\n")
            rows.append({"run": index, **row})
            if index % 60 == 0 or index == len(jobs):
                print(f"{index}/{len(jobs)}", flush=True)
    columns = list(dict.fromkeys(k for row in rows for k in row))
    with (output / "summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def s2_grid():
    for geometry, friction, command in product(("v9", "v10", "cv-asymmetric"), (0.12, 0.48, 0.9),
                                                ("straight", "closed", "left", "right")):
        yield {"case": "geometry", "geometry": geometry, "command": command,
               "physics": asdict(Physics(sliding=friction))}
    for friction, offset, spacing, delay, gain in product((0.12, 0.48), (35, 65, 95), (10, 29),
                                                          (0, 32, 80), (0.65, 1.0, 1.35)):
        yield {"case": "optics", "geometry": "v10", "command": "closed", "offset_mm": offset,
               "spacing_mm": spacing, "ir_delay_ms": delay, "ir_gain": gain,
               "physics": asdict(Physics(sliding=friction))}
    for geometry, command, delay in product(("v10", "cv-asymmetric"), ("straight", "closed"), (0, 80)):
        yield {"case": "curve", "geometry": geometry, "command": command, "route": "curve",
               "half_steps": 90, "ir_delay_ms": delay, "physics": asdict(Physics(sliding=0.48))}


def kinematics(sources, output):
    result = {}
    for name, (path, angles) in sources.items():
        model = mujoco.MjModel.from_xml_string(candidate(path, Physics(), angles))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        xy = []
        legs = {}
        for index, leg in enumerate(LEG_NAMES):
            site = model.site(f"{leg}_contact_edge").id
            xy.append(data.site_xpos[site, :2].copy())
            jac = np.zeros((3, model.nv))
            mujoco.mj_jacSite(model, data, jac, None, site)
            hip_tick = jac[:, 6 + 2 * index] * TICK * HIP_SIGN[index]
            lift_tick = -jac[:, 7 + 2 * index] * TICK
            for column, vector in enumerate((hip_tick, lift_tick)):
                joint = 7 + 2 * index + column
                qsign = HIP_SIGN[index] if column == 0 else -1
                original = data.site_xpos[site].copy()
                data.qpos[joint] += qsign * TICK * 0.01
                mujoco.mj_forward(model, data)
                assert np.allclose((data.site_xpos[site] - original) / .01, vector, atol=1e-7)
                data.qpos[joint] -= qsign * TICK * 0.01
                mujoco.mj_forward(model, data)
            assert lift_tick[2] > 0
            legs[leg] = {"home_edge_xy_m": xy[-1].tolist(), "hip_xyz_mm_per_tick": (1000 * hip_tick).tolist(),
                         "knee_lift_xyz_mm_per_tick": (1000 * lift_tick).tolist()}
        com = data.subtree_com[model.body("chassis").id, :2].copy()
        triangles = {}
        for tripod in (0, 1):
            vertices = np.asarray(xy)[TRIPODS == tripod]
            center = vertices.mean(axis=0)
            ordered = vertices[np.argsort(np.arctan2(*(vertices - center).T[::-1]))]
            edges = np.roll(ordered, -1, axis=0) - ordered
            offsets = com - ordered
            cross = edges[:, 0] * offsets[:, 1] - edges[:, 1] * offsets[:, 0]
            triangles[str(tripod)] = {"vertices_m": ordered.tolist(),
                "area_cm2": float(5000 * np.sum(edges[:, 0] * -ordered[:, 1] + edges[:, 1] * ordered[:, 0])),
                "com_margin_mm": float(1000 * np.min(cross / np.linalg.norm(edges, axis=1)))}
        result[name] = {"legs": legs, "com_m": com.tolist(), "home_support_triangles": triangles}
    dump(output / "kinematics.json", result)


def run_s2(args):
    cv = json.loads(Path(__file__).with_name("lab01-home-skeleton.json").read_text(encoding="utf-8"))
    sources = {"v9": (args.v9, None), "v10": (args.v10, None),
               "cv-asymmetric": (args.v10, cv["knee_case_proxy_yaw_deg"])}
    kinematics(sources, args.output)
    run_suite(args.output, sources, s2_grid(), args.workers)


def s3_bridge_grid():
    cases = {"baseline": Physics(), "low-grip-edge": Physics(sliding=0.06),
             "pad-bracket": Physics(sliding=0.12, shape="pad", dim=6),
             "torsion-bracket": Physics(sliding=0.12, dim=4, torsion_m=0.015)}
    for (name, physics), command, gate in product(cases.items(), ("straight", "closed", "left", "right"), (False, True)):
        yield {"case": name, "geometry": "v10", "command": command, "gate": gate, "physics": asdict(physics)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("s0", "s1", "s2", "s3-bridge"))
    parser.add_argument("--v10", type=Path, default=Path("dist/sim/e17/cad-v10-seed42/cm530_lab01.xml"))
    parser.add_argument("--v9", type=Path, default=Path("dist/sim/e17/cad-v9-seed42/cm530_lab01.xml"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    if args.stage == "s0":
        audit(args.v10, args.output)
    elif args.stage == "s1":
        run_suite(args.output, {"v10": (args.v10, None)}, s1_grid(), args.workers)
    elif args.stage == "s2":
        run_s2(args)
    else:
        run_suite(args.output, {"v10": (args.v10, None)}, s3_bridge_grid(), args.workers, seeds=(630, 631, 632))


if __name__ == "__main__":
    main()
