"""Lab-02 kinematic reconstruction and command-driven MuJoCo replay."""
from collections import defaultdict

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from lab02_vision import TAG_LEGS, checked_transform, transform, write_csv
from live_pose import angle, tick_sample
from lab_collect import JOINTS

IDS = tuple(JOINTS)
HIP_IDS = IDS[::2]
POSE_COLUMNS = ("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw")


def pose_values(pose):
    if pose is None:
        return [None] * 7
    return [*pose[:3, 3], *Rotation.from_matrix(pose[:3, :3]).as_quat()]


def yaw(pose):
    return float(np.arctan2(pose[1, 0], pose[0, 0]))


def wrap(value):
    return (value + np.pi) % (2 * np.pi) - np.pi


def axes_from_home(relative_poses, tags):
    result = {}
    for tag_id in TAG_LEGS:
        samples = [sample[tag_id] for sample in relative_poses if tag_id in sample]
        if len(samples) < 5:
            continue
        rotations = Rotation.from_matrix([p[:3, :3] for p in samples])
        center = transform(rotations.mean().as_matrix(), np.median([p[:3, 3] for p in samples], axis=0))
        scatter = (Rotation.from_matrix(center[:3, :3]).inv() * rotations).magnitude()
        result[str(tag_id)] = {"body_from_tag_home": center.tolist(),
                              "axis_body": [0, 0, 1], "axis_source": "CAD prior",
                              "home_frames": len(samples),
                              "stationary_angle_rms_deg": float(np.rad2deg(np.sqrt(np.mean(scatter**2)))),
                              "actual_black_size_m": tags[tag_id]["actual_black_size_m"]}
    return result


def link_angle(relative, entry):
    home = checked_transform(entry["body_from_tag_home"])
    axis = np.asarray(entry["axis_body"], float)
    if axis.shape != (3,) or not np.isfinite(axis).all() or not np.isclose(np.linalg.norm(axis), 1):
        raise ValueError("hip axis must be a unit vector in the body frame")
    quat = Rotation.from_matrix(relative[:3, :3] @ home[:3, :3].T).as_quat()
    return float(wrap(2 * np.arctan2(quat[:3] @ axis, quat[3])))


def fit_axis(relative_poses, entry):
    home = checked_transform(entry["body_from_tag_home"])
    if len(relative_poses) < 8:
        return {**entry, "axis_fit_status": "fewer than eight valid frames"}
    rotations = Rotation.from_matrix([p[:3, :3] @ home[:3, :3].T for p in relative_poses])
    vectors = rotations.as_rotvec()
    _, strengths, axes = np.linalg.svd(vectors)
    axis = axes[0] * (-1 if axes[0, 2] < 0 else 1)
    arc = np.rad2deg(np.ptp(vectors @ axis))
    result = {**entry, "axis_fit_frames": len(relative_poses), "arc_deg": float(arc),
              "axis_singular_values": strengths.tolist()}
    if arc < 5 or strengths[1] > 0.35 * strengths[0]:
        return {**result, "axis_fit_status": "short arc or no dominant axis, retained prior"}
    result.update(axis_body=axis.tolist(), axis_source="supported tag orientation fit")
    perpendicular = axes[1:].T
    constrained = Rotation.from_rotvec((vectors @ axis)[:, None] * axis).as_matrix()
    lhs = (np.eye(3) - constrained) @ perpendicular
    rhs = np.asarray([p[:3, 3] for p in relative_poses]) - constrained @ home[:3, 3]
    center, _, _, singular = np.linalg.lstsq(lhs.reshape(-1, 2), rhs.ravel(), rcond=None)
    residual = (lhs @ center - rhs)
    result.update(center_rms_mm=float(1000 * np.sqrt(np.mean(np.sum(residual**2, axis=1)))),
                  center_singular_values=singular.tolist())
    if arc < 12 or singular[-1] < 0.2 or result["center_rms_mm"] > 3:
        return {**result, "axis_fit_status": "orientation axis only; center not resolved"}
    return {**result, "axis_fit_status": "axis and perpendicular center estimated",
            "center_body_m": (perpendicular @ center).tolist()}


def interpolate(times, values, timestamp, max_gap):
    index = int(np.searchsorted(times, timestamp))
    if index < len(times) and times[index] == timestamp:
        return values[index]
    if index == 0 or index == len(times) or times[index] - times[index - 1] > max_gap:
        return None
    previous, following = values[index - 1], values[index]
    if previous is None or following is None:
        return None
    alpha = (timestamp - times[index - 1]) / (times[index] - times[index - 1])
    return previous + alpha * (following - previous)


def telemetry(tables, boot):
    samples = defaultdict(dict)
    command_groups = defaultdict(dict)
    discarded = 0
    for name in ("pose_stream", "joint_feedback", "servo_response"):
        previous = -1
        for row in tables[name]:
            time = int(row["time_ms"])
            if int(row["boot_index"]) != boot or time < previous:
                discarded += 1
                continue
            previous = time
            if int(row["joint_id"]) in JOINTS:
                samples[int(row["joint_id"])][time] = tick_sample(row)
    previous = -1
    for row in tables["commands"]:
        time, joint = int(row["time_ms"]), int(row["joint_id"])
        if int(row["boot_index"]) != boot or time < previous:
            raise ValueError("commands contain a reset or out-of-order MCU time")
        goal, speed = int(row["goal_ticks"]), int(row["speed"])
        if joint not in JOINTS or not 0 <= goal <= 1023 or not 1 <= speed <= 1023:
            raise ValueError("invalid command goal, AX ID or speed")
        command_groups[time][joint] = (goal, speed)
        previous = time
    return {key: (sorted(data), [data[t] for t in sorted(data)]) for key, data in samples.items()}, command_groups, discarded


def feedback_at(samples, joint, timestamp, gap):
    return interpolate(*samples.get(joint, ([], [])), timestamp, gap)


def hold(commands, timestamp):
    goals = {}
    for time, values in commands.items():
        if time > timestamp:
            break
        goals.update(values)
    return goals


class Twin:
    def __init__(self, model, entries):
        self.model = model
        self.entries = entries
        self.data = mujoco.MjData(model)
        self.axes = {joint: model.joint(name).id for joint, name in JOINTS.items()}
        self.qadr = {key: model.jnt_qposadr[value] for key, value in self.axes.items()}
        if model.nq != 19 or model.nv != 18 or model.jnt_type[0] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError("Lab-02 requires the free-base 12-joint CM-530 MJCF")
        self.actuator = {joint: int(np.where(model.actuator_trnid[:, 0] == model_joint)[0][0])
                         for joint, model_joint in self.axes.items()}
        self.geoms = {leg: model.geom(f"{leg}_foot").id for leg in TAG_LEGS.values()}
        self.chassis = model.body("chassis").id

    def apply_base(self, body):
        self.data.qpos[:3] = body[:3, 3]
        self.data.qpos[3:7] = np.roll(Rotation.from_matrix(body[:3, :3]).as_quat(), 1)

    def mapped(self, joint, position):
        entry = self.entries[joint]
        value = angle(entry, position)
        if value is None:
            return None
        if entry.get("rad_per_tick") is not None:
            scale = float(entry["rad_per_tick"])
            if not np.isfinite(scale) or scale <= 0:
                raise ValueError(f"{joint}: rad_per_tick must be positive")
            value = entry["q_ref_rad"] + entry["sign"] * (position - entry["neutral_ticks"]) * scale
        for bound, test in (("cw_limit_ticks", lambda v: position < v), ("ccw_limit_ticks", lambda v: position > v)):
            if entry.get(bound) is not None and test(entry[bound]):
                return None
        low, high = self.model.jnt_range[self.axes[joint]]
        return value if low - 1e-8 <= value <= high + 1e-8 else None

    def apply_encoders(self, values):
        valid = set()
        for joint in IDS:
            mapped = self.mapped(joint, values.get(joint))
            self.data.qpos[self.qadr[joint]] = 0 if mapped is None else mapped
            if mapped is not None:
                valid.add(joint)
        return valid

    def body(self):
        q = self.data.qpos[:7]
        return transform(Rotation.from_quat(np.roll(q[3:7], -1)).as_matrix(), q[:3])

    def anchor(self, joint):
        return self.data.xanchor[self.axes[joint]].copy()

    def tag_mounts(self, entries):
        mujoco.mj_resetData(self.model, self.data)
        for joint in IDS:
            value = self.mapped(joint, self.entries[joint].get("neutral_ticks"))
            if value is not None:
                self.data.qpos[self.qadr[joint]] = value
        mujoco.mj_forward(self.model, self.data)
        mounts = {}
        for tag, joint in zip(TAG_LEGS, HIP_IDS):
            entry = entries.get(str(tag))
            if entry is None:
                continue
            link = self.model.jnt_bodyid[self.axes[joint]]
            body_link = np.linalg.inv(self.body()) @ transform(self.data.xmat[link].reshape(3, 3), self.data.xpos[link])
            mounts[tag] = link, np.linalg.inv(body_link) @ checked_transform(entry["body_from_tag_home"])
        return mounts

    def predict_tag(self, mount):
        link, link_tag = mount
        return transform(self.data.xmat[link].reshape(3, 3), self.data.xpos[link]) @ link_tag

    def replay(self, body, initial_ticks, commands, times, parameters):
        # Measurements initialize once. Only commands drive subsequent physics integration.
        mujoco.mj_resetData(self.model, self.data)
        self.apply_base(body)
        if self.apply_encoders(initial_ticks) != set(IDS):
            raise ValueError("free replay requires fresh valid encoder and mapping for all 12 joints")
        desired = np.array([self.data.qpos[self.qadr[j]]
                            for j in sorted(IDS, key=self.actuator.get)])
        self.data.ctrl[:] = desired
        dt = self.model.opt.timestep
        if not isinstance(parameters, dict) or set(parameters) - {"command_delay_ms", "rate_scale", "position_lag_ms"}:
            raise ValueError("freeze one actuator parameter set with command_delay_ms, rate_scale and position_lag_ms")
        delay = parameters.get("command_delay_ms", 0)
        rate_scale = parameters.get("rate_scale", 1)
        lag_ms = parameters.get("position_lag_ms", 0)
        if not np.isfinite([delay, rate_scale, lag_ms]).all() or delay < 0 or not 0 < rate_scale <= 1.2 or lag_ms < 0:
            raise ValueError("invalid frozen actuator parameter set")
        start = min(commands)
        command_list = [(time + delay, values) for time, values in commands.items()]
        rates = np.zeros(12)
        cursor = 0
        staged = self.data.ctrl.copy()
        blend = -np.expm1(-dt * 1000 / lag_ms) if lag_ms else 1
        mujoco.mj_forward(self.model, self.data)
        for frame, time in times:
            while start + self.data.time * 1000 + dt * 500 < time:
                now = start + self.data.time * 1000
                while cursor < len(command_list) and command_list[cursor][0] <= now + 1e-6:
                    for joint, (goal, speed) in command_list[cursor][1].items():
                        axis = self.actuator[joint]
                        target = self.mapped(joint, goal)
                        if target is None:
                            raise ValueError(f"goal outside mapped limits for AX ID {joint} at MCU {now:.0f} ms")
                        desired[axis] = target
                        rates[axis] = speed * 0.111 * 2 * np.pi / 60 * rate_scale
                    cursor += 1
                staged += np.clip(desired - staged, -rates * dt, rates * dt)
                self.data.ctrl[:] += blend * (staged - self.data.ctrl)
                mujoco.mj_step(self.model, self.data)
            yield frame, time, self.body(), {j: float(self.data.qpos[self.qadr[j]]) for j in IDS}


def pose_file(path, poses):
    write_csv(path, ("frame", "video_time_s", "mcu_ms", *POSE_COLUMNS, "yaw_rad", "valid"),
              ((frame, pts, mcu, *pose_values(body), yaw(body) if body is not None else None, int(body is not None))
               for frame, pts, mcu, body in poses))
