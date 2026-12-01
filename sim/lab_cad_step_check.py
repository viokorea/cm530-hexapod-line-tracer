"""Compare the observed ID 16 supported step with the articulated CAD model."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco
import numpy as np

from train import TICK


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("paired_csv", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    samples = np.genfromtxt(args.paired_csv, delimiter=",", names=True)
    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("HOME").id)
    mujoco.mj_forward(model, data)
    joint = model.joint("LF_hip").id
    hip = model.body("LF_hip_link").id
    before = data.xmat[hip].reshape(3, 3)[:, 0].copy()
    qpos = model.jnt_qposadr[joint]

    def output_angle(ticks):
        data.qpos[qpos] = ticks * TICK
        mujoco.mj_forward(model, data)
        after = data.xmat[hip].reshape(3, 3)[:, 0]
        return np.degrees(np.arctan2(np.cross(before, after)[2], before @ after))

    target_degrees = float(output_angle(15))
    replay = np.array([output_angle(ticks) for ticks in samples["present_delta_ticks"]])
    np.testing.assert_allclose(replay, samples["encoder_nominal_delta_deg"], atol=1e-8)
    np.testing.assert_allclose(target_degrees, 15 * 300 / 1023, atol=1e-8)
    video = samples["camera_delta_deg"]
    error = replay - video
    print(f"+15 ticks produces {target_degrees:.3f} deg CCW. Optical replay RMSE {np.sqrt(np.mean(error**2)):.3f} deg.")

    time_ms = samples["mcu_time_ms"] - samples["mcu_time_ms"][0]
    figure, axis = plt.subplots(figsize=(8.4, 4.2), layout="constrained")
    axis.plot(time_ms, replay, color="#1879a0", label="CAD driven by measured encoder ticks")
    axis.plot(time_ms, video, color="#a85409", label="Video, relative tag angle")
    axis.set(title="ID 16 hip | supported +15-tick step and return",
             xlabel="Time since first paired sample (ms)", ylabel="Relative rotation (degrees, CCW positive)")
    axis.grid(alpha=0.25)
    axis.legend()
    figure.savefig(args.output, dpi=160)


if __name__ == "__main__":
    main()
