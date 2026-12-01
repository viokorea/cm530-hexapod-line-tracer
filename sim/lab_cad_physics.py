"""Import the v9 inspection model's geometry into the dynamic training model."""

import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from benchmark import Trial
from track import Track, courses
from train import Gait, LEG_NAMES, MODEL, TrackEnv


def coords(values):
    return " ".join(f"{float(value):.10g}" for value in values)


def build_cad_model(reference, output, ir_spacing_mm):
    cad = ET.parse(reference).find("./worldbody/body[@name='chassis']")
    tree = ET.parse(MODEL)
    robot = tree.getroot()
    robot.set("model", "Lab-01 v9 CAD kinematics and approximate line contacts")
    chassis = robot.find("./worldbody/body[@name='chassis']")
    hip_height = 0.135
    chassis_height = hip_height + float(cad.get("pos").split()[2])
    chassis.set("pos", coords((0, 0, chassis_height)))
    body_shape = chassis.find("geom")
    body_shape.set("size", "0.058 0.040 0.012")
    body_shape.set("pos", "0 0 -0.013")
    foot_radius = 0.0015
    for leg in LEG_NAMES:
        hip = chassis.find(f"./body[@name='{leg}_hip_link']")
        cad_hip = cad.find(f"./body[@name='{leg}_hip_link']")
        cad_hip_xyz = np.fromstring(cad_hip.get("pos"), sep=" ")
        hip.set("pos", coords(cad_hip_xyz - (0, 0, hip_height)))
        hip.set("euler", coords(np.radians(np.fromstring(cad_hip.get("euler"), sep=" "))))
        knee = hip.find("body")
        cad_knee = cad_hip.find("body")
        knee.set("pos", cad_knee.get("pos"))
        hip.find("geom").set("fromto", f"0 0 0 {cad_knee.get('pos')}")
        euler = np.radians(np.fromstring(cad_knee.get("euler"), sep=" "))
        knee.set("euler", coords(euler))
        line = np.fromstring(cad_knee.find("site").get("pos"), sep=" ")
        site = ET.SubElement(knee, "site", name=f"{leg}_contact_edge", pos=coords(line), size="0.0015")
        site.set("rgba", "0 0 0 0")
        center = line + foot_radius * np.array([-math.sin(euler[1]), 0, math.cos(euler[1])])
        foot = knee.find(f"./geom[@name='{leg}_foot']")
        foot.attrib.pop("pos")
        foot.set("type", "capsule")
        foot.set("size", str(foot_radius))
        foot.set("fromto", coords(np.r_[center - (0, 0.0145, 0), center + (0, 0.0145, 0)]))
        knee.find("geom").set("fromto", f"0 0 0 {coords(center)}")
    for name, y in (("ir_left_IV", ir_spacing_mm / 2000), ("ir_right_I", -ir_spacing_mm / 2000)):
        chassis.find(f"./site[@name='{name}']").set("pos", coords((0.065, y, 0.085 - hip_height)))
    tree.write(output, encoding="unicode")


def check_cad_home(path, ir_spacing_mm):
    env = TrackEnv(model_path=path)
    model, data = env.model, env.data
    mujoco.mj_forward(model, data)
    edges = [model.site(f"{leg}_contact_edge").id for leg in LEG_NAMES]
    feet = [model.geom(f"{leg}_foot").id for leg in LEG_NAMES]
    np.testing.assert_allclose(data.site_xpos[edges, 2], 0, atol=2e-7)
    np.testing.assert_allclose(np.linalg.norm(np.diff(data.site_xpos[env.ir_ids], axis=0)), ir_spacing_mm / 1000)
    env.reset(seed=42)
    ground = data.contact.geom[np.any(data.contact.geom == env.ground_id, axis=1)]
    planted = int(np.count_nonzero(np.isin(feet, ground)))
    if planted != 6 or not np.isfinite(data.qpos).all():
        raise ValueError(f"CAD HOME failed after settling: {planted}/6 feet in contact")
    return {"settled_feet": planted, "settled_chassis_clearance_m": float(data.qpos[2] - 0.025)}


def motion_probe(model_path, gait=Gait()):
    track = Track(courses()["straight"])
    results = {}
    for name, travel in (("walk", (gait.stride, gait.stride)), ("pivot", (-56, 56))):
        model_results = []
        for seed in (40, 41, 42):
            trial = Trial(track, gait, seed, model_path=model_path)
            start = trial.env.data.qpos[:2].copy()
            start_heading = trial.env._info()["yaw"]
            durations, headings = [], [start_heading]
            for half_step in range(12):
                trial.observe()
                trial.readings = None
                trial.move(half_step % 2, travel)
                headings.append(trial.env._info()["yaw"])
                durations.append(trial.elapsed)
            end = trial.env.data.qpos[:2] - start
            yaw = np.degrees(np.unwrap(headings)[-1] - start_heading)
            model_results.append({"seed": seed, "elapsed_s": trial.elapsed,
                                  "speed_mm_s": float(np.linalg.norm(end) * 1000 / trial.elapsed),
                                  "yaw_deg_s": float(yaw / trial.elapsed),
                                  "mean_half_step_s": float(np.mean(np.diff([0, *durations]))),
                                  "signed_forward_mm": float(end @ [math.cos(start_heading), math.sin(start_heading)] * 1000),
                                  "upright_cosine": float(trial.env.data.xmat[trial.chassis_id, 8])})
        results[name] = model_results
    return results
