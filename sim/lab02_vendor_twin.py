"""Generate a separable v10 physical sensitivity candidate from ROBOTIS part dimensions."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from lab_cad_physics import check_cad_home, coords
from train import LEG_NAMES

AX12A_MASS_KG = .0546
CM530_MASS_KG = .054
AX12A_BOX_XYZ_M = (.032, .040, .050)  # after vendor STEP axes are rotated by +90° about X
CM530_BOX_XYZ_M = (.084, .053, .0252)
AX12A_CENTER_M = (0, -.001, -.0135)  # shaft-centered engineering drawing envelope
IR_SPACING_MM = 29


def mass_box(parent, name, dimensions, center, mass, orientation=None):
    element = ET.SubElement(parent, "geom", name=name, type="box", pos=coords(center),
                            size=coords(np.asarray(dimensions) / 2), mass=coords([mass]),
                            contype="0", conaffinity="0", rgba="0.28 0.32 0.39 1")
    if orientation is not None:
        element.set("quat", coords(np.roll(orientation.as_quat(), 1)))
    return element


def build(source, output):
    tree = ET.parse(source)
    robot = tree.getroot()
    robot.set("model", "Lab-02 v10 geometry + ROBOTIS case dimensions and mass redistribution")
    chassis = robot.find("./worldbody/body[@name='chassis']")
    baseline_frame = chassis.find("geom")
    # Retain the total v10 mass prior until the assembled robot can be weighed.
    # The hip segment lump originally included motor-associated mass.
    hip_transfer = .050
    remainder = float(baseline_frame.get("mass")) + 6*hip_transfer - 6*AX12A_MASS_KG - CM530_MASS_KG
    if remainder <= 0:
        raise ValueError("expected original v10 lumped masses")
    baseline_frame.set("mass", coords([remainder]))
    controller_center = (-.001, 0, .0096)  # prior assembly datum; 132 mm case base relative to 135 mm hip
    case = mass_box(chassis, "CM530_drawing", CM530_BOX_XYZ_M, controller_center, CM530_MASS_KG)
    case.set("rgba", ".78 .80 .83 1")
    print_hip_orientation = Rotation.from_euler("Z", -90, degrees=True) * Rotation.from_euler("X", -90, degrees=True)
    for leg in LEG_NAMES:
        hip = chassis.find(f"./body[@name='{leg}_hip_link']")
        knee = hip.find("body")
        hip_link, knee_link = hip.find("geom"), knee.find("geom")
        for geom, drop in ((hip_link, hip_transfer), (knee_link, AX12A_MASS_KG)):
            mass = float(geom.get("mass")) - drop
            if mass <= 0:
                raise ValueError("expected original v10 link masses")
            geom.set("mass", coords([mass]))
        xyz = np.fromstring(hip.get("pos"), sep=" ")
        mount_deg = 0 if xyz[0] > 0 else 180 if xyz[0] < 0 else np.copysign(90, xyz[1])
        align = Rotation.from_euler("Z", mount_deg, degrees=True) * print_hip_orientation
        mass_box(chassis, f"{leg}_AX12A_hip", AX12A_BOX_XYZ_M, xyz + align.apply(AX12A_CENTER_M), AX12A_MASS_KG, align)
        mass_box(knee, f"{leg}_AX12A_knee", AX12A_BOX_XYZ_M, AX12A_CENTER_M, AX12A_MASS_KG)
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(robot)
    tree.write(output, encoding="utf-8")

    baseline = mujoco.MjModel.from_xml_path(str(source))
    revised = mujoco.MjModel.from_xml_path(str(output))
    checks = (baseline.jnt_axis, revised.jnt_axis, baseline.jnt_pos, revised.jnt_pos,
              baseline.actuator_forcerange, revised.actuator_forcerange, baseline.qpos0, revised.qpos0)
    for before, after in zip(checks[::2], checks[1::2]):
        np.testing.assert_array_equal(before, after)
    initial = mujoco.MjData(baseline)
    current = mujoco.MjData(revised)
    mujoco.mj_forward(baseline, initial)
    mujoco.mj_forward(revised, current)
    np.testing.assert_allclose(initial.xanchor, current.xanchor, atol=1e-9)
    np.testing.assert_allclose(initial.site_xpos, current.site_xpos, atol=1e-9)
    np.testing.assert_allclose(baseline.body_mass.sum(), revised.body_mass.sum(), atol=1e-9)
    return {"source_sha256": sha256(source.read_bytes()).hexdigest(),
            "model_sha256": sha256(output.read_bytes()).hexdigest(), "source_mass_kg": float(baseline.body_mass.sum()),
            "candidate_mass_kg": float(revised.body_mass.sum()), "ax12a_each_kg": AX12A_MASS_KG,
            "cm530_kg": CM530_MASS_KG, "ax12a_xyz_m": AX12A_BOX_XYZ_M, "cm530_xyz_m": CM530_BOX_XYZ_M,
            "source_chassis_mass_kg": float(baseline.body_mass[baseline.body("chassis").id]),
            "candidate_chassis_mass_kg": float(revised.body_mass[revised.body("chassis").id]),
            "same_joint_anchors_and_home_sites": True, **check_cad_home(output, IR_SPACING_MM)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("v10_source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("choose a new model filename")
    results = build(args.v10_source, args.output)
    args.output.with_suffix(".json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(results, indent=2))
