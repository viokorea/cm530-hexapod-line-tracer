"""Export the Lab-01 CAD assembly as an articulated MuJoCo inspection model."""

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from lab_cad import CONTACT_EDGE_X, HIP_HEIGHT, KNEE_HEIGHT, LEGS, SOURCE_ORIGIN, assembly, home_ground_shift, home_legs


def coords(values, scale=1):
    return " ".join(f"{value * scale:.9g}" for value in values)


def export(reference, output, home_knee_deg=0, skeleton=None, *, robotis=False):
    output.mkdir(parents=True, exist_ok=True)
    meshes = output / "meshes"
    meshes.mkdir(exist_ok=True)
    version = "photo skeleton v10" if skeleton else "clearance v9"
    if robotis:
        version += " + ROBOTIS housings"
    robot = ET.Element("mujoco", model=f"Lab-01 CAD - {version} - HOME knee {home_knee_deg:g} deg")
    ET.SubElement(robot, "compiler", angle="degree", meshdir="meshes", inertiafromgeom="false")
    ET.SubElement(robot, "option", gravity="0 0 0")
    vis = ET.SubElement(robot, "visual")
    ET.SubElement(vis, "global", offwidth="1200", offheight="900", azimuth="132", elevation="-28")
    ET.SubElement(vis, "map", znear="0.005", zfar="5")
    assets = ET.SubElement(robot, "asset")
    world = ET.SubElement(robot, "worldbody")
    ET.SubElement(world, "light", pos="0.0 -0.2 0.8", dir="0 0 -1", directional="true")
    for name, pos, axes in (
        ("top", "0 0 0.50", "0 -1 0 1 0 0"),
        ("right_side", "0 -0.43 0.080", "1 0 0 0 0 1"),
        ("underside", "0 0 -0.36", "0 1 0 1 0 0"),
        ("front", "0.42 0 0.080", "0 1 0 0 0 1"),
    ):
        ET.SubElement(world, "camera", name=name, pos=pos, xyaxes=axes, fovy="46")
    chassis = ET.SubElement(world, "body", name="chassis", pos=coords((0, 0, home_ground_shift(home_knee_deg)), 0.001))
    actuators = ET.SubElement(robot, "actuator")
    keyframes = ET.SubElement(robot, "keyframe")
    zeros = coords([0] * (2 * len(LEGS)))
    ET.SubElement(keyframes, "key", name="HOME", qpos=zeros, ctrl=zeros)
    locations = {}

    legs = home_legs(skeleton)
    for leg, hip_id, knee_id, x, y, yaw in legs:
        hip_center = (x, y, HIP_HEIGHT)
        yaw_rad = math.radians(yaw)
        knee_center = (x + 60 * math.cos(yaw_rad), y + 60 * math.sin(yaw_rad), KNEE_HEIGHT)
        hip = ET.SubElement(chassis, "body", name=f"{leg}_hip_link",
                            pos=coords(hip_center, 0.001), euler=f"0 0 {yaw}")
        knee = ET.SubElement(hip, "body", name=f"{leg}_knee_link",
                             pos=coords((60, 0, KNEE_HEIGHT - HIP_HEIGHT), 0.001),
                             euler=f"0 {home_knee_deg:g} 0")
        for node, tag, angle, axis in ((hip, "hip", 35, "0 0 1"), (knee, "knee", 30, "0 1 0")):
            name = f"{leg}_{tag}"
            ET.SubElement(node, "inertial", pos="0 0 0", mass="0.08", diaginertia="0.00008 0.00008 0.00008")
            ET.SubElement(node, "joint", name=name, axis=axis, range=f"-{angle} {angle}", damping="0.12")
            radians = math.radians(angle)
            ET.SubElement(actuators, "position", name=f"{name}_preview", joint=name, kp="5",
                          ctrlrange=f"{-radians:.9g} {radians:.9g}")
        for label in (f"{leg}_hip_fork_photo_fit", f"{leg}_connector_photo_fit",
                      f"{leg}_knee_F2_candidate", f"{leg}_bracket_nuts_photo_fit"):
            locations[label] = (hip, hip_center, yaw)
        for label in (f"AX12A_knee_ID{knee_id}", f"knee_rear_envelope_ID{knee_id}",
                      f"{leg}_white_foot_photo_fit", f"{leg}_edge_contact_pad"):
            locations[label] = (knee, knee_center, yaw)
        ET.SubElement(knee, "site", name=f"{leg}_contact_edge_center",
                      pos=coords((CONTACT_EDGE_X, 0, -KNEE_HEIGHT), 0.001), size="0.0015", rgba="0.3 0.6 0.8 0")

    for part in assembly(reference, legs=legs, robotis=robotis).children:
        parent, center, yaw = locations.get(part.name, (chassis, SOURCE_ORIGIN, 0))
        local = part.obj.translate(tuple(-axis for axis in center))
        if yaw:
            local = local.rotate(SOURCE_ORIGIN, (0, 0, 1), -yaw)
        label = part.name.replace("+", "p")
        filename = f"{label}.stl"
        local.exportStl(str(meshes / filename), tolerance=0.28, angularTolerance=0.2)
        ET.SubElement(assets, "mesh", name=label, file=filename, scale="0.001 0.001 0.001")
        ET.SubElement(parent, "geom", name=label, type="mesh", mesh=label,
                      rgba=coords(part.color.toTuple()), contype="0", conaffinity="0")

    target = output / ("robotis-articulated.xml" if robotis else "lab01-articulated.xml")
    ET.indent(robot)
    ET.ElementTree(robot).write(target, encoding="utf-8")
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("motor_step", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--home-knee-deg", type=float, default=0)
    parser.add_argument("--home-skeleton", type=Path)
    parser.add_argument("--robotis", action="store_true", help="use ROBOTIS shaft-centered AX-12A STEP and CM-530 drawing")
    args = parser.parse_args()
    if not -45 < args.home_knee_deg < 45:
        parser.error("HOME knee angle must be between -45 and +45 degrees")
    print(export(args.motor_step, args.output, args.home_knee_deg, args.home_skeleton, robotis=args.robotis))
