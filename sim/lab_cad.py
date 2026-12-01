"""Make a photo-matched static STEP assembly for the Lab-01 hexapod."""

import argparse
from itertools import combinations
import json
import math
from pathlib import Path

import cadquery as cq


# HOME photo suggests about 10 mm from an end case to the middle case.
END_HIP_X = 64.5
LEGS = (
    ("LF", 16, 6, END_HIP_X, 60, 56), ("LM", 12, 1, 0, 82.5, 90), ("LR", 5, 9, -END_HIP_X, 60, 124),
    ("RR", 4, 14, -END_HIP_X, -60, -124), ("RM", 11, 10, 0, -82.5, -90), ("RF", 2, 3, END_HIP_X, -60, -56),
)
def home_legs(skeleton=None):
    if skeleton is None:
        return LEGS
    measured = json.loads(skeleton.read_text(encoding="utf-8"))["knee_case_proxy_symmetric_left_yaw_deg"]
    front, _, rear = (round(value) for value in measured)
    directions = (front, 90, rear, -rear, -90, -front)
    return tuple((*leg[:-1], angle) for leg, angle in zip(LEGS, directions))


SOURCE_ORIGIN = (0, 0, 0)
HIP_HEIGHT = 135
CHASSIS_LENGTH = 116
MOTOR_SHORT_FACE = 32
# Keep the measured-pose estimate while revising the shape below the motor.
KNEE_HEIGHT = math.sqrt(120**2 - 20**2)
FOOT_TOP = KNEE_HEIGHT - 38.5
CONTACT_EDGE_X = 12
SHANK_HALF_WIDTH = 14.5


def box(size, center):
    return cq.Workplane("XY").box(*size).val().translate(center)


def cylinder(radius, length, start, direction):
    return cq.Solid.makeCylinder(radius, length, cq.Vector(*start), cq.Vector(*direction))


def bracket(*, gray=False):
    """Approximate the FP04-F2 photo with a transverse cylindrical pivot."""
    # Reserve space for the 21 mm horn-side envelope and the 3 mm cheeks.
    cheek_offset = 22.6
    bridge_width = 2 * cheek_offset + 3
    if gray:
        shape = box((8, bridge_width, 4), (-16, 0, 33))
    else:
        # With the end-mounted cases, the inboard surface of this bridge
        # passes the case corner during hip sweep.
        shape = box((30, bridge_width, 4), (0, 0, 22.2))
    for side in (-1, 1):
        y = side * cheek_offset
        if gray:
            # The gray cheek runs diagonally to the round boss in photo 181712.
            # Its straight sides are tangent to the R14 boss at +/-45 degrees.
            tangent = 14 / math.sqrt(2)
            outline = [(-20, 34), (2 * tangent - 34, 34),
                       (tangent, tangent), (-tangent, -tangent),
                       (-20, 20 - 2 * tangent)]
            cheek = cq.Workplane("XZ").polyline(outline).close().extrude(1.5, both=True).val()
            cheek = cheek.translate((0, y, 0))
        else:
            cheek = box((28, 3, 22), (0, y, 11))
        cheek = cheek.fuse(
            cylinder(14, 3, (0, y - 1.5, 0), (0, 1, 0))
        )
        for x, z, radius in ((0, 0, 5), (8, 0, 1.1), (-8, 0, 1.1), (0, 8, 1.1), (0, -8, 1.1)):
            cheek = cheek.cut(cylinder(radius, 5, (x, y - 2.5, z), (0, 1, 0)))
        shape = shape.fuse(cheek)
    if gray:
        shape = shape.fuse(box((4, 25, 13), (-18, 0, 30.5)))
        for y in (-7, 7):
            shape = shape.cut(cylinder(1.1, 6, (-21, y, HIP_HEIGHT + 18 - KNEE_HEIGHT), (1, 0, 0)))
    else:
        shape = shape.cut(box((10, 13, 6), (0, 0, 22.2)))
        for x in (-9, 9):
            for y in (-12, -4, 4, 12):
                shape = shape.cut(cylinder(1.1, 6, (x, y, 19.2), (0, 0, 1)))
    return shape.clean()


def home_ground_shift(knee_angle_deg):
    angle = math.radians(knee_angle_deg)
    return CONTACT_EDGE_X * math.sin(angle) + KNEE_HEIGHT * (math.cos(angle) - 1)


def official_motor(reference):
    """Place the ROBOTIS native shaft origin into the photo assembly's X/Y/Z convention."""
    shape = cq.importers.importStep(str(reference)).val()
    bounds = shape.BoundingBox()
    if (not shape.isValid() or len(shape.Solids()) < 2 or abs(bounds.xlen - 32) > .1
            or abs(bounds.ylen - 50) > .1 or abs(bounds.zlen - 40) > .1
            or abs(bounds.ymax - 11.5) > .1):
        raise ValueError("unexpected ROBOTIS AX-12A STEP axes or dimensions")
    return shape.rotate(SOURCE_ORIGIN, (1, 0, 0), 90)


def cm530_case():
    # Drawing dimensions are exact here. Fillet radius is a visual approximation.
    case = cq.Workplane("XY").box(84, 53, 25.2).edges("|Z").fillet(1.4).val()
    for x in (-36, 36):
        for y in (-24, 24):
            case = case.cut(cylinder(1.1, 30, (x, y, -15), (0, 0, 1)))
    return case.clean()


def assembly(reference, home_knee_deg=0, legs=LEGS, *, robotis=False):
    motor = official_motor(reference) if robotis else cq.importers.importStep(str(reference)).val()
    basis = motor.BoundingBox()
    if not motor.isValid() or abs(basis.xlen - 32) > 0.01 or abs(basis.zlen - 50) > 0.01:
        raise ValueError("Unexpected AX-12A reference geometry")
    # Reference horn axis is parallel to Y, 11.5 mm below the 50 mm envelope top.
    if not robotis:
        motor = motor.translate((0, 0, -38.5))
    # The reference is 37 mm deep. The manufacturer drawing shows a 40 mm
    # envelope. Add a separate rear envelope marker, rather than scaling holes.
    rear_marker = cylinder(8, 3, (0, 16, 0), (0, 1, 0))
    hip_motor = motor.rotate(SOURCE_ORIGIN, (1, 0, 0), -90).rotate(SOURCE_ORIGIN, (0, 0, 1), -90)
    hip_rear = rear_marker.rotate(SOURCE_ORIGIN, (1, 0, 0), -90).rotate(SOURCE_ORIGIN, (0, 0, 1), -90)
    knee_fork = bracket(gray=True)
    hip_fork = bracket().rotate(SOURCE_ORIGIN, (1, 0, 0), -90).rotate(SOURCE_ORIGIN, (0, 0, 1), -90)
    ground_shift = home_ground_shift(home_knee_deg)
    frame = cq.Assembly(name="CM530_Lab01_photo_fit")
    dark = cq.Color(0.15, 0.17, 0.2)
    light = cq.Color(0.82, 0.84, 0.85)
    uncertain = cq.Color(0.71, 0.57, 0.36)
    pad_color = cq.Color(0.28, 0.28, 0.28)
    gray = cq.Color(0.56, 0.59, 0.62)
    # The white adapter ends at X=40, against the gray fork's vertical flange.
    connector = box((21, 25, 4), (29.5, 0, HIP_HEIGHT + 18))
    for y in (-7, 7):
        connector = connector.cut(cylinder(1.1, 6, (35, y, HIP_HEIGHT + 18), (1, 0, 0)))
    nuts = cq.Workplane("YZ").pushPoints([(-7, HIP_HEIGHT + 18), (7, HIP_HEIGHT + 18)])
    nuts = nuts.polygon(6, 4.4).extrude(2).val().translate((44, 0, 0))
    # The straight side bands touch the motor cases; the cases extend
    # vertically past both edges of each band. About one motor short
    # face of every end case overlaps the chassis in plan view.
    chassis = box((CHASSIS_LENGTH, 80, 15), (0, 0, 117.5 + ground_shift))
    for side in (-1, 1):
        riser = box((CHASSIS_LENGTH, 2, 8), (0, side * 39, 128 + ground_shift))
        band = box((CHASSIS_LENGTH, 6, 10), (0, side * 41, HIP_HEIGHT + ground_shift))
        chassis = chassis.fuse(riser, band)
    frame.add(chassis.clean(), name="chassis_photo_envelope", color=light)
    if robotis:
        frame.add(cm530_case().translate((-1, 0, 144.6 + ground_shift)), name="CM530_drawing_case", color=light)
    else:
        frame.add(box((74, 54, 23), (-1, 0, 143.5 + ground_shift)), name="CM530_photo_envelope", color=light)
    frame.add(box((66, 37, 18), (-3, 0, 101 + ground_shift)), name="battery_photo_envelope", color=uncertain)
    for side in (-1, 1):
        frame.add(box((21, 17, 24), (65, side * 14.5, 97 + ground_shift)),
                  name=f"IR_photo_envelope_{side:+}", color=dark)

    # The full 45-degree end face reaches the ground along its outer edge.
    edge = CONTACT_EDGE_X
    outline = [(-edge, FOOT_TOP), (edge, FOOT_TOP), (edge, 0), (-edge, 2 * edge)]
    foot = cq.Workplane("XZ").polyline(outline).close().extrude(SHANK_HALF_WIDTH, both=True).val()
    pocket = cq.Workplane("XZ").polyline([(-14, 30), (1.5, 14.5), (1.5, 42), (-14, 42)])
    foot = foot.cut(pocket.close().extrude(11.5, both=True).val()).clean()
    pad = foot.intersect(box((1.5, 18, 14), (edge - 0.75, 0, 7)))
    foot = foot.cut(pad).clean()
    assembled_foot = foot.fuse(pad).clean()
    ground_edges = [line for line in assembled_foot.Edges()
                    if abs(line.BoundingBox().zmin) < 1e-7 and abs(line.BoundingBox().zmax) < 1e-7]
    if len(ground_edges) != 1 or abs(ground_edges[0].Length() - 2 * SHANK_HALF_WIDTH) > 1e-7:
        raise ValueError("Shank must meet the HOME plane along one full-width edge")
    for leg, hip_id, knee_id, x, y, yaw in legs:
        # Middle cases meet the chassis on their short faces. End cases run
        # parallel to its long edges, with the horn toward the respective end.
        mount_yaw = 0 if x > 0 else 180 if x < 0 else math.copysign(90, y)
        components = (
            (hip_motor, (0, 0, HIP_HEIGHT), f"AX12A_hip_ID{hip_id}", dark),
            (hip_rear, (0, 0, HIP_HEIGHT), f"hip_rear_envelope_ID{hip_id}", uncertain),
            (hip_fork, (0, 0, HIP_HEIGHT), f"{leg}_hip_fork_photo_fit", light),
            (connector, SOURCE_ORIGIN, f"{leg}_connector_photo_fit", light),
            (knee_fork, (60, 0, KNEE_HEIGHT), f"{leg}_knee_F2_candidate", gray),
            (nuts, SOURCE_ORIGIN, f"{leg}_bracket_nuts_photo_fit", pad_color),
            (motor, (60, 0, KNEE_HEIGHT), f"AX12A_knee_ID{knee_id}", dark),
            (rear_marker, (60, 0, KNEE_HEIGHT), f"knee_rear_envelope_ID{knee_id}", uncertain),
            (foot, (60, 0, 0), f"{leg}_white_foot_photo_fit", light),
            (pad, (60, 0, 0), f"{leg}_edge_contact_pad", pad_color),
        )
        for part, offset, label, color in components:
            if robotis and (part is rear_marker or part is hip_rear):
                continue
            angle = mount_yaw if part is hip_motor or part is hip_rear else yaw
            shape = part.translate(offset)
            if home_knee_deg and any(part is item for item in (motor, rear_marker, foot, pad)):
                pivot = (60, 0, KNEE_HEIGHT)
                shape = shape.rotate(pivot, (60, 1, KNEE_HEIGHT), home_knee_deg)
            shape = shape.rotate(SOURCE_ORIGIN, (0, 0, 1), angle).translate((x, y, 0))
            if ground_shift:
                shape = shape.translate((0, 0, ground_shift))
            if not shape.isValid():
                raise ValueError(f"Invalid solid in {label}")
            frame.add(shape, name=label, color=color)
    return frame


def render(frame, output):
    from vtkmodules.vtkCommonCore import vtkPoints
    from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkPolyData
    from vtkmodules.vtkIOImage import vtkPNGWriter
    import vtkmodules.vtkRenderingOpenGL2  # noqa: F401
    from vtkmodules.vtkRenderingCore import (vtkActor, vtkPolyDataMapper, vtkRenderer,
                                             vtkRenderWindow, vtkWindowToImageFilter)

    scene = vtkRenderer()
    scene.SetBackground(0.96, 0.97, 0.99)
    window = vtkRenderWindow()
    window.SetOffScreenRendering(True)
    window.SetSize(1250, 900)
    window.AddRenderer(scene)
    for component in frame.children:
        vertices, triangles = component.obj.tessellate(0.35)
        points = vtkPoints()
        for vert in vertices:
            points.InsertNextPoint(*vert.toTuple())
        faces = vtkCellArray()
        for triangle in triangles:
            faces.InsertNextCell(3)
            for index in triangle:
                faces.InsertCellPoint(index)
        data = vtkPolyData()
        data.SetPoints(points)
        data.SetPolys(faces)
        painter = vtkPolyDataMapper()
        painter.SetInputData(data)
        actor = vtkActor()
        actor.SetMapper(painter)
        actor.GetProperty().SetColor(*component.color.toTuple()[:3])
        actor.GetProperty().SetInterpolationToPhong()
        scene.AddActor(actor)
    camera = scene.GetActiveCamera()
    camera.SetPosition(510, -610, 495)
    camera.SetFocalPoint(0, 0, 75)
    camera.SetViewUp(0, 0, 1)
    camera.ParallelProjectionOn()
    camera.SetParallelScale(174)
    scene.ResetCameraClippingRange()
    window.Render()
    capture = vtkWindowToImageFilter()
    capture.SetInput(window)
    capture.Update()
    writer = vtkPNGWriter()
    writer.SetInputConnection(capture.GetOutputPort())
    writer.SetFileName(str(output))
    writer.Write()
    window.Finalize()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("motor_step", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--home-knee-deg", type=float, default=0)
    parser.add_argument("--home-skeleton", type=Path)
    args = parser.parse_args()
    if not -45 < args.home_knee_deg < 45:
        parser.error("HOME knee angle must be between -45 and +45 degrees")
    args.output.mkdir(parents=True, exist_ok=True)
    legs = home_legs(args.home_skeleton)
    frame = assembly(args.motor_step, args.home_knee_deg, legs)
    motors = [part for part in frame.children if part.name.startswith("AX12A_")]
    feet = [part for part in frame.children if part.name.endswith("_edge_contact_pad")]
    if len(motors) != 12 or len(feet) != 6 or any(abs(foot.obj.BoundingBox().zmin) > 1e-6 for foot in feet):
        raise ValueError("Assembly must have twelve motor bodies and six coplanar contact edges")
    parts = {part.name: part.obj for part in frame.children}
    chassis = parts["chassis_photo_envelope"]
    mount_height = HIP_HEIGHT + home_ground_shift(args.home_knee_deg)
    half_length = CHASSIS_LENGTH / 2
    housing_bounds = {-1: [], 1: []}
    for leg, hip_id, _, x, y, _ in legs:
        case = parts[f"AX12A_hip_ID{hip_id}"]
        bounds = case.BoundingBox()
        inside = bounds.ymin if y > 0 else -bounds.ymax
        overlap = min(half_length, bounds.xmax) - max(-half_length, bounds.xmin)
        housing_bounds[int(math.copysign(1, y))].append((bounds.xmin, bounds.xmax))
        if (abs(inside - 44) > 1e-6 or case.distance(chassis) > 1e-6
                or case.intersect(chassis).Volume() > 0.01
                or abs(overlap - MOTOR_SHORT_FACE) > 1e-6
                or (x and abs(bounds.xlen - overlap - 18) > 1e-6)
                or bounds.zmin >= mount_height - 5 or bounds.zmax <= mount_height + 5
                or (bounds.xlen > bounds.ylen) != bool(x)):
            raise ValueError(f"Invalid side mount for {leg} hip ID {hip_id}")
    gaps = [right[0] - left[1] for row in housing_bounds.values()
            for left, right in zip(sorted(row), sorted(row)[1:])]
    if min(gaps) <= 0:
        raise ValueError("Adjacent hip cases must have a gap")
    print(f"End mount overlap: 32 mm, overhang: 18 mm. Adjacent case gap: {min(gaps):.1f} mm.")
    for first, second in combinations(motors, 2):
        if first.obj.intersect(second.obj).Volume() > 0.01:
            raise ValueError(f"Motor housings overlap: {first.name} and {second.name}")
    model = args.output / "lab01-cad-assembly.step"
    frame.export(str(model))
    reimported = cq.importers.importStep(str(model)).val()
    if not reimported.isValid():
        raise ValueError("STEP round-trip produced invalid solids")
    render(frame, args.output / "lab01-cad-preview.png")
    print(f"STEP reload OK: {len(reimported.Solids())} solids; {len(motors)} motors; {len(feet)} coplanar contact edges")


if __name__ == "__main__":
    main()
