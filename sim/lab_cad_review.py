"""Check articulation and render the Lab-01 inspection model beside reference photos."""

import argparse
from collections import Counter
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps

from train import LEG_NAMES, MOTOR_IDS


def verify(model, data):
    mujoco.mj_forward(model, data)
    sites = [model.site(f"{leg}_contact_edge_center").id for leg in LEG_NAMES]
    zero_feet = data.site_xpos[sites].copy()
    np.testing.assert_allclose(zero_feet[:, 2], 0, atol=1e-8)
    moved_mm = {}
    for index, (leg, (hip_id, knee_id)) in enumerate(zip(LEG_NAMES, MOTOR_IDS)):
        hip, knee = (model.joint(f"{leg}_{joint}").id for joint in ("hip", "knee"))
        np.testing.assert_allclose(data.xaxis[hip] @ data.xaxis[knee], 0, atol=1e-8)
        for joint, motor_id in ((hip, hip_id), (knee, knee_id)):
            fixed_hip = data.geom_xpos[model.geom(f"AX12A_hip_ID{hip_id}").id].copy()
            data.qpos[model.jnt_qposadr[joint]] = np.deg2rad(15)
            mujoco.mj_forward(model, data)
            movement = np.linalg.norm(data.site_xpos[sites] - zero_feet, axis=1)
            np.testing.assert_allclose(np.delete(movement, index), 0, atol=1e-8)
            np.testing.assert_allclose(fixed_hip, data.geom_xpos[model.geom(f"AX12A_hip_ID{hip_id}").id])
            assert movement[index] > 0.01, (leg, motor_id, movement[index])
            moved_mm[motor_id] = round(float(movement[index] * 1000), 2)
            data.qpos[:] = 0
            mujoco.mj_forward(model, data)
    counts = Counter(model.geom(i).name.split("_")[0] for i in range(model.ngeom))
    assert model.njnt == 12 and model.nu == 12 and counts["AX12A"] == 12
    print(f"12 joints move independently; HOME contact edges coplanar; +15 degree motion mm by motor: {moved_mm}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("photos", type=Path)
    args = parser.parse_args()
    folder = args.model.parent
    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    verify(model, data)
    variants = (
        ("top", "01-top-ruler.jpg", "TOP | powered HOME"),
        ("right_side", "20261201_184208.jpg", "SIDE"),
        ("front", "20261201_184241.jpg", "FRONT"),
        ("underside", "20261201_184316.jpg", "UNDERSIDE"),
    )
    sheet = Image.new("RGB", (1160, 1460), "#e9edf0")
    draw = ImageDraw.Draw(sheet)
    title = ImageFont.truetype("arial.ttf", 23)
    detail = ImageFont.truetype("arial.ttf", 17)
    draw.text((15, 9), "Lab-01 HOME | CAD and reference photos", fill="#192530", font=title)
    draw.text((15, 39), "Left: CAD hypothesis    Right: reference photo    Views are not camera-registered",
              fill="#3c4b57", font=detail)

    with mujoco.Renderer(model, height=320, width=560) as renderer:
        for row, (camera, source, label) in enumerate(variants):
            y = 68 + row * 347
            renderer.update_scene(data, camera=camera)
            preview = Image.fromarray(renderer.render())
            if camera in ("top", "underside"):
                camera_id = model.camera(camera).id
                basis = data.cam_xmat[camera_id].reshape(3, 3)
                focal = 160 / np.tan(np.deg2rad(model.cam_fovy[camera_id] / 2))
                overlay = ImageDraw.Draw(preview)
                for leg, ids in zip(LEG_NAMES, MOTOR_IDS):
                    for role, motor_id in zip(("hip", "knee"), ids):
                        joint = model.joint(f"{leg}_{role}").id
                        x, yy, z = (data.xanchor[joint] - data.cam_xpos[camera_id]) @ basis
                        pos = (280 - focal * x / z, 160 + focal * yy / z)
                        overlay.text(pos, str(motor_id), anchor="mm", font=detail,
                                     fill="#ffe278" if role == "hip" else "#8de6ff",
                                     stroke_width=2, stroke_fill="#18313f")
            image = ImageOps.exif_transpose(Image.open(args.photos / source))
            if camera == "top":
                w, h = image.size
                image = image.crop((int(w * 0.13), int(h * 0.35), int(w * 0.86), int(h * 0.81)))
            if camera == "underside":
                image = image.transpose(Image.Transpose.ROTATE_90)
            sheet.paste(preview, (10, y + 23))
            photo = ImageOps.contain(image, (560, 320))
            sheet.paste(photo, (590 + (560 - photo.width) // 2, y + 23))
            draw.text((10, y), label, fill="#192530", font=detail)
            draw.text((590, y), source, fill="#192530", font=detail)

    sheet.save(folder / "home-comparison.jpg", quality=92)
    detail_sheet = Image.new("RGB", (1100, 866), "#e9edf0")
    detail_draw = ImageDraw.Draw(detail_sheet)
    detail_draw.text((13, 10), "Lab-01 | CAD revision and reference close-ups", fill="#192530", font=title)
    groups = model.geom_group.copy()
    options = mujoco.MjvOption()
    options.geomgroup[1] = 0
    with mujoco.Renderer(model, height=390, width=530) as renderer:
        for i, (leg, azimuth, elevation, lookat, source, label) in enumerate((
            ("LR", 58, -9, (-0.074, 0.084, 0.093), "20261201_181712.jpg", "ID 9: diagonal cheek and round pivot"),
            ("LR", 55, -4, (-0.094, 0.115, 0.050), "20261201_181712.jpg", "Full 45-degree cut and contact edge"),
        )):
            hip_id, knee_id = MOTOR_IDS[LEG_NAMES.index(leg)]
            for j in range(model.ngeom):
                name = model.geom(j).name
                visible = name.startswith(f"{leg}_") or name.endswith(
                    (f"_ID{hip_id}", f"_ID{knee_id}")
                )
                model.geom_group[j] = 0 if visible else 1
            y = 42 + i * 409
            cam = mujoco.MjvCamera()
            cam.lookat[:] = lookat
            cam.distance = 0.27
            cam.azimuth = azimuth
            cam.elevation = elevation
            renderer.update_scene(data, camera=cam, scene_option=options)
            detail_sheet.paste(Image.fromarray(renderer.render()), (10, y + 19))
            photo = ImageOps.exif_transpose(Image.open(args.photos / source))
            if source == "20261201_181712.jpg":
                w, h = photo.size
                if i == 0:
                    box = (0.32, 0.28, 1, 0.78)
                else:
                    box = (0.30, 0.56, 0.69, 0.96)
                photo = photo.crop(tuple(int(value * length) for value, length in zip(box, (w, h, w, h))))
            photo = ImageOps.contain(photo, (530, 390))
            detail_sheet.paste(photo, (550 + (530 - photo.width) // 2, y + 19))
            detail_draw.text((10, y), label, fill="#192530", font=detail)
            detail_draw.text((550, y), source, fill="#192530", font=detail)
    model.geom_group[:] = groups
    detail_sheet.save(folder / "bracket-foot-comparison.jpg", quality=92)

    camera = mujoco.MjvCamera()
    camera.lookat[:] = (0, 0, 0.08)
    camera.distance = 0.64
    camera.azimuth = 135
    camera.elevation = -25
    frames = []
    with mujoco.Renderer(model, height=440, width=650) as renderer:
        for phase in np.linspace(0, 2 * np.pi, 36, endpoint=False):
            data.qpos[::2] = np.deg2rad(14) * np.cos(phase) * np.array([1, -1, 1, -1, 1, -1])
            data.qpos[1::2] = np.deg2rad(-18) * np.maximum(0, np.sin(phase) * np.array([1, -1, 1, -1, 1, -1]))
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=camera)
            frame = Image.fromarray(renderer.render())
            ImageDraw.Draw(frame).text((12, 12), "Joint motion preview | fixed chassis", fill="white", font=detail)
            frames.append(frame)
    frames[0].save(folder / "joint-preview.gif", save_all=True, append_images=frames[1:], duration=75, loop=0)


if __name__ == "__main__":
    main()
