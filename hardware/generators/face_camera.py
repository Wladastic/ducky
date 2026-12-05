"""FACE_CAMERA with a real camera (22.11.). Luwu's V5 part is a dummy: plate behind the eye + a solid pupil cylinder.
Here the pupil becomes a thin tube that holds the OV3660 module of the ESP32-S3-CAM (on its 21 mm flex) inside the
EYE ring: the lens is the pupil. Assembly frame (mm): x forward, y left, z up; the STL keeps Luwu's own frame.

  - module 8.5 x 8.5 (assumed, the common OV size), lens barrel 7 mm
  - 22.11. (second print): the flex (TY-OV3660 V3.0, "21 mm") only reaches ~5 mm out of the board's connector, module +
    lens ~7 mm on top (measured: 12 mm connector to lens front). The first version (module back at x 86.4) was
    7 mm out of reach. Now: connector front x 74.6, module back at x 79.1 (0.5 mm slack), lens front x 86.1;
    the EYE ring (inside 15 mm, front at x 103.1) then gives ~48 deg instead of ~68
  - the module goes in from behind through the plate (12.3 bore) into a square seat with a front lip (7.4 hole for the
    lens, chamfered); in front of the lip the bore opens again, the lens sits inside the pupil tube; a drop of glue
  - tube outside 14.6 from the plate up to the EYE ring (x 86.4)
  .venv/bin/python face_camera.py   (writes stl/V5_AUDIO_VIDEO_FACE_CAMERA_mf90.stl, png/face_camera.png)"""
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold

import build_mf90 as b
from build_mf90 import box

AXIS = (0.0, 107.9)  # (y, z) of the old pupil
PLATE_BACK, PLATE_FRONT = 75.9, 77.6
MOD = 8.5
SEAT = MOD + 0.25
CONNECTOR_X, FLEX_REACH = 74.6, 4.5  # board's flex connector front (electronics_case_v210 head board); flex ~5 mm
CAM_BACK = CONNECTOR_X + FLEX_REACH  # module back face (flex side)
BODY, LENS_H = 3.0, 4.0  # square body depth, lens on top: 7 mm module + lens
TUBE_END = 86.4  # where the EYE ring starts
LENS_D = 7.0
LIP_T = 1.0
TUBE_OD, EYE_OD, BORE = 14.6, 13.9, 12.3  # in the EYE ring the tube keeps the old pupil's 13.9
EYE_FRONT = 103.1


def x_cyl(d, x0, x1, seg=72):
    return Manifold.cylinder(x1 - x0, d / 2, d / 2, seg).rotate([0, 90, 0]).translate([x0, AXIS[0], AXIS[1]])


def original():
    """Luwu's FACE_CAMERA in the assembly frame, and the matrix back to its STL frame."""
    s = trimesh.load(b.HERE / "assembly" / "ducky_v2_10.glb")
    T, g = s.graph["FACE_CAMERA"]
    m = s.geometry[g].copy().apply_transform(T).apply_scale(1000)
    src = trimesh.load(Path.home() / "local_ai/xgoduck_hardware/structure/V5_AUDIO_VIDEO_/V5_AUDIO_VIDEO_FACE_CAMERA.stl")
    # the GLB holds the placed copy (vertices merged on export): register STL -> assembly frame, must be exact
    M, cost = trimesh.registration.mesh_other(src, m, samples=3000, scale=False, icp_first=20, icp_final=100)
    d = trimesh.proximity.closest_point(m, src.copy().apply_transform(M).sample(2000, seed=0))[1]
    assert d.max() < 0.1, d.max()  # the GLB stores float32 metres
    return m, M


def build():
    m, M = original()
    part = b.to_manifold(m)
    part -= box((PLATE_FRONT, 110.0), (-12.0, 12.0), (AXIS[1] - 12.0, AXIS[1] + 12.0))  # the solid pupil off
    lip_front = CAM_BACK + BODY + LIP_T
    part += x_cyl(TUBE_OD, PLATE_FRONT - 0.5, TUBE_END)
    part -= x_cyl(BORE, PLATE_BACK - 1.0, CAM_BACK)  # through the plate: the module goes in from behind
    part -= x_cyl(BORE, lip_front + 0.8 - 0.01, TUBE_END + 1.0)  # in front of the lip: open again round the lens
    part -= box((CAM_BACK - 0.01, CAM_BACK + BODY), (AXIS[0] - SEAT / 2, AXIS[0] + SEAT / 2),
                (AXIS[1] - SEAT / 2, AXIS[1] + SEAT / 2))
    part -= x_cyl(LENS_D + 0.4, CAM_BACK + BODY - 0.01, lip_front + 1.0)
    # chamfer the lip's front edge so it does not shade the lens
    part -= Manifold.cylinder(0.8, (LENS_D + 0.4) / 2, (LENS_D + 0.4) / 2 + 0.8, 72).rotate([0, 90, 0]) \
        .translate([lip_front - 0.8 + 0.001, AXIS[0], AXIS[1]])
    return part, M


def main():
    from electronics_case_v210 import head_components
    part, M = build()
    s = trimesh.load(b.HERE / "assembly" / "ducky_v2_10.glb")
    report = []
    for n in ("EYE", "FACE", "HEAD_SERVO_SUPPORT", "NONE_28", "frame_mouth"):
        T, g = s.graph[n]
        other = b.to_manifold(s.geometry[g].copy().apply_transform(T).apply_scale(1000))
        report.append(f"vs {n}: {(part ^ other).volume():.2f} mm3")
    board = [x for i, _, x in head_components() if i == "esp32s3cam"][0]
    report.append(f"vs head board: {(part ^ board).volume():.2f} mm3")
    lens_front = CAM_BACK + BODY + LENS_H
    eye_r = 7.5
    report.append(f"field of view through the EYE ring ~{2 * np.degrees(np.arctan(eye_r / (EYE_FRONT - lens_front))):.0f} deg "
                  f"(lens front x {lens_front:.1f}); flex from the connector to the module back {CAM_BACK - CONNECTOR_X:.1f} mm")
    out = b.to_trimesh(part).apply_transform(np.linalg.inv(M))
    out.export(b.HERE / "stl" / "V5_AUDIO_VIDEO_FACE_CAMERA_mf90.stl")
    report.append(b.check("FACE_CAMERA (STL frame)", out))
    print("\n".join(report))
    render(part, s)


def render(part, s):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from render import draw, style
    fig, axs = plt.subplots(1, 2, figsize=(14, 6))
    items = [(b.to_trimesh(part), "#e0a030", "FACE_CAMERA (new)")]
    for n, c in (("EYE", "#888888"), ("FACE", "#4a90d9")):
        T, g = s.graph[n]
        items.append((s.geometry[g].copy().apply_transform(T).apply_scale(1000), c, n))
    cam = box((CAM_BACK, CAM_BACK + BODY), (-MOD / 2, MOD / 2), (AXIS[1] - MOD / 2, AXIS[1] + MOD / 2))
    cam += x_cyl(LENS_D, CAM_BACK + BODY, CAM_BACK + BODY + LENS_H)
    items.append((b.to_trimesh(cam), "#2e9e5b", "OV3660"))
    for m, c, lab in items:
        draw(axs[0], m, [0, 0, 0], [0, 1, 0], [0, 2], c, lab)
        draw(axs[1], m, [0, 0, AXIS[1]], [0, 0, 1], [0, 1], c)
    style(axs[0], "side, y = 0", "x", "z"); style(axs[1], f"top, z = {AXIS[1]}", "x", "y")
    for ax in axs:
        ax.set_xlim(70, 108)
    axs[0].set_ylim(88, 128)
    axs[0].legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(b.HERE / "png" / "face_camera.png", dpi=80)


if __name__ == "__main__":
    main()
