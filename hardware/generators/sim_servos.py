"""MF90 model and sim link meshes with the MF90 build in place of the HD-1910s.

stl/mf90_servo.stl is the MF90 from the datasheet (case, tabs with their slots, gear tower,
spline). For every joint the 1910 shell in the sim link mesh is swapped for frame + MF90 + disc
in the layout the joint uses (open, ankle, neck pivot); the mouth keeps its 1910-shaped dummy.
The modified body shells and head parts replace their sim counterparts (registered as in
head_check.py). Written in metres next to the sim assets as {link}_mf90.stl; the link inertials
stay explicit."""
from pathlib import Path

import numpy as np
import trimesh

import build_mf90 as b
import head_check as hc
from assembly import servo_frame

ASSETS = Path.home() / "local_ai/xgoduck_rl/src/mjlab_microduck/robot/xgoduck/assets"
LAYOUT = {"left_ankle_joint": "ankle", "right_ankle_joint": "ankle", "neck_pitch_joint": "pivot"}
MODIFIED = {"BODY_SHELL_LEFT", "BODY_SHELL_RIGHT", "HEAD_PIT_", "HEAD_YAW_", "HEAD_SERVO_SUPPORT", "HEAD_BOTTOM"}


def mf90_model(shaft_top):
    lv = b.levels(shaft_top)
    servo = b.mf90_envelope(shaft_top) + b.cyl(b.SHAFT_D, lv["tower_top"], lv["shaft_top"], seg=40)
    for u, end in ((b.TAB_HOLE_U[0], b.TAB_U[0]), (b.TAB_HOLE_U[1], b.TAB_U[1])):
        slot = b.box((min(u, end) - 0.01, max(u, end) + 0.01), (-1.0, 1.0), (lv["tab_bottom"] - 1, lv["tab_top"] + 1))
        servo -= b.cyl(2.0, lv["tab_bottom"] - 1, lv["tab_top"] + 1, u, 0, 24) + slot
    return servo


def build(kind):
    if kind == "open":
        top, disc_s, frame = b.THIGH_SHAFT_TOP, 0.0, b.frame(b.THIGH_SHAFT_TOP)
    else:
        top, disc_s = b.ANKLE_SHAFT_TOP, b.ANKLE_DISC_S
        frame = b.ankle_frame(pivot=kind == "pivot")
    return frame + mf90_model(top) + b.output_disc().translate([0, 0, disc_s])


if __name__ == "__main__":
    b.to_trimesh(mf90_model(b.THIGH_SHAFT_TOP)).export(b.OUT / "mf90_servo.stl")
    T, joints, S = hc.T, hc.joints, hc.S
    swaps = {}
    for name, (_, M_reg, _, _) in hc.registered().items():
        if name in MODIFIED:
            mesh = trimesh.load(b.OUT / f"V5_AUDIO_VIDEO_{name}_mf90.stl").apply_transform(M_reg)
            swaps[hc.PAIRS[name]] = mesh
    for name in joints:
        origin, axis, servo = servo_frame(T, S, joints, name)
        c = servo["mesh"].vertices.mean(0) - origin
        u = c - (c @ axis) * axis
        M = b.placement(origin + 3.0 * axis, u / np.linalg.norm(u), -axis)
        swaps[(servo["link"], servo["idx"])] = b.to_trimesh(b.place(build(LAYOUT.get(name, "open")), M))
    for link in sorted({k[0] for k in swaps}):
        parts = [swaps.get((link, s["idx"]), s["mesh"]) for s in S if s["link"] == link]
        mesh = trimesh.util.concatenate(parts)
        F = T[link].copy()
        F[:3, 3] *= 1000.0
        mesh.apply_transform(np.linalg.inv(F))
        mesh.apply_scale(0.001)
        mesh.export(ASSETS / f"{link}_mf90.stl")
        n = sum(1 for k in swaps if k[0] == link)
        print(f"{link}_mf90.stl: {n} part(s) swapped, {len(parts)} parts")
