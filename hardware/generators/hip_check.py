"""MF90 at hip yaw and hip roll, checked in the sim assembly (q = 0) with the V5 body shells
registered onto their sim counterparts. Hip roll is swept over the hip yaw travel."""
import numpy as np
import trimesh
from manifold3d import Manifold

import build_mf90 as b
from assembly import link_transforms, shells, servo_frame

T, joints = link_transforms()
S = shells(T)


def manifold(mesh):
    try:
        m = b.to_manifold(mesh)
        return m if m.volume() > 0 else None
    except Exception:
        return None


def servo_placement(name):
    origin, axis, servo = servo_frame(T, S, joints, name)
    c = servo["mesh"].vertices.mean(0) - origin
    u = c - (c @ axis) * axis
    return b.placement(origin + 3.0 * axis, u / np.linalg.norm(u), -axis), servo, origin, axis


def registered_shells():
    out = []
    for name, idx in (("V5_AUDIO_VIDEO_BODY_SHELL_LEFT", 1), ("V5_AUDIO_VIDEO_BODY_SHELL_RIGHT", 22)):
        sim = next(s["mesh"] for s in S if s["link"] == "trunk_base" and s["idx"] == idx)
        part = trimesh.load(b.SRC / f"{name}.stl")
        M, cost = trimesh.registration.mesh_other(part, sim, samples=3000, scale=False, icp_first=20, icp_final=100)
        out.append((name, part.copy().apply_transform(M), cost))
    return out


def overlaps(body, others):
    res = []
    for label, mesh in others:
        m = manifold(mesh)
        if m is not None:
            v = (body ^ m).volume()
            if v > 0.05:
                res.append(f"{label} {v:.1f}")
    return res


if __name__ == "__main__":
    prints = registered_shells()
    for name, mesh, cost in prints:
        print(f"{name}: registered onto sim shell, mean distance {cost:.2f} mm")
    print_others = [(n, m) for n, m, _ in prints]
    for side in ("left", "right"):
        M, servo, origin, axis = servo_placement(f"{side}_hip_yaw_joint")
        env = b.place(b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR), M)
        sim_others = [(f"sim {s['link']}#{s['idx']}", s["mesh"]) for s in S if s is not servo and s["kind"] != "servo"]
        hits = overlaps(env, sim_others + print_others)
        print(f"{side} hip yaw: MF90 (+{b.CLEAR}) vs neighbours: {hits or 'frei'}")

    for side in ("left", "right"):
        M, servo, origin, axis = servo_placement(f"{side}_hip_roll_joint")
        yaw_origin, yaw_axis, _ = servo_frame(T, S, joints, f"{side}_hip_yaw_joint")
        env = b.place(b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR), M)
        trunk = [(f"sim trunk#{s['idx']}", s["mesh"]) for s in S if s["link"] == "trunk_base"] + print_others
        worst = []
        for deg in np.arange(-30, 31, 5):
            R = trimesh.transformations.rotation_matrix(np.radians(deg), yaw_axis, yaw_origin)
            hits = overlaps(env.transform(R[:3, :].tolist()), trunk)
            if hits:
                worst.append(f"{deg:+.0f}: {hits}")
        print(f"{side} hip roll: MF90 swept about the yaw axis -30..+30 deg vs trunk: {worst or 'frei'}")
