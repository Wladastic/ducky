"""XgoDuck assembly at q=0 from the sim URDF/meshes: servo shells, joint axes, disc faces.

All output in millimetres, trunk frame. Servo = shell with ~16 cm3 volume (the HD-1910 '2915' CAD part).
"""
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from trimesh.transformations import euler_matrix, translation_matrix

ROBOT = Path.home() / "local_ai/xgoduck_rl/src/mjlab_microduck/robot/xgoduck"


def link_transforms():
    root = ET.parse(ROBOT / "urdf/XGODUCK.urdf").getroot()
    joints = {}
    T = {"trunk_base": np.eye(4)}
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = [float(v) for v in o.get("xyz").split()]
        rpy = [float(v) for v in o.get("rpy").split()]
        joints[j.get("name")] = (j.find("parent").get("link"), j.find("child").get("link"),
                                 translation_matrix(xyz) @ euler_matrix(*rpy, "sxyz"))
    while len(T) < len(joints) + 1:
        for name, (parent, child, M) in joints.items():
            if parent in T and child not in T:
                T[child] = T[parent] @ M
    return T, joints


def shells(T):
    out = []
    for link, M in T.items():
        mesh = trimesh.load(ROBOT / f"assets/{link}.stl")
        mesh.apply_scale(1000.0)
        S = M.copy()
        S[:3, 3] *= 1000.0
        mesh.apply_transform(S)
        for i, p in enumerate(mesh.split(only_watertight=False)):
            vol = abs(p.volume)
            kind = "servo" if 14000 < vol < 17000 else ("bearing" if p.extents.max() < 23 and vol < 1200 else "part")
            out.append(dict(link=link, idx=i, mesh=p, vol=vol, kind=kind))
    return out


def axial_profile(mesh, origin, axis, step=0.5):
    """Max radial extent of the shell per axial slice (mm)."""
    v = mesh.vertices - origin
    t = v @ axis
    r = np.linalg.norm(v - np.outer(t, axis), axis=1)
    bins = np.arange(t.min(), t.max() + step, step)
    idx = np.digitize(t, bins)
    return [(bins[k - 1], r[idx == k].max()) for k in np.unique(idx)]


if __name__ == "__main__":
    T, joints = link_transforms()
    S = shells(T)
    print("shells:", len(S), "servos:", sum(s["kind"] == "servo" for s in S),
          "watertight parts:", sum(s["mesh"].is_watertight for s in S), "/", len(S))
    for name, (parent, child, _) in joints.items():
        F = T[child].copy()
        F[:3, 3] *= 1000.0
        origin, axis = F[:3, 3], F[:3, 2]
        best = None
        for s in S:
            if s["kind"] != "servo" or s["link"] not in (parent, child):
                continue
            c = s["mesh"].vertices.mean(axis=0) - origin
            off = np.linalg.norm(c - (c @ axis) * axis)
            # servo whose disc axis is the joint axis: vertices close to the axis at both ends
            v = s["mesh"].vertices - origin
            t = v @ axis
            r = np.linalg.norm(v - np.outer(t, axis), axis=1)
            near = (r < 8.5).mean()
            if best is None or near > best[0]:
                best = (near, s, off)
        near, s, off = best
        v = s["mesh"].vertices - origin
        t = v @ axis
        print(f"{name:20s} servo in {s['link']:15s} shell#{s['idx']:<2d} axial span {t.min():6.1f}..{t.max():6.1f} mm "
              f"(len {t.max() - t.min():4.1f})  centre off-axis {off:5.1f}")


def servo_frame(T, S, joints, name):
    """Joint origin, unit axis pointing into the servo body, and the servo shell."""
    parent, child, _ = joints[name]
    F = T[child].copy()
    F[:3, 3] *= 1000.0
    origin, axis = F[:3, 3], F[:3, 2]
    cands = []
    for s in S:
        if s["kind"] == "servo" and s["link"] in (parent, child):
            v = s["mesh"].vertices - origin
            t = v @ axis
            r = np.linalg.norm(v - np.outer(t, axis), axis=1)
            cands.append(((r < 8.5).mean(), s))
    s = max(cands, key=lambda c: c[0])[1]
    t = (s["mesh"].vertices - origin) @ axis
    if abs(t.min()) > abs(t.max()):
        axis = -axis
    return origin, axis, s


def obstacles_along_axis(S, origin, axis, servo, radius, t_lo, t_hi):
    """Non-servo shells with vertices inside the cylinder (radius, axial t_lo..t_hi)."""
    hits = []
    for s in S:
        if s is servo:
            continue
        v = s["mesh"].vertices - origin
        t = v @ axis
        r = np.linalg.norm(v - np.outer(t, axis), axis=1)
        m = (r < radius) & (t > t_lo) & (t < t_hi)
        if m.any():
            hits.append((t[m].min(), t[m].max(), s))
    return sorted(hits, key=lambda h: h[0])
