"""Place an MF90 envelope coaxial with each HD-1910 and find what blocks it.

t = 0 at the joint origin (outer face of the 1910 output disc), +t into the servo.
MF90 (datasheet): shaft top at t=0 (spline inside a printed Ø16 output disc), case top at
t=10.2, case bottom at t=32.7; case 22.6 long x 12.2 wide, shaft SHAFT_TO_END mm from the
near end (datasheet drawing 4.9, to be measured). The 1910 spans t=-0.5..29.5.
"""
import sys
from pathlib import Path

import numpy as np
import trimesh
from assembly import link_transforms, shells, servo_frame

SHAFT_TO_END = float(sys.argv[1]) if len(sys.argv) > 1 else 4.9
STRUCT = Path.home() / "local_ai/xgoduck_hardware/structure/V2_STANDARD_"

T, joints = link_transforms()
S = shells(T)

# Match sim shells to printable files by sorted extents and volume.
prints = []
for f in sorted(STRUCT.glob("*.stl")):
    m = trimesh.load(f)
    prints.append((f.name, np.sort(m.extents)[::-1], abs(m.volume)))


def print_file(s):
    e, v = np.sort(s["mesh"].extents)[::-1], s["vol"]
    best = min(prints, key=lambda p: np.abs(p[1] - e).sum() + abs(p[2] - v) / 200)
    ok = np.abs(best[1] - e).max() < 1.0
    return best[0] if ok else f"? (~{best[0]})"


for name in joints:
    origin, axis, servo = servo_frame(T, S, joints, name)
    v = servo["mesh"].vertices - origin
    t = v @ axis
    perp = v - np.outer(t, axis)
    c = perp.mean(axis=0)
    u_dir = c / np.linalg.norm(c)  # from the axis towards the far end of the 1910 case
    w_dir = np.cross(axis, u_dir)
    u_s = perp @ u_dir
    near_1910, far_1910 = -u_s.min(), u_s.max()
    lo_u, hi_u = -SHAFT_TO_END, 22.6 - SHAFT_TO_END
    blockers = {}
    for s in S:
        if s is servo:
            continue
        pts, _ = trimesh.sample.sample_surface_even(s["mesh"], max(200, int(s["mesh"].area * 2)))
        q = pts - origin
        tt, uu, ww = q @ axis, q @ u_dir, q @ w_dir
        m = (uu > lo_u) & (uu < hi_u) & (np.abs(ww) < 6.1) & (tt > 10.2) & (tt < 32.7)
        if m.any():
            blockers[(s["link"], s["idx"])] = (tt[m].min(), tt[m].max(), s)
    print(f"{name}: 1910 case u -{near_1910:.1f}..{far_1910:.1f}; MF90 case u {lo_u:.1f}..{hi_u:.1f}")
    for (link, idx), (a, b, s) in sorted(blockers.items(), key=lambda kv: kv[1][0]):
        print(f"    blocks MF90 case at t {a:5.1f}..{b:5.1f} (overshoot {32.7 - a:4.1f} mm): {link}#{idx} {s['kind']} -> {print_file(s)}")
