"""Which end of each 1910 is the driven one? The output disc (4 screws on PCD 12) bolts to a part with
four holes there; the far end of the 1910 sits in a plain round hole. For both ends of every 1910 shell
in the sim (CAD) assembly, rays run outward along the axis at the 4 screw positions (45 deg + k*90) and
at 4 positions between them; free path in mm until the first non-servo part (inf = nothing)."""
import numpy as np
import trimesh

import build_mf90 as b
from assembly import link_transforms, shells, servo_frame

T, joints = link_transforms()
S = shells(T)
world = trimesh.util.concatenate([s["mesh"] for s in S if s["kind"] != "servo"])


def free(p, d):
    locs, _, _ = world.ray.intersects_location([p], [d])
    return np.linalg.norm(locs - p, axis=1).min() if len(locs) else np.inf


for name in joints:
    origin, axis, servo = servo_frame(T, S, joints, name)
    t = (servo["mesh"].vertices - origin) @ axis
    c = servo["mesh"].vertices.mean(0) - origin
    u = c - (c @ axis) * axis
    u /= np.linalg.norm(u)
    w = np.cross(axis, u)
    out = []
    for label, t_end, d in (("disc side (my placement)", t.min(), -axis), ("far side", t.max(), axis)):
        rows = []
        for k in range(8):
            a = np.pi / 4 * k
            p = origin + axis * t_end + 6.0 * (np.cos(a) * u + np.sin(a) * w) - d * 0.5
            rows.append(free(p, d))
        holes, between = rows[1::2], rows[0::2]
        out.append(f"{label}: screws {np.round(holes, 1)} between {np.round(between, 1)}")
    print(f"{name:22s} t {t.min():6.1f}..{t.max():5.1f} | " + " | ".join(out))
