"""Play between each 1910-sized frame and the parts around it (sim CAD parts = the V5 print parts,
q = 0): rays from the frame centre along +-u, +-w at several depths s. Gap = wall distance minus
the frame half size; ~0 means a pocket made to the exact 1910 size."""
import numpy as np
import trimesh

import build_mf90 as b
from assembly import link_transforms, shells, servo_frame

T, joints = link_transforms()
S = shells(T)
U0, HALF = 7.5, {"+u": 17.0, "-u": 17.0, "+w": 10.0, "-w": 10.0}
for name in joints:
    origin, axis, servo = servo_frame(T, S, joints, name)
    c = servo["mesh"].vertices.mean(0) - origin
    u = c - (c @ axis) * axis
    M = b.placement(origin + 3.0 * axis, u / np.linalg.norm(u), -axis)
    world = trimesh.util.concatenate([s["mesh"] for s in S if s is not servo])
    rows = []
    for s in (-2.0, -8.0, -15.0, -21.0):
        start = (M @ np.array([U0, 0, s, 1.0]))[:3]
        gaps = []
        for d, lab in (((1, 0, 0), "+u"), ((-1, 0, 0), "-u"), ((0, 1, 0), "+w"), ((0, -1, 0), "-w")):
            locs, _, _ = world.ray.intersects_location([start], [M[:3, :3] @ np.array(d, float)])
            dist = np.linalg.norm(locs - start, axis=1).min() if len(locs) else np.inf
            gaps.append(dist - HALF[lab])
        rows.append(gaps)
    g = np.array(rows)
    tight = [f"{lab} {g[:, k].min():+.2f}" for k, lab in enumerate(HALF) if g[:, k].min() < 1.0]
    print(f"{name:24s} min gap per side (<1 mm): {', '.join(tight) or '-'}")
