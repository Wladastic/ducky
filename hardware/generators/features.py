"""Find cylindrical seats (bearing bores) in a printable STL by voting for axis points."""
import sys
from collections import Counter

import numpy as np
import trimesh


def bores(mesh, axis, radius, tol=0.3, min_votes=30):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    n = mesh.face_normals
    side = np.abs(n @ a) < 0.15
    c = mesh.triangles_center[side]
    n = n[side]
    found = []
    for sign, kind in ((+1, "hole"), (-1, "boss")):
        cen = c + sign * radius * n
        cen = cen - np.outer(cen @ a, a)  # project onto the plane through 0
        key = Counter(map(tuple, np.round(cen / 0.5) * 0.5))
        for k, v in key.most_common(6):
            if v < min_votes:
                break
            p = np.array(k)
            # check: faces on a cylinder around p
            d = c - np.outer(c @ a, a) - p
            r = np.linalg.norm(d, axis=1)
            on = np.abs(r - radius) < tol
            if on.sum() >= min_votes:
                t = c[on] @ a
                found.append((kind, p.round(2), int(on.sum()), round(t.min(), 2), round(t.max(), 2)))
    return found


if __name__ == "__main__":
    m = trimesh.load(sys.argv[1])
    print(sys.argv[1].split("/")[-1], "bounds", m.bounds.round(2).tolist())
    for ax, name in ((np.eye(3)[i], "xyz"[i]) for i in range(3)):
        for r in (11.0, 8.0, 7.5, 5.0):
            for f in bores(m, ax, r):
                print(f"  axis {name} r {r}: {f}")
