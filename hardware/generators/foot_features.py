"""Ankle interface in the foot print files: cheek holes, bearing seat, axis, sole outline."""
import sys
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Polygon

S = Path.home() / "local_ai/xgoduck_hardware/structure"


def rings(m, ax, v):
    o = np.zeros(3); o[ax] = v
    other = [i for i in range(3) if i != ax]
    sec = m.section(plane_origin=o, plane_normal=np.eye(3)[ax])
    out = []
    for d in ([] if sec is None else sec.discrete):
        if len(d) < 4:
            continue
        p = Polygon(d[:, other]); b = p.bounds; w, h = b[2] - b[0], b[3] - b[1]
        if w < 17 and abs(w - h) < 0.3:
            out.append((round(p.centroid.x, 2), round(p.centroid.y, 2), round(w, 2)))
    return out


def cheek_axis(m):
    """Axis of the ankle: the (x|y) axis along which the cheeks carry coaxial holes."""
    for ax in (0, 1):
        for v in np.arange(m.bounds[0, ax] + 0.5, m.bounds[1, ax], 0.5):
            for r in rings(m, ax, v):
                if 14.5 < r[2] < 16:
                    return ax
    return None


if __name__ == "__main__":
    for name in sys.argv[1:]:
        m = trimesh.load(S / f"{name}.stl")
        ax = cheek_axis(m)
        print(name, "axis along", "xy"[ax], "bounds", m.bounds.round(2).tolist())
        for v in np.arange(np.floor(m.bounds[0, ax]), m.bounds[1, ax] + 0.01, 1.0):
            r = rings(m, ax, v)
            if r:
                print(f"  {'xy'[ax]}={v:5.1f}  {r}")
        z = 1.0
        sec = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        outer = max((Polygon(d[:, :2]) for d in sec.discrete), key=lambda p: p.area)
        print(f"  sole z={z}: bounds {np.round(outer.bounds, 2).tolist()} area {outer.area:.0f}")
