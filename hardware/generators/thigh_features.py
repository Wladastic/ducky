"""Axis holes and bosses in the thigh shells, in the STL's own coordinates."""
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Polygon
from shapely.ops import polygonize, unary_union

# a clone of xgoduck_hardware next to this repo
S = str(Path(__file__).resolve().parents[3] / "xgoduck_hardware/structure/V2_STANDARD_") + "/"


def section_polys(m, z):
    sec = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    rings = [Polygon(d[:, :2]) for d in sec.discrete if len(d) > 3]
    return rings


for f in ("V2_STANDARD_THIGH_LEFT_SHELL.stl", "V2_STANDARD_THIGH_RIGHT_SHELL.stl"):
    m = trimesh.load(S + f)
    print(f)
    for z in (1.0, 3.5):
        for r in section_polys(m, z):
            b = r.bounds
            w, h = b[2] - b[0], b[3] - b[1]
            if w < 12 and h < 12:
                c = r.centroid
                print(f"   z={z} small ring centre ({c.x:6.2f},{c.y:6.2f}) size {w:4.1f}x{h:4.1f}")
