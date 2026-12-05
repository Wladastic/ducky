"""Print-now parts (shells, feet, hip brackets) against frame + MF90 for a range of the MF90
values that come from the drawing only (shaft position, tab height and thickness, spline)."""
import itertools

import numpy as np
import trimesh

import build_mf90 as b

PARTS = {name: b.to_manifold(trimesh.load(b.OUT / f"{name}_mf90.stl"))
         for name in list(b.THIGHS) + list(b.FEET) + list(b.HIP_BRACKETS)}
FEET_SRC = {name: trimesh.load(b.SRC / f"{name}.stl") for name in b.FEET}
worst = {}
for end, drop, tab_t, spline in itertools.product((5.3, 5.8, 6.3), (2.0, 4.0, 6.0), (1.5, 2.5), (3.0, 4.5)):
    b.SHAFT_TO_END, b.CASE_TOP_TO_TAB_TOP, b.TAB_T, b.SHAFT_EXPOSED = end, drop, tab_t, spline
    b.HUB_L = b.SHAFT_EXPOSED - b.DISC_SHAFT_TOP - b.HUB_CLEAR
    b.CASE_U = (-end, b.CASE_L - end)
    b.TAB_U = (b.CASE_U[0] - (b.TAB_L - b.CASE_L) / 2, b.CASE_U[1] + (b.TAB_L - b.CASE_L) / 2)
    b.TAB_HOLE_U = (sum(b.CASE_U) / 2 - b.TAB_HOLE_SPACING / 2, sum(b.CASE_U) / 2 + b.TAB_HOLE_SPACING / 2)
    key = f"end {end} drop {drop} tab {tab_t} spline {spline}"
    open_parts = b.mf90_envelope(b.THIGH_SHAFT_TOP) + b.frame(b.THIGH_SHAFT_TOP)
    for name, seats in b.THIGHS.items():
        v = sum((PARTS[name] ^ b.place(open_parts, b.placement((x, y, b.FRONT_Z), u))).volume() for (x, y), u in seats)
        worst.setdefault(name, []).append((v, key))
    for name in b.HIP_BRACKETS:
        worst.setdefault(name, []).append(((PARTS[name] ^ b.place(open_parts, b.hip_bracket_frame())).volume(), key))
    for name in b.FEET:
        side, inner = b.driven_cheek(FEET_SRC[name])
        sw = b.sweep(PARTS[name], b.shank_side(mf90=True), b.foot_servo_frame(side, inner),
                     range(-75, 76, 15))
        worst.setdefault(name, []).append((max(v for _, v in sw), key))
for name, rows in worst.items():
    v, key = max(rows)
    print(f"{name}: max overlap {v:.2f} mm3 over {len(rows)} grid points ({key})")
