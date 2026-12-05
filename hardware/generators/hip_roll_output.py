"""HIP_ROL_OUTPUT_01/02 with a centre hole (30.11.): the OUTPUT_DISC is bolted to the part's 6 mm plate
(4 M2 on the 12 mm circle), and so far the servo's centre screw had to go in before the part. The hole on the disc
axis lets the screw and a screwdriver through the plate, as on the other output parts: bolt the part to the disc
first, put it on the spline, then the centre screw through the hole. The part carries two discs (two servos): one on the
plate across x, one on the plate across y; both get the hole.
Measured in Luwu's V5 parts: disc axis along x at (y, z) = (-7.68, 9.5), plate x 10..16 (01 on -x, 02 on +x); the
4 holes are Ø2.2 with Ø4.0 head bores from the inner face. Second disc: axis along y at (x, z) = (-side 6.5, 9.5)
(01: +6.5, 02: -6.5), plate y 8.82..16.82, disc on its inner face, head bores from y 12 out. CENTRE_D clears the M2 head (Ø4.4 in the disc recess)
and leaves 1.5 mm to the head bores (their edge at r 4.0).
  .venv/bin/python hip_roll_output.py"""
import numpy as np
import trimesh
from manifold3d import Manifold

import build_mf90 as b

CENTRE_D = 5.4  # printed holes come out ~0.2 small: ~5.2, the M2 head is 4.4
AXIS_YZ = (-7.68, 9.5)


def opened(name, side):
    src = trimesh.load(b.SRC / f"V5_AUDIO_VIDEO_{name}.stl")
    part = b.to_manifold(src)
    y, z = AXIS_YZ
    hole = Manifold.cylinder(10.0, CENTRE_D / 2, CENTRE_D / 2, 64)  # along z 0..10
    hole = hole.rotate([0, 90, 0]).translate([8.0 if side > 0 else -18.0, y, z])  # x 8..18 over the plate 10..16
    hole2 = Manifold.cylinder(10.0, CENTRE_D / 2, CENTRE_D / 2, 64).rotate([-90, 0, 0]).translate([-side * 6.5, 8.0, z])
    out = part - hole - hole2
    return src, out


if __name__ == "__main__":
    for name, side in (("HIP_ROL_OUTPUT_01", -1), ("HIP_ROL_OUTPUT_02", 1)):
        src, out = opened(name, side)
        m = b.to_trimesh(out)
        m.export(b.HERE / "stl" / f"V5_AUDIO_VIDEO_{name}_mf90.stl")
        # check: the axis line is open through the plate now
        hits = list(m.ray.intersects_location([[side * 20.0, AXIS_YZ[0], AXIS_YZ[1]]], [[-side, 0, 0]])[0])
        hits += list(m.ray.intersects_location([[-side * 6.5, -20.0, AXIS_YZ[1]]], [[0, 1, 0]])[0])
        print(b.check(name + "_mf90", m), f"; was {src.volume:.0f} mm3, removed {src.volume - m.volume:.1f} mm3, "
              f"axis hits {len(hits)}")
