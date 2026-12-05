"""Ankle, second design (19.11., the choice "B"): the first one broke the foot when the servo block was pressed in
between the cheeks, and the stiff MF90 lead could not get out at the shaft end.

- ANKLE_SHANK: shank plate and ankle frame as one part (no screws, no play between them). Shaft-end wall: the 5 mm
  lead slot now turns sideways at the bottom on both sides (an L each way), so the lead leaves without a sharp bend.
- Foot: the driven cheek sits right above the gear tower (0.5 mm clear) instead of beyond a disc, with an open slot
  from the axis up to its top edge. The block drops in from above, the spline slides down the slot, no cheek has to
  bend. Then ANKLE_DISC goes on from outside: hub through the cheek onto the spline, centre M2 screw, 4 M2x6
  countersunk screws through the disc into the cheek. The axle on the bearing side goes in from outside as before.
- The foot gets 2 mm narrower on the servo side (disc face at s 14.7 instead of the cheek face at 16.7).
Servo frame coordinates (u along the case, s along the shaft, 1910 front face s = 0) as in build_mf90.py.
  MF90_KABEL=welle python ankle_b.py   (frame with the lead at the shaft end; writes stl/, prints the checks)"""
import numpy as np
import trimesh
from manifold3d import Manifold

import build_mf90 as b
from build_mf90 import box, cyl

TOWER_CLEAR = 0.5
CHEEK_IN = b.levels(b.ANKLE_SHAFT_TOP)["tower_top"] + TOWER_CLEAR  # 8.7
CHEEK_T = 3.0  # as the V5 cheek
CHEEK_OUT = CHEEK_IN + CHEEK_T  # 11.7
MOVE = CHEEK_IN - b.DISC_T  # the V5 cheek's inner face is at s = 3
HUB_HOLE_D = 8.6
SLOT_W = 5.4  # Ø4.6 spline; printed slots come out ~0.2 narrow
DISC_D, DISC_T, DISC_PCD = 18.0, 3.0, 13.5
SINK_D, SINK_T = 4.0, 1.0
FILL_D = 19.5  # V5 cheek holes (Ø6 centre, 1910 pattern) filled before the new ones go in
L_SLOT_H = 3.0  # height of the sideways lead exit above the frame floor


def ankle_disc():
    """Disc coordinates: s = 0 at the cheek's outer face."""
    shaft_top = b.ANKLE_SHAFT_TOP - CHEEK_OUT  # 1.0: the spline ends inside the plate
    hub_bottom = b.levels(b.ANKLE_SHAFT_TOP)["tower_top"] + b.HUB_CLEAR - CHEEK_OUT
    d = cyl(DISC_D, 0, DISC_T) + cyl(b.HUB_D, hub_bottom, 0.01)
    d -= cyl(b.SHAFT_BORE_D, hub_bottom - 1, shaft_top)
    d -= cyl(b.SCREW_D, shaft_top - 0.1, DISC_T + 1, seg=32)
    d -= cyl(b.SCREW_HEAD_D, shaft_top + 1.0, DISC_T + 1, seg=32)  # 1 mm under the screw head, as on the neck disc
    for u, w in pattern():
        d -= cyl(b.MOUTH_SCREW_CLEAR_D, -1, DISC_T + 1, u, w, 32)
        d -= Manifold.cylinder(SINK_T, b.MOUTH_SCREW_CLEAR_D / 2, SINK_D / 2, 32).translate([u, w, DISC_T - SINK_T + 0.001])
    return d


def pattern():
    r = DISC_PCD / 2
    return [(r * np.cos(a), r * np.sin(a)) for a in np.pi / 4 + np.arange(4) * np.pi / 2]


def ankle_shank():
    plate, frame = b.shank_plate(b.ANKLE_BACK_SHIFT), b.ankle_frame()
    unit = plate + frame
    back = b.BODY_S[0] + b.ANKLE_BACK_SHIFT
    floor = back + b.ANKLE_FLOOR_T - b.ANKLE_BACK_SHIFT
    plate_lo = np.array(plate.bounding_box())[2]
    for u, w in b.FACE_HOLES:  # the screws between plate and frame are gone: fill their holes
        unit += cyl(b.PILOT_D + 0.4, plate_lo + 0.01, floor - 0.01, u, w, 32) ^ (plate.hull() + frame.hull())
    unit -= cyl(b.AXLE_PILOT_D, plate_lo - 1, floor + 0.01, seg=32)  # M2.3 axle screw through plate and boss
    g0 = floor - b.GROOVE_D
    unit -= box((b.BODY_U[0] - 1, b.CASE_U[0] + 0.01), (b.BODY_W[0] - 1, b.BODY_W[1] + 1), (g0, floor + L_SLOT_H))
    return unit


def foot_b(mesh, side, inner, M):
    foot = b.to_manifold(mesh)
    far = 60.0
    xs = (inner - 0.01, far) if side > 0 else (-far, -inner + 0.01)
    base = mesh.section(plane_origin=[0, 0, b.SOLE_TOP + 0.05], plane_normal=[0, 0, 1])
    ys = np.vstack([d for d in base.discrete if side * d[:, 0].mean() > inner])[:, 1]
    cheek = foot ^ box(xs, (ys.min(), ys.max()), (b.SOLE_TOP - 0.3, far))
    cheek += b.place(cyl(FILL_D, b.DISC_T + 0.01, b.DISC_T + CHEEK_T - 0.01), M) ^ cheek.hull()
    foot -= box(xs, (-far, far), (b.SOLE_TOP + 0.01, far))
    lo, hi = np.array(cheek.bounding_box()[:3]), np.array(cheek.bounding_box()[3:])
    shelf_x = (lo[0], hi[0] + MOVE) if side > 0 else (lo[0] - MOVE, hi[0])
    shelf = box(shelf_x, (lo[1], hi[1]), (b.SHELF_BOTTOM, b.SOLE_TOP))
    foot += cheek.translate([side * MOVE, 0, 0]) + shelf + b.lip_ring(mesh, side)
    # in servo coordinates (M: u up the foot, s along the axis towards the cheek)
    cut = cyl(HUB_HOLE_D, CHEEK_IN - 1, CHEEK_OUT + 1) + box((0, 40), (-SLOT_W / 2, SLOT_W / 2), (CHEEK_IN - 1, CHEEK_OUT + 1))
    for u, w in pattern():
        cut += cyl(b.PILOT_D, CHEEK_IN - 1, CHEEK_OUT + 1, u, w, 32)
    cut += cyl(DISC_D + 1.0, CHEEK_OUT, CHEEK_OUT + DISC_T + 5)  # the disc reaches below the sole top: pocket in the shelf
    return foot - b.place(cut, M)


def block():
    """What turns with the shank, in servo coordinates: the new unit, the MF90 case and its spline."""
    lv = b.levels(b.ANKLE_SHAFT_TOP)
    return ankle_shank() + b.mf90_envelope(b.ANKLE_SHAFT_TOP, b.CLEAR) + cyl(b.SHAFT_D, lv["tower_top"] - 0.1, lv["shaft_top"])


def main():
    assert b.CABLE_AT_SHAFT, "run with MF90_KABEL=welle"
    report = []
    parts = {"mf90_ankle_shank": ankle_shank(), "mf90_ankle_disc": ankle_disc()}
    for name in b.FEET:
        src = trimesh.load(b.SRC / f"{name}.stl")
        side, inner = b.driven_cheek(src)
        M = b.foot_servo_frame(side, inner)
        foot = foot_b(src, side, inner, M)
        parts[f"{name}_mf90"] = foot
        bl = b.place(block(), M)
        # drop-in from above (foot +z), the spline down the slot
        drop = max((foot ^ bl.translate([0, 0, t])).volume() for t in np.arange(0, 40.1, 1.0))
        sweep = [(a, (foot ^ b.place(bl, b.rotate_about_foot_axis(a))).volume()) for a in range(-90, 91, 5)]
        disc = b.place(ankle_disc().translate([0, 0, CHEEK_OUT]), M)
        report.append(f"{name}: drop-in overlap max {drop:.2f} mm3; sweep +-90 overlap "
                      + (" ".join(f"{a}:{v:.1f}" for a, v in sweep if v > 0.05) or "none")
                      + f"; disc vs foot {(disc ^ foot).volume():.2f} mm3; outer face s {CHEEK_OUT + DISC_T:.1f} (was 16.7)")
    lv = b.levels(b.ANKLE_SHAFT_TOP)
    disc_s = ankle_disc().translate([0, 0, CHEEK_OUT])
    report.append(f"disc vs MF90 {(disc_s ^ b.mf90_envelope(b.ANKLE_SHAFT_TOP)).volume():.2f} mm3, hub to tower "
                  f"{b.HUB_CLEAR:.1f} mm, spline in the bore {lv['shaft_top'] - (lv['tower_top'] + b.HUB_CLEAR):.1f} mm")
    for name, man in parts.items():
        m = b.to_trimesh(man)
        m.export(b.HERE / "stl" / f"{name}.stl")
        report.append(b.check(name, m))
    print("\n".join(report))


if __name__ == "__main__":
    main()
