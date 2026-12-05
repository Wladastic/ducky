"""Ducky's back, V2 (19.11.: battery to the front, all electronics into one deeper case on the back, "am besten
ästhetisch"). Assembly frame (mm): x forward, y left, z up (electronics_space.py).

NPF_HOLDER (replaces BATTERY): the original battery case, inside widened for the NP-F550 (38.6 x 70.8 x 20.6):
  back wall 1.6 mm further back (inside depth 21.2), the bottom ribs gone (inside 39.2 wide), side and back walls 6 mm
  higher (the battery stands 3.7 mm above the old rim). Same 4 screws into BODY, same 3 bosses for the back case.
  Floor: a 30 x 9 mm window for the battery contacts (draft: depends on the contact plate or springs used).
ELECTRONICS_CASE (replaces ENCLOSURE_FOR_V1): rounded case on the holder's back, same 3 M3 screws (heads inside, on
  the front plate). Inside 67 (y) x 74 (z) x 37 (x). Layer A (front): 5 x 7 perfboard cut to 50 x 64 on 4 standoffs,
  DevKit on it (USB-C down, through a slot in the bottom), MP1584 + amp beside it; GY-521 on 2 bosses beside the
  perfboard. Layer B (back): PCA9685 standing, servo plugs pointing back; 40 mm speaker in the back wall behind a grille.
  Top: UBEC lying flat. Cable windows at the bottom corners and the top front, a hole for the UBEC switch.
  ~17 mm deeper than the old lid: the StandUp check in the sim (duck-menu/sim/back_v2_check.py) decides before printing.
  V2.8 (20.11.): the holder is npf_holder_v28.py now, with other case screw positions; this case does not fit it.
  python back_v2.py   (writes stl/ducky_npf_holder_v27.stl, stl/ducky_electronics_case.stl, png/back_v2.png)"""
import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold

import build_mf90 as b
from build_mf90 import box, cyl
from electronics_space_part import part

# ── holder ──
NPF = (20.6, 38.6, 70.8)  # x, y, z
HOLDER_BACK_IN = -30.5  # inside face of the back wall (was -29.1); BODY face at -9.3 -> 21.2 inside
HOLDER_BACK_OUT = -32.7
HOLDER_W_IN = 39.2
HOLDER_TOP = 11.1  # walls up to here (old rim 5.1); battery top at -64.2 + 70.8 = 6.6 (+ contacts)
FLOOR_Z = (-66.4, -64.2)
CASE_SCREWS = ((-8.9, -63.1), (19.0, -63.1), (-24.1, -12.3))  # (y, z), M3 along x
BOSS_END = -35.2

# ── case ──
X_FRONT = BOSS_END  # case front face against the boss ends
FRONT_T, WALL, BACK_T = 2.0, 2.2, 2.4
IN_Y, IN_Z = (-33.5, 33.5), (-66.6, 7.5)
X_IN_BACK = -74.5
R_OUT = 7.0  # rounding of the back edges
STANDOFF = 3.5  # perfboard above the screw heads
PERF = (50.0, 64.0)  # cut from 50 x 70
PERF_Y0 = IN_Y[0]  # perfboard y range starts at the left wall
PERF_Z0 = -66.0
PERF_HOLE_IN = 2.0  # hole centres 2 mm in from the edges
DEVKIT = (28.0, 64.0)
SPEAKER = dict(y=12.75, z=-30.0, flange_d=40.0, recess=1.0, grille_d=34.0)
IMU = dict(y=25.5, z=-34.0, holes_dz=16.0)  # GY-521 standing: holes 16 mm apart along z
PCA = dict(y0=IN_Y[0], z0=-64.0, holes=(56.0, 20.0))


def x_cyl(d, x0, x1, y, z, seg=48):
    return Manifold.cylinder(x1 - x0, d / 2, d / 2, seg).rotate([0, 90, 0]).translate([x0, y, z])


def holder():
    m = b.to_manifold(part("BATTERY"))
    lo, hi = np.array(m.bounding_box()[:3]), np.array(m.bounding_box()[3:])
    m += box((HOLDER_BACK_OUT, -29.0), (-21.6, 21.6), (FLOOR_Z[0], hi[2]))  # thicker back wall, behind the old one
    m += box((HOLDER_BACK_OUT, -9.6), (-21.6, 21.6), (hi[2] - 2.0, HOLDER_TOP))  # higher walls
    m -= box((HOLDER_BACK_IN, -9.0), (-HOLDER_W_IN / 2, HOLDER_W_IN / 2), (FLOOR_Z[1], HOLDER_TOP + 1))
    m -= box((-26.0, -14.0), (-15.0, 15.0), (FLOOR_Z[0] - 1, FLOOR_Z[1] + 0.01))  # contact window
    for y, z in CASE_SCREWS:  # the pilots go on through the new back wall
        m -= x_cyl(2.8, BOSS_END - 1, HOLDER_BACK_IN + 0.01, y, z, 32)
    return m


def rounded_box(x0, x1, y0, y1, z0, z1, r):
    """Box with rounded edges and corners at the back (x0 side); the front face (x1) stays flat."""
    pts = [Manifold.sphere(r, 32).translate([x, y, z]) for x in (x0 + r,) for y in (y0 + r, y1 - r) for z in (z0 + r, z1 - r)]
    pts += [box((x1 - 0.01, x1), (y0, y1), (z0, z1))]
    return Manifold.batch_hull(pts)


def text_cut(s, height, x_face, y_c, z_c, depth):
    from matplotlib.font_manager import FontProperties
    from matplotlib.textpath import TextPath
    tp = TextPath((0, 0), s, size=height, prop=FontProperties(family="DejaVu Sans", weight="bold"))
    polys = [p for p in tp.to_polygons() if len(p) > 2]
    from manifold3d import FillRule
    cs = CrossSection([np.asarray(p, float) for p in polys], FillRule.EvenOdd)
    (bx0, by0), (bx1, by1) = cs.bounds()[:2], cs.bounds()[2:]
    cs = cs.translate([-(bx0 + bx1) / 2, -(by0 + by1) / 2])
    # letters in the y-z plane, read from behind the duck (looking along +x, right hand = -y), cut depth into +x
    m = cs.extrude(depth + 1)
    return m.transform([[0, 0, 1, x_face - 1], [-1, 0, 0, y_c], [0, 1, 0, z_c]])


def case():
    x_back = X_IN_BACK - BACK_T
    outer = rounded_box(x_back, X_FRONT, IN_Y[0] - WALL, IN_Y[1] + WALL, IN_Z[0] - WALL, IN_Z[1] + WALL, R_OUT)
    inner = rounded_box(X_IN_BACK, X_FRONT - FRONT_T, IN_Y[0], IN_Y[1], IN_Z[0], IN_Z[1], R_OUT - 2.2)
    c = outer - inner
    xf = X_FRONT - FRONT_T  # inner face of the front plate
    # front plate: screw holes (heads inside), big window in the middle for the cables from the trunk
    for y, z in CASE_SCREWS:
        c -= x_cyl(3.4, xf - 1, X_FRONT + 1, y, z, 32)
    c -= box((xf - 1, X_FRONT + 1), (-14.0, 14.0), (-50.0, -20.0))
    # perfboard standoffs (from the front plate), M2 pilots
    px = xf - STANDOFF
    for dy in (PERF_HOLE_IN, PERF[0] - PERF_HOLE_IN):
        for dz in (PERF_HOLE_IN, PERF[1] - PERF_HOLE_IN):
            y, z = PERF_Y0 + dy, PERF_Z0 + dz
            c += x_cyl(5.0, px, xf + 0.5, y, z)
            c -= x_cyl(1.8, px - 1, xf - 0.5, y, z, 24)
    # GY-521 bosses (M2.5 pilots), board standing beside the perfboard
    for dz in (-IMU["holes_dz"] / 2, IMU["holes_dz"] / 2):
        c += x_cyl(5.0, px, xf + 0.5, IMU["y"], IMU["z"] + dz)
        c -= x_cyl(2.2, px - 1, xf - 0.5, IMU["y"], IMU["z"] + dz, 24)
    # PCA9685: 4 standoffs from the back wall would sit under the plugs; it hangs on 2 posts from the floor instead:
    # holes 56 x 20, board standing (y-z plane) at x = layer B front, the two lower holes on posts, top two on a bar
    pca_x = -52.5
    hy = (PCA["y0"] + 2.5, PCA["y0"] + 2.5 + PCA["holes"][1])
    hz = (PCA["z0"] + 3.0, PCA["z0"] + 3.0 + PCA["holes"][0])
    for y in hy:
        c += box((pca_x - 0.01, xf), (y - 2.5, y + 2.5), (IN_Z[0] - 0.5, hz[0] + 2.5))  # rib from the floor
        c += box((pca_x - 0.01, xf), (y - 2.5, y + 2.5), (hz[1] - 2.5, IN_Z[1] - 8.6))  # rib under the UBEC shelf
        for z in hz:
            c -= x_cyl(2.2, pca_x - 1, pca_x + 6, y, z, 24)
    # UBEC shelf: lies flat on top of the electronics, held by a cable tie through two slots
    shelf_z = IN_Z[1] - 8.6
    c += box((X_IN_BACK + 0.5, xf), (-26.0, 26.0), (shelf_z - 1.6, shelf_z))
    for y in (-18.0, 18.0):
        c -= box((-60.0, -57.0), (y - 2.0, y + 2.0), (shelf_z - 2.0, shelf_z + 0.5))
    # speaker in the back wall: recess for the flange, grille
    sx = X_IN_BACK
    c -= x_cyl(SPEAKER["flange_d"] + 0.8, sx - SPEAKER["recess"], sx + 0.01, SPEAKER["y"], SPEAKER["z"], 96)
    r = SPEAKER["grille_d"] / 2
    for i in range(-6, 7):
        for j in range(-6, 7):
            gy, gz = (i + 0.5 * (j % 2)) * 3.4, j * 2.95
            if gy * gy + gz * gz < (r - 1.5) ** 2:
                c -= x_cyl(2.4, x_back - 1, sx + 0.01, SPEAKER["y"] + gy, SPEAKER["z"] + gz, 16)
    # name under the grille
    c -= text_cut("DUCKY", 7.0, x_back, SPEAKER["y"], SPEAKER["z"] - r - 9.0, 0.8)
    # DevKit USB-C slot in the bottom (DevKit on the perfboard's left part, USB end down)
    dev_y = (PERF_Y0 + 1.0, PERF_Y0 + 1.0 + DEVKIT[0])
    c -= box((px - 12.0, px + 1.0), (dev_y[0] + 2.0, dev_y[1] - 2.0), (IN_Z[0] - WALL - 1, IN_Z[0] + 0.5))
    # cable windows: bottom corners at the front (legs), top front (neck, head, UBEC switch lead)
    for y0, y1 in ((IN_Y[0] + 1.0, IN_Y[0] + 9.0), (IN_Y[1] - 9.0, IN_Y[1] - 1.0)):
        c -= box((xf - 10.0, X_FRONT + 1), (y0, y1), (IN_Z[0] - WALL - 1, IN_Z[0] + 0.5))
    c -= box((xf - 8.0, X_FRONT + 1), (-14.0, 14.0), (IN_Z[1] - 0.5, IN_Z[1] + WALL + 1))
    # UBEC switch: 6 mm hole in the right wall near the top, beside the shelf
    c -= Manifold.cylinder(WALL + 2, 3.0, 3.0, 32).rotate([90, 0, 0]).translate([-62.0, IN_Y[0] + 0.5, shelf_z + 4.0])
    # side vents
    for side in (-1, 1):
        y = (IN_Y[1] + WALL / 2) * side
        for k in range(4):
            z = -55.0 + k * 9.0
            c -= box((-68.0, -58.0), (y - WALL, y + WALL), (z, z + 3.0))
    return c


def main():
    h, c = holder(), case()
    battery = box((HOLDER_BACK_IN + 0.2, HOLDER_BACK_IN + 0.2 + NPF[0]), (-NPF[1] / 2, NPF[1] / 2),
                  (FLOOR_Z[1], FLOOR_Z[1] + NPF[2]))
    body = b.to_manifold(part("BODY"))
    report = [f"battery vs holder {(battery ^ h).volume():.1f} mm3, battery vs BODY {(battery ^ body).volume():.1f} mm3",
              f"holder vs BODY {(h ^ body).volume():.1f} mm3 (the original battery case: "
              f"{(b.to_manifold(part('BATTERY')) ^ body).volume():.1f})",
              f"case vs holder {(c ^ h).volume():.1f} mm3",
              f"case x {c.bounding_box()[0]:.1f}..{c.bounding_box()[3]:.1f} (old lid -59.9..-34.4), "
              f"y +-{c.bounding_box()[4]:.1f} (old 29.9), z {c.bounding_box()[2]:.1f}..{c.bounding_box()[5]:.1f}"]
    # since 20.11. the holder comes from npf_holder_v28.py (bottom-loading, contact plate); this one is V2.7 only
    for name, man in (("ducky_npf_holder_v27", h), ("ducky_electronics_case", c)):
        m = b.to_trimesh(man)
        m.export(b.HERE / "stl" / f"{name}.stl")
        report.append(b.check(name, m))
    print("\n".join(report))
    render(h, c, battery)


def render(h, c, battery):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from render import draw, style
    parts = [(b.to_trimesh(h), "#4a90d9", "NP-F holder"), (b.to_trimesh(c), "#e0a030", "electronics case"),
             (b.to_trimesh(battery), "#888888", "NP-F550"), (part("BODY"), "#bbbbbb", "BODY")]
    fig, axs = plt.subplots(1, 3, figsize=(20, 8))
    for m, col, lab in parts:
        draw(axs[0], m, [0, 12.75, 0], [0, 1, 0], [0, 2], col, lab)
        draw(axs[1], m, [0, 0, -30], [0, 0, 1], [0, 1], col)
        draw(axs[2], m, [-76.3, 0, 0], [1, 0, 0], [1, 2], col)
    style(axs[0], "side, y = 12.75 (through the speaker)", "x", "z")
    style(axs[1], "top, z = -30", "x", "y")
    style(axs[2], "back wall, x = -76.3 (grille, name)", "y", "z")
    axs[2].invert_xaxis()
    axs[0].legend(loc="upper right", fontsize=8)
    plt.tight_layout()
    plt.savefig(b.HERE / "png" / "back_v2.png", dpi=80)


if __name__ == "__main__":
    main()
