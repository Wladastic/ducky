"""Electronics case V2.10 (21.11.) on the back of NPF_HOLDER (npf_holder_v28.py). Assembly frame (mm): x forward,
y left, z up. Open tray (printed front plate down, no supports) + screwed lid; no speaker (19.11.).

Inside 28 (x) x 67 (y) x 74 (z), back face at x -67.2: 10 mm less than the V2.7 case, 20 mm more than the bare holder.
  - Perfboard v3 (hardware/wiring, 50 x 64) lying across, on 4 M2 standoffs from the front plate, component side
    to the back: plan rows run along y (row 1 at +y, the DevKit's USB end at -y), plan columns along z (A at the
    bottom, the DevKit's columns H-R at the top). DevKit on 8.5 mm socket strips, GY-521 under it.
  - PCA9685 under the perfboard, lying flat, chip side down: servo plugs point down, the leads leave through the floor
    windows. Front holes on 2 brackets from the front plate, back holes on 2 posts from the floor (M2.5 from above,
    PCA in before the perfboard).
  - UBEC (adhesive pad) on the inside of the lid; two TSR 1-2450 (5 V, one per ESP) standing on the perfboard left
    of the DevKit (v4, 22.11., places from hardware/wiring/route_board.py).
  - Both switches in the right wall (-y), under the USB-C slot, toggles sideways (he lies on his back when getting
    up, so nothing on the back face); 6.2 mm holes for now, sized to the switches once measured.
  - USB-C of the DevKit through a slot in the right wall (-y); battery leads come up through 2 windows in the floor
    at the front (they leave the contact cover at x -35.2 under the case).
  - Lid: 4 M2x8 countersunk into 2 bosses under the top wall and 2 blocks on the floor.
  python electronics_case_v210.py   (writes stl/ducky_electronics_case_v210.stl, stl/ducky_electronics_lid_v210.stl,
                                         png/electronics_case_v210.png; components() for assembly_glb.py)"""
import numpy as np
from manifold3d import CrossSection, Manifold

import build_mf90 as b
from build_mf90 import box

# ── case frame ──
X_OUT = -35.2  # holder back face = case front face
FRONT_T, WALL, LID_T = 2.0, 2.0, 2.0
XF = X_OUT - FRONT_T  # inner face of the front plate
DEPTH = 28.0
XB = XF - DEPTH  # inner back = lid inner face
IN_Y = (-33.5, 33.5)
IN_Z = (-64.4, 9.7)  # outer bottom -66.4 = holder bottom (the battery leads pass under it)
R = 5.0  # corner rounding in the y-z outline
HOLDER_SCREWS = ((-24.2, -12.3), (24.2, -12.3), (-24.3, -60.0), (24.3, -60.0))  # M3 along x, heads inside

# ── perfboard stack (along -x from the front plate) ──
STANDOFF, PERF_T, SOCKET, SPACER, DK_T, DK_PARTS = 3.5, 1.6, 8.5, 2.5, 1.6, 3.3
PERF_FRONT = XF - STANDOFF
PERF_BACK = PERF_FRONT - PERF_T
DK_PCB = (PERF_BACK - SOCKET - SPACER - DK_T, PERF_BACK - SOCKET - SPACER)
DK_TOP = DK_PCB[0] - DK_PARTS
PERF_Y = (-32.0, 32.0)
PERF_Z0 = -40.3
PITCH = 2.54
HOLE_Y1 = 26.7  # plan row 1
HOLE_Z_A = PERF_Z0 + 3.4  # plan column A


def hole_y(row):
    return HOLE_Y1 - (row - 1) * PITCH


def hole_z(col):
    return HOLE_Z_A + "ABCDEFGHIJKLMNOPQR".index(col) * PITCH


DK_ZC = hole_z("M")
DK_Y = (-32.0, 32.0)  # 64 long, USB end at -y

# ── PCA9685 (62 x 25, holes 56 x 20) ──
PCA_X = (XF - 25.0, XF - 0.3)
PCA_Y = (-31.0, 31.0)
PCA_FACE = -43.9  # chip side, facing down
PCA_T = 1.6
PLUG = 2.5 + 14.5  # header plastic + servo plug housing
PCA_HOLES = [(x, y) for x in (PCA_X[1] - 2.5, PCA_X[1] - 22.5) for y in (-28.0, 28.0)]
HEADER_X = (PCA_X[0] + 0.2, PCA_X[0] + 7.8)  # 3 rows of plugs along the back edge
HEADER_Y = (-20.5, 20.5)

# ── power ──
UBEC = dict(x=(XB, XB + 6.0), y=(-22.0, 22.0), z=(-38.0, -4.0), jumper_y=(22.0, 29.0))
TSR_H = 10.1  # TSR 1-2450 standing; bodies in plan holes (column from-to, row from-to) as route.json "shadows"
TSR_BODIES = {"tsr_dev": ((0.70, 5.30), (17.21, 20.17), "DevKit"), "tsr_head": ((-1.17, 1.79), (7.70, 12.30), "head")}
SWITCHES = ((-25.0, "main switch"), (-34.0, "UBEC switch (servos)"))  # z; 6.2 mm holes, body ~8 x 8 x 10 inside
SW_X = -54.5
LID_BOSSES = [(-15.0, 7.2), (15.0, 7.2), (-31.0, -57.0), (31.0, -57.0)]  # (y, z), M2 along x


def x_cyl(d, x0, x1, y, z, seg=40):
    return Manifold.cylinder(x1 - x0, d / 2, d / 2, seg).rotate([0, 90, 0]).translate([x0, y, z])


def z_cyl(d, z0, z1, x, y, seg=40):
    return Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate([x, y, z0])


def profile(x0, x1, grow=0.0, r=R):
    """Rounded rectangle in y-z (the case outline), extruded from x0 to x1."""
    y0, y1, z0, z1 = IN_Y[0] - grow, IN_Y[1] + grow, IN_Z[0] - grow, IN_Z[1] + grow
    cs = CrossSection.square([y1 - y0 - 2 * r, z1 - z0 - 2 * r]).translate([y0 + r, z0 + r]).offset(r, circular_segments=48) \
        if r > 0 else CrossSection.square([y1 - y0, z1 - z0]).translate([y0, z0])
    return cs.extrude(x1 - x0).transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])


def case():
    c = profile(XB, X_OUT, WALL) - profile(XB - 1, XF, 0.0, R - WALL)
    for y, z in HOLDER_SCREWS:  # M3 through the front plate, heads inside
        c -= x_cyl(3.4, XF - 1, X_OUT + 1, y, z, 32)
    # perfboard standoffs from the front plate, M2 pilots
    for y in (PERF_Y[0] + 2.0, PERF_Y[1] - 2.0):
        for z in (PERF_Z0 + 2.0, PERF_Z0 + 48.0):
            c += x_cyl(5.0, PERF_FRONT, XF + 0.5, y, z)
            c -= x_cyl(1.8, PERF_FRONT - 1, XF - 0.5, y, z, 24)
    # PCA: front holes on brackets from the front plate (above the holder screw heads), back holes on posts from the floor
    for x, y in PCA_HOLES:
        if x > XF - 10:
            c += box((XF - 5.0, XF + 0.5), (y - 2.5, y + 2.5), (-55.0, PCA_FACE))
        else:
            c += box((x - 2.5, x + 2.5), (y - 2.5, y + 2.5), (IN_Z[0] - 0.5, PCA_FACE))
        c -= z_cyl(2.2, PCA_FACE - 8.0, PCA_FACE + 1.0, x, y, 24)
    # lid bosses: 2 under the top wall, 2 blocks on the floor at the back corners
    for y, z in LID_BOSSES:
        if z > 0:
            c += box((XB, XB + 6.0), (y - 2.6, y + 2.6), (z - 2.6, IN_Z[1] + 0.5))
        else:
            c += box((XB, PCA_X[0] + 2.0), sorted((np.sign(y) * 25.6, np.sign(y) * (IN_Y[1] + 0.5))), (IN_Z[0] - 0.5, -50.0))
        c -= x_cyl(1.6, XB - 1, XB + 7.0, y, z, 24)
    # floor windows: battery leads at the front (they leave the cover at y +-16.7), servo leads under the plugs
    for s in (-1, 1):
        c -= box((XF - 5.0, XF - 0.5), sorted((s * 12.7, s * 20.7)), (IN_Z[0] - WALL - 1, IN_Z[0] + 0.5))
        c -= box((HEADER_X[0] - 1.0, HEADER_X[1] + 1.0), sorted((s * 9.5, s * 21.0)), (IN_Z[0] - WALL - 1, IN_Z[0] + 0.5))
    # DevKit USB-C: slot in the right wall (-y) at both ports
    usb_x = DK_PCB[0] - 1.6
    c -= box((usb_x - 4.5, usb_x + 4.5), (IN_Y[0] - WALL - 1, IN_Y[0] + 0.5), (hole_z("J") - 5.0, hole_z("O") + 5.0))
    # switches in the right wall
    for z, _ in SWITCHES:
        c -= Manifold.cylinder(WALL + 2, 3.1, 3.1, 40).rotate([90, 0, 0]).translate([SW_X, IN_Y[0] + 1, z])
    return c


def lid():
    m = profile(XB - LID_T, XB, WALL)
    m -= profile(XB - LID_T - 1, XB - LID_T + 0.6, WALL + 1) - profile(XB - LID_T - 1, XB - LID_T + 0.6, WALL - 0.6, R - 0.6)
    for y, z in LID_BOSSES:  # M2 countersunk from the back
        m -= x_cyl(2.3, XB - LID_T - 1, XB + 1, y, z, 24)
        m -= Manifold.cylinder(1.2, 1.2, 2.3, 32).rotate([0, 90, 0]).translate([XB - LID_T - 0.01, y, z])
    m -= text_cut("DUCKY", 8.0, XB - LID_T, 0.0, -50.0, 0.6)
    return m


def text_cut(s, height, x_face, y_c, z_c, depth):
    from manifold3d import FillRule
    from matplotlib.font_manager import FontProperties
    from matplotlib.textpath import TextPath
    tp = TextPath((0, 0), s, size=height, prop=FontProperties(family="DejaVu Sans", weight="bold"))
    cs = CrossSection([np.asarray(p, float) for p in tp.to_polygons() if len(p) > 2], FillRule.EvenOdd)
    (bx0, by0), (bx1, by1) = cs.bounds()[:2], cs.bounds()[2:]
    cs = cs.translate([-(bx0 + bx1) / 2, -(by0 + by1) / 2])
    # read from behind (looking along +x, right hand = -y), cut depth into +x
    return cs.extrude(depth + 1).transform([[0, 0, 1, x_face - 1], [-1, 0, 0, y_c], [0, 1, 0, z_c]])


def components():
    """[(id, label, Manifold)]: the bought parts in place (blocks in their measured sizes) for the 3D view and checks."""
    from npf_holder_v28 import BACK_IN, BAT_Z0, NPF
    out = [("npf550", "NP-F550 battery", box((BACK_IN + 0.2, BACK_IN + 0.2 + NPF[0]), (-NPF[1] / 2, NPF[1] / 2),
                                              (BAT_Z0, BAT_Z0 + NPF[2])))]
    out.append(("perfboard", "Perfboard v3 (50 x 64)", box((PERF_BACK, PERF_FRONT), PERF_Y, (PERF_Z0, PERF_Z0 + 50.0))))
    for col in "HR":
        out.append((f"socket_{col}", f"Socket strip 22 pins (column {col})",
                    box((PERF_BACK - SOCKET, PERF_BACK), (hole_y(22) - 1.27, hole_y(1) + 1.27),
                        (hole_z(col) - 1.25, hole_z(col) + 1.25))))
    out.append(("devkit", "ESP32-S3 DevKit (USB-C to the right side)",
                box(DK_PCB, DK_Y, (DK_ZC - 14.0, DK_ZC + 14.0))
                + box((DK_TOP, DK_PCB[0]), (DK_Y[1] - 26.5, DK_Y[1] - 1.0), (DK_ZC - 9.0, DK_ZC + 9.0))  # ESP32-S3 module
                + box((DK_PCB[0] - 1.5, DK_PCB[0]), (DK_Y[0] + 8.0, DK_Y[1] - 27.0), (DK_ZC - 12.0, DK_ZC + 12.0))
                + box((DK_PCB[0] - 3.2, DK_PCB[0]), (DK_Y[0] - 0.5, DK_Y[0] + 7.0), (hole_z("J") - 4.5, hole_z("K") + 4.5))
                + box((DK_PCB[0] - 3.2, DK_PCB[0]), (DK_Y[0] - 0.5, DK_Y[0] + 7.0), (hole_z("N") - 4.5, hole_z("O") + 4.5))))
    imu_x = PERF_BACK - 2.5  # under the DevKit, on its pin strip (21.11.; behind the board was tried 22.11.)
    out.append(("gy521", "GY-521 IMU (under the DevKit)",
                box((imu_x - 1.6, imu_x), (hole_y(3) - 15.1, hole_y(3) + 1.3), (hole_z("I") - 1.27, hole_z("P") + 1.27))
                + box((imu_x - 1.6 - 1.0, imu_x - 1.6), (hole_y(3) - 10.0, hole_y(3) - 5.0), (hole_z("L") - 2.0, hole_z("M") + 2.0))))
    pca = box(PCA_X, PCA_Y, (PCA_FACE, PCA_FACE + PCA_T))
    pca += box(HEADER_X, HEADER_Y, (PCA_FACE - PLUG, PCA_FACE))  # plugs on their headers
    pca += box((PCA_X[1] - 8.0, PCA_X[1]), (-5.0, 5.0), (PCA_FACE - 10.0, PCA_FACE))  # V+ terminal
    pca += z_cyl(10.0, PCA_FACE - 13.0, PCA_FACE, PCA_X[1] - 13.0, 12.0)  # capacitor, upright
    pca += box((PCA_X[1] - 20.1, PCA_X[1] - 4.9), (-31.0, -28.6), (PCA_FACE - 8.5, PCA_FACE))  # I2C header (6 pins, between the holes)
    out.append(("pca9685", "PCA9685 + 15 servo plugs (pointing down)", pca))
    out.append(("ubec", "UBEC 8A (on the lid)", box(UBEC["x"], UBEC["y"], UBEC["z"])
                + box((UBEC["x"][1] - 3.0, UBEC["x"][1]), UBEC["jumper_y"], (UBEC["z"][0] + 10.0, UBEC["z"][1] - 10.0))))
    for key, ((c0, c1), (r0, r1), who) in TSR_BODIES.items():
        out.append((key, f"TSR 1-2450 5 V for the {who} (standing on the perfboard)",
                    box((PERF_BACK - TSR_H, PERF_BACK), (hole_y(r1), hole_y(r0)), (HOLE_Z_A + c0 * PITCH, HOLE_Z_A + c1 * PITCH))))
    for z, label in SWITCHES:
        out.append((f"switch_{'main' if z > -30 else 'ubec'}", label,
                    box((SW_X - 4.0, SW_X + 4.0), (IN_Y[0], IN_Y[0] + 10.0), (z - 4.0, z + 4.0))
                    + Manifold.cylinder(WALL + 9.0, 3.0, 3.0, 24).rotate([90, 0, 0]).translate([SW_X, IN_Y[0], z])))
    return out


# ── head (22.11.): ESP32-S3-CAM lying across behind FACE_CAMERA (only ~7.6 mm free there: HEAD_SERVO_SUPPORT and the
# beak servo frame behind it), parts side to the front, SD/USB-C end to the duck's right. The OV3660 sits in the
# new FACE_CAMERA pupil (face_camera.py, V2.11). ToF board behind FACE_TOF. Blocks for the 3D view.
CAM_X = 75.6  # front of the parts side = back face of the FACE_CAMERA plate
CAM_C = (1.0, 109.0)  # (y, z) board centre


def head_components():
    y0, z0 = CAM_C
    pcb = (CAM_X - 3.0 - 1.6, CAM_X - 3.0)
    board = box(pcb, (y0 - 20.0, y0 + 20.0), (z0 - 13.5, z0 + 13.5))
    board += box((pcb[1], CAM_X), (y0 - 19.5, y0 - 4.0), (z0 - 8.0, z0 + 8.0))  # SD slot (camera lifted off it)
    board += box((pcb[1], CAM_X - 1.0), (y0 - 2.0, y0 + 2.0), (z0 - 12.0, z0 + 12.0))  # flex connector
    board += box((pcb[0] - 3.0, pcb[0]), (y0 - 2.0, y0 + 16.0), (z0 - 9.0, z0 + 9.0))  # ESP32-S3 module (back)
    board += box((pcb[0] - 3.2, pcb[0]), (y0 - 20.5, y0 - 13.0), (z0 - 4.5, z0 + 4.5))  # USB-C behind the SD slot
    tof = box((86.6, 88.2), (12.6, 36.9), (101.9, 112.0))
    import face_camera as fcm
    cam = box((fcm.CAM_BACK, fcm.CAM_BACK + fcm.BODY), (-fcm.MOD / 2, fcm.MOD / 2),
              (fcm.AXIS[1] - fcm.MOD / 2, fcm.AXIS[1] + fcm.MOD / 2)) \
        + fcm.x_cyl(fcm.LENS_D, fcm.CAM_BACK + fcm.BODY, fcm.CAM_BACK + fcm.BODY + fcm.LENS_H)
    return [("esp32s3cam", "ESP32-S3-CAM (head board, behind the camera plate)", board),
            ("ov3660", "OV3660 camera (in the FACE_CAMERA pupil, V2.11)", cam),
            ("vl53l0x", "VL53L0X ToF (behind FACE_TOF, approx.)", tof)]


def main():
    from electronics_space_part import part
    from npf_holder_v28 import holder as npf_holder, plate, cover
    c, l = case(), lid()
    comps = components()
    solid = {"case": c, "lid": l, "holder": npf_holder(), "plate": plate(), "cover": cover()}
    for n in ("BODY", "BODY_SHELL_LEFT", "BODY_SHELL_RIGHT"):
        solid[n] = b.to_manifold(part(n))
    report = [f"case x {c.bounding_box()[0]:.1f}..{c.bounding_box()[3]:.1f}, y +-{c.bounding_box()[4]:.1f}, "
              f"z {c.bounding_box()[2]:.1f}..{c.bounding_box()[5]:.1f}; lid back at {l.bounding_box()[0]:.1f}"]
    bad = []
    items = list(solid.items()) + [(i, m) for i, _, m in comps]
    for i, (na, ma) in enumerate(items):
        for nb_, mb in items[i + 1:]:
            if {na, nb_} <= set(solid) and not {na, nb_} & {"case", "lid"}:
                continue  # the duck's own parts against each other: not this script's business
            v = (ma ^ mb).volume()
            if v > 0.05 and not ({na, nb_} == {"npf550", "holder"} or {na, nb_} == {"npf550", "plate"}):
                bad.append(f"  {na} x {nb_}: {v:.1f} mm3")
    report.append("overlaps:\n" + ("\n".join(bad) if bad else "  none"))
    for name, man in (("ducky_electronics_case_v210", c), ("ducky_electronics_lid_v210", l)):
        m = b.to_trimesh(man)
        m.export(b.HERE / "stl" / f"{name}.stl")
        report.append(b.check(name, m))
    print("\n".join(report))
    render(solid, comps)


def render(solid, comps):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from render import draw, style
    cols = {"case": "#e0a030", "lid": "#c08020", "holder": "#4a90d9", "BODY": "#bbbbbb"}
    parts = [(b.to_trimesh(m), cols[n], n) for n, m in solid.items() if n in cols]
    parts += [(b.to_trimesh(m), "#2e9e5b", lab) for _, lab, m in comps]
    fig, axs = plt.subplots(1, 3, figsize=(21, 8))
    for m, col, lab in parts:
        draw(axs[0], m, [0, 0, 0], [0, 1, 0], [0, 2], col, None)
        draw(axs[1], m, [0, 0, -45], [0, 0, 1], [0, 1], col)
        draw(axs[2], m, [-60, 0, 0], [1, 0, 0], [1, 2], col)
    style(axs[0], "side, y = 0 (green: bought parts)", "x", "z")
    style(axs[1], "top, z = -45 (through the PCA)", "x", "y")
    style(axs[2], "from behind, x = -60", "y", "z")
    axs[2].invert_xaxis()
    plt.tight_layout()
    plt.savefig(b.HERE / "png" / "electronics_case_v210.png", dpi=80)


if __name__ == "__main__":
    main()
