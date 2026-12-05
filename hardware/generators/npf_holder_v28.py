"""NP-F550 holder, V2.8 (20.11.). Assembly frame (mm): x forward, y left, z up.

Battery measured 38.6 x 71 x 24 (not the 20.6 datasheet depth). The BODY_SHELL back edges hang down to z 5.9 over
the front 8 mm of the battery, so it cannot go in from the top: the holder is a sleeve open at the bottom, the battery
slides in from below, terminals down, label side to the back (towards the electronics case).
NPF_CONTACT_PLATE closes the bottom and carries the two contacts; NPF_CONTACT_COVER (21.11., V2.9) closes the plate's
underside (solder joints and leads were bare there). Both held by the same 2 M2x10 countersunk screws (5.4 mm grip in
the holder). The lead grooves become closed channels (plate groove 1.6 + cover groove 0.8 deep, 2.8 wide), the leads
leave insulated at the back edge.
Terminals (gauge test 20.11. fitted): 33.4 mm centre to centre, 2.6 mm from the side edges, 2.0 mm from the label side.
Polarity, battery terminals down, label side to the back: + on the duck's right (-y), - on the left (+y), the
rectangular info contact next to - stays free (pocket).
Contact: a 1.6 mm hole through the plate at each terminal for a pin (header pin, solid wire or M2 screw from below),
groove under the plate to the back edge for the soldered lead.
Case screws: 4 pilots (2.8, M3) in the back face at (y, z) = (+-24.2, -12.3), (+-24.3, -60.0), outside the battery.
  .venv/bin/python npf_holder_v28.py   (writes stl/ducky_npf_holder.stl, stl/ducky_npf_contact_plate.stl,
                                         stl/ducky_npf_contact_cover.stl, png/npf_holder_v28.png)"""
import numpy as np
from manifold3d import Manifold

import build_mf90 as b
from build_mf90 import box
from electronics_space_part import part

NPF = (24.0, 38.6, 71.0)  # x (label side at the back), y, z
BODY_FACE = -9.3
BACK_IN = -33.7  # inside 24.4 deep
BACK_OUT = -35.2  # = the old boss ends (case front face)
W_IN = 39.2
BOTTOM = -66.4  # sleeve bottom = plate top face outside the sleeve
PLATFORM = 0.4  # plate's raised part inside the sleeve (battery top 5.0, shell lip 5.1)
BAT_Z0 = BOTTOM + PLATFORM  # battery bottom
TOP = BAT_Z0 + NPF[2] + 0.3  # walls up to the battery top (shell lip at 5.9 above the front part)
PLATE_T = 3.0
COVER_T = 1.6  # under the plate; M2x10: 10 - 3.0 - 1.6 = 5.4 mm in the holder's 7 mm pilot
TERM = dict(dy=NPF[1] / 2 - 2.6, dx=2.0, hole=1.6)  # from the label side (battery back face)
TERM_X = BACK_IN + 0.2 + TERM["dx"]
INFO = dict(y=TERM["dy"] - 7.5, w=6.0, depth_x=5.0)  # info contact next to -, label side
CASE_SCREWS = ((-24.2, -12.3), (24.2, -12.3), (-24.3, -60.0), (24.3, -60.0))
PLATE_SCREWS = ((-25.0, -24.2), (-25.0, 24.2))  # (x, y), M2 vertical
PLATE_X = (BACK_OUT, BODY_FACE - 0.2)
PLATE_Y = 27.0


def x_cyl(d, x0, x1, y, z, seg=40):
    return Manifold.cylinder(x1 - x0, d / 2, d / 2, seg).rotate([0, 90, 0]).translate([x0, y, z])


def z_cyl(d, z0, z1, x, y, seg=40):
    return Manifold.cylinder(z1 - z0, d / 2, d / 2, seg).translate([x, y, z0])


def holder():
    m = b.to_manifold(part("BATTERY"))
    m -= box((-60, 0), (-40, 40), (TOP, 40))  # old walls above the battery top
    # back wall, side walls up to TOP
    m += box((BACK_OUT, BACK_IN + 0.01), (-W_IN / 2 - 2.0, W_IN / 2 + 2.0), (BOTTOM, TOP))
    for s in (-1, 1):
        m += box((BACK_OUT, BODY_FACE - 0.3), sorted((s * W_IN / 2, s * (W_IN / 2 + 2.0))), (BOTTOM, TOP))
    # case screw blocks (the two at the bottom are new: the old ones sat behind the battery)
    for y, z in CASE_SCREWS:
        m += box((BACK_OUT, BACK_OUT + 7.0), sorted((y - 3.0 * np.sign(y), y + 2.7 * np.sign(y))), (z - 3.0, z + 3.0))
    # plate screw blocks at the bottom outside the side walls
    for x, y in PLATE_SCREWS:
        m += box((x - 3.5, x + 3.5), sorted((np.sign(y) * W_IN / 2, y + 2.8 * np.sign(y))), (BOTTOM, BOTTOM + 9.0))
    # the battery space, open at the bottom
    m -= box((BACK_IN, BODY_FACE + 0.5), (-W_IN / 2, W_IN / 2), (BOTTOM - 5, TOP + 5))
    m -= box((-60, 0), (-40, 40), (BOTTOM - 10, BOTTOM))
    for y, z in CASE_SCREWS:
        m -= x_cyl(2.8, BACK_OUT - 1, BACK_OUT + 6.5, y, z, 32)
    for x, y in PLATE_SCREWS:
        m -= z_cyl(1.6, BOTTOM - 1, BOTTOM + 7.0, x, y, 24)
    return m


def plate():
    p = box(PLATE_X, (-PLATE_Y, PLATE_Y), (BOTTOM - PLATE_T, BOTTOM))
    p += box((BACK_IN + 0.3, BODY_FACE - 0.3), (-W_IN / 2 + 0.3, W_IN / 2 - 0.3), (BOTTOM - 0.01, BAT_Z0))
    for x, y in PLATE_SCREWS:  # M2 through (the countersink is in the cover since V2.9)
        p -= z_cyl(2.3, BOTTOM - PLATE_T - 1, BOTTOM + 1, x, y, 24)
    for s in (-1, 1):
        y = s * TERM["dy"]
        p -= z_cyl(TERM["hole"], BOTTOM - PLATE_T - 1, BAT_Z0 + 1, TERM_X, y, 24)
        # lead groove under the plate, from the pin to the back edge
        p -= box((PLATE_X[0] - 1, TERM_X + 1.5), (y - 1.4, y + 1.4), (BOTTOM - PLATE_T - 1, BOTTOM - PLATE_T + 1.6))
        p -= z_cyl(3.6, BOTTOM - PLATE_T - 1, BOTTOM - PLATE_T + 1.6, TERM_X, y, 32)  # solder blob
    # info contact stays free
    p -= box((BACK_IN, BACK_IN + INFO["depth_x"]), (INFO["y"] - INFO["w"] / 2, INFO["y"] + INFO["w"] / 2),
             (BAT_Z0 - 0.8, BAT_Z0 + 1))
    # marks on the platform: + at -y, - at +y, engraved 0.5
    zc = BAT_Z0 - 0.5
    px, py = TERM_X + 6.0, -TERM["dy"] + 1.0
    p -= box((px - 2.5, px + 2.5), (py - 0.5, py + 0.5), (zc, BAT_Z0 + 1))
    p -= box((px - 0.5, px + 0.5), (py - 2.5, py + 2.5), (zc, BAT_Z0 + 1))
    p -= box((px - 2.5, px + 2.5), (TERM["dy"] - 1.5, TERM["dy"] - 0.5), (zc, BAT_Z0 + 1))
    # same marks under the plate (where the leads are soldered)
    zb = BOTTOM - PLATE_T - 1
    p -= box((px - 2.5, px + 2.5), (py - 0.5, py + 0.5), (zb, zb + 1.5))
    p -= box((px - 0.5, px + 0.5), (py - 2.5, py + 2.5), (zb, zb + 1.5))
    p -= box((px - 2.5, px + 2.5), (TERM["dy"] - 1.5, TERM["dy"] - 0.5), (zb, zb + 1.5))
    # arrow on the platform pointing to the back: label side of the battery goes there
    ax, ay = BACK_IN + 13.0, 0.0
    p -= box((ax - 4.0, ax + 3.0), (ay - 0.6, ay + 0.6), (zc, BAT_Z0 + 1))
    for k in range(4):  # head at the back end (tip at ax - 4)
        p -= box((ax - 4.0 + k * 0.8, ax - 3.2 + k * 0.8), (ay - 0.6 - k * 0.6, ay + 0.6 + k * 0.6), (zc, BAT_Z0 + 1))
    return p


def cover():
    """Closes the plate's underside: same outline, the screws' countersinks, the lower half of the lead channels."""
    z1 = BOTTOM - PLATE_T
    z0 = z1 - COVER_T
    c = box(PLATE_X, (-PLATE_Y, PLATE_Y), (z0, z1))
    for x, y in PLATE_SCREWS:
        c -= z_cyl(2.3, z0 - 1, z1 + 1, x, y, 24)
        c -= Manifold.cylinder(1.3, 2.1, 1.15, 32).translate([x, y, z0 - 0.01])
    for s in (-1, 1):
        y = s * TERM["dy"]
        c -= box((PLATE_X[0] - 1, TERM_X + 1.5), (y - 1.4, y + 1.4), (z1 - 0.8, z1 + 1))
        c -= z_cyl(3.6, z1 - 0.8, z1 + 1, TERM_X, y, 32)
    # + / - under the cover (seen from below, as on the plate)
    px, py = TERM_X + 6.0, -TERM["dy"] + 1.0
    zb = z0 - 1
    c -= box((px - 2.5, px + 2.5), (py - 0.5, py + 0.5), (zb, z0 + 0.5))
    c -= box((px - 0.5, px + 0.5), (py - 2.5, py + 2.5), (zb, z0 + 0.5))
    c -= box((px - 2.5, px + 2.5), (TERM["dy"] - 1.5, TERM["dy"] - 0.5), (zb, z0 + 0.5))
    return c


def main():
    h, p, c = holder(), plate(), cover()
    battery = box((BACK_IN + 0.2, BACK_IN + 0.2 + NPF[0]), (-NPF[1] / 2, NPF[1] / 2), (BAT_Z0, BAT_Z0 + NPF[2]))
    report = [f"battery {BACK_IN + 0.2:.1f}..{BACK_IN + 0.2 + NPF[0]:.1f} x, z {BAT_Z0:.1f}..{BAT_Z0 + NPF[2]:.1f}; "
              f"terminals x {TERM_X:.1f}, y +-{TERM['dy']:.1f}"]
    others = ["BODY", "BODY_SHELL_LEFT", "BODY_SHELL_RIGHT"]
    from electronics_space import scene
    others += [n for n in scene.graph.nodes_geometry if n not in others + ["BATTERY", "ENCLOSURE_FOR_V1"]
               and not n.startswith("sim_")]
    for name in others:
        try:
            o = b.to_manifold(part(name))
        except Exception:
            continue
        hits = [(lab, (o ^ m).volume()) for lab, m in (("battery", battery), ("holder", h), ("plate", p), ("cover", c))]
        hits = [f"{lab} {v:.1f}" for lab, v in hits if v > 0.05]
        if hits:
            report.append(f"{name}: " + ", ".join(hits) + " mm3")
    report.append(f"battery vs holder {(battery ^ h).volume():.2f}, vs plate {(battery ^ p).volume():.2f}, "
                  f"holder vs plate {(h ^ p).volume():.2f}, plate vs cover {(p ^ c).volume():.2f} mm3")
    for name, man in (("ducky_npf_holder", h), ("ducky_npf_contact_plate", p), ("ducky_npf_contact_cover", c)):
        m = b.to_trimesh(man)
        m.export(b.HERE / "stl" / f"{name}.stl")
        report.append(b.check(name, m))
    print("\n".join(report))
    render(h, p, battery, c)


def render(h, p, battery, c):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from render import draw, style
    parts = [(b.to_trimesh(h), "#4a90d9", "NPF_HOLDER"), (b.to_trimesh(p), "#d9534f", "NPF_CONTACT_PLATE"),
             (b.to_trimesh(c), "#e0a030", "NPF_CONTACT_COVER"), (b.to_trimesh(battery), "#888888", "NP-F550"), (part("BODY"), "#bbbbbb", "BODY"),
             (part("BODY_SHELL_LEFT"), "#9fd39f", "BODY_SHELL")]
    fig, axs = plt.subplots(1, 3, figsize=(20, 8))
    for m, col, lab in parts:
        for ax, o, n, k, l in ((axs[0], [0, TERM["dy"], 0], [0, 1, 0], [0, 2], lab),
                               (axs[1], [0, 0, BAT_Z0 + 0.3], [0, 0, 1], [0, 1], None),
                               (axs[2], [TERM_X, 0, 0], [1, 0, 0], [1, 2], None)):
            try:
                draw(ax, m, o, n, k, col, l) if l else draw(ax, m, o, n, k, col)
            except ValueError:  # part not cut by this plane
                pass
    style(axs[0], f"side, y = {TERM['dy']:.1f} (through the - contact)", "x", "z")
    style(axs[1], "top, platform face", "x", "y")
    style(axs[2], f"x = {TERM_X:.1f} (through both contacts), seen from behind", "y", "z")
    axs[2].invert_xaxis()
    axs[0].legend(loc="upper right", fontsize=8)
    plt.tight_layout()
    plt.savefig(b.HERE / "png" / "npf_holder_v28.png", dpi=80)


if __name__ == "__main__":
    main()
