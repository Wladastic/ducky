"""NP-F550 holder, V2.13 (25.11.): contacts at the top, not in the bottom plate ("Stifte am besten oben ...
nicht im Deckel"). Assembly frame (mm): x forward, y left, z up. Builds on npf_holder_v28.py (that file stays as V2.9).

The battery still slides in from below (the body shells hang over its front 8 mm), label side to the back, but now
terminals UP. Turning it over about x mirrors y: **+ is on the duck's LEFT (+y) now**, - and the info contact on the
right. The terminals sit 2 mm from the label side, so they are in the free strip behind the shells (npf_top_space.py:
nothing above x < -23.2 for 20 mm).
  - NPF_HOLDER: the V2.9 sleeve plus a front wall for the 21 mm ENEGON pack (26.11.) and 2 screw blocks at the top for the contact plate (45 deg underneath, prints upright).
  - NPF_TOP_PLATE: lies on the sleeve's back strip (x -35.2 .. -23.8), a raised face 0.3 mm into the sleeve stops the
    battery where it was (top z 5.0); a 1.6 mm hole over each terminal for the pin, solder pocket + lead groove on top,
    the grooves run 3.7 mm straight back to the holder's back face.
  - NPF_TOP_COVER: closes pockets and grooves on top. Plate + cover held by 2 M2x10 countersunk (as before).
  - NPF_BOTTOM_LID: closes the bottom (the old plate's 2 M2x10), no contacts; 2 PLA leaf springs press the battery up
    against the top plate (0.5-1.5 mm preload for a 70.0-71.0 long pack), so the pins stay in the sockets while he walks.
  - The leads leave the top plate at the back at z 7.8, y +-16.7, straight into the electronics case front plate:
    2 holes of 4 mm there (drill an already printed case; in the case they run down between front plate and perfboard,
    3.5 mm gap).
  .venv/bin/python npf_holder_v213.py   (writes stl/ducky_npf_holder_v213.stl, stl/ducky_npf_top_plate.stl,
      stl/ducky_npf_top_cover.stl, stl/ducky_npf_bottom_lid.stl, png/npf_holder_v213.png)"""
import numpy as np
from manifold3d import Manifold

import build_mf90 as b
from build_mf90 import box
from electronics_space_part import part
import npf_holder_v28 as v28
from npf_holder_v28 import BACK_IN, BACK_OUT, BAT_Z0, BODY_FACE, BOTTOM, NPF, PLATE_SCREWS, PLATE_X, PLATE_Y, TOP, W_IN, \
    x_cyl, z_cyl

BAT_TOP = BAT_Z0 + NPF[2]  # 5.0, unchanged (the top plate stops the battery here)
# ENEGON NP-F550 (24.11., ruler): 21 thick, 38 wide, 70 long; datasheet NP-F550 20.5 x 38.2 x 70.6. Its sockets sit
# where the old pack's did (25.11.), measured from the label side. A front wall takes up the 3 mm the old 24 mm
# pack needed, so the label side stays at the back wall and the pins line up.
ENEGON = (21.0, 38.2, 70.6)
LEN_RANGE = (70.0, 71.0)  # the springs reach both
FRONT_IN = BACK_IN + 0.2 + ENEGON[0] + 0.3  # inner face of the new front wall
FRONT_OUT = -9.6  # BODY starts at x -9.5
TERM_X = v28.TERM_X  # -31.5: 2 mm from the label side, as measured with the gauge
DY = v28.TERM["dy"]  # 16.7
PLUS_Y, MINUS_Y = +DY, -DY  # battery turned over about x: + now on the left (+y)
INFO_Y = -(DY - 7.5)  # info contact next to -, now on the right
ROOF_X = (BACK_OUT, -23.8)  # the shells come down at x > -23.2
ROOF_Y = 27.0
ROOF_T = 3.0
COVER_T = 1.6
ROOF_Z = (TOP, TOP + ROOF_T)  # 5.3 .. 8.3 on the wall tops
GROOVE_W, GROOVE_D, COVER_GROOVE_D = 3.6, 1.8, 0.8  # two 22 AWG cores side by side per pole
LEAD_Z = ROOF_Z[1] - GROOVE_D + (GROOVE_D + COVER_GROOVE_D) / 2  # 7.8: centre of the channel = case hole height
ROOF_SCREWS = ((-29.5, -24.2), (-29.5, 24.2))  # (x, y), M2 vertical into the new top blocks
BLOCK_H = 9.0
CASE_HOLE_D = 4.0
# bottom lid: as thick as plate + cover were, so the same M2x10 hold it
LID_T = 4.6
# bump top relaxed 0.5 above the bottom of a 70.0 pack: preload 0.5 (70.0 long) .. 1.5 mm (71.0)
SPRING = dict(len=19.0, w=13.0, t=1.2, gap=0.8)
SPRING["bump"] = (BAT_TOP - LEN_RANGE[0] + 0.5) - BOTTOM
SPRINGS = ((-1, 9.0), (+1, -9.0))  # (direction of the free end along x, y): one root at the front, one at the back


def holder():
    h = v28.holder()
    # front wall for the 21 mm pack (the BODY face was the front for the 24 mm one)
    h += box((FRONT_IN, FRONT_OUT), (-W_IN / 2 - 0.01, W_IN / 2 + 0.01), (BOTTOM, TOP))
    for x, y in ROOF_SCREWS:
        s = np.sign(y)
        y_in, y_out = s * W_IN / 2, y + 2.8 * s
        blk = box((x - 3.5, x + 3.5), sorted((y_in, y_out)), (TOP - BLOCK_H, TOP))
        # 45 deg underneath down to the wall, so it prints upright without support
        wedge = (box((x - 3.5, x + 3.5), sorted((y_in, y_out)), (TOP - BLOCK_H, TOP - BLOCK_H + 0.01))
                 + box((x - 3.5, x + 3.5), sorted((y_in, s * (W_IN / 2 + 2.0))), (TOP - BLOCK_H - abs(y_out - y_in), TOP - BLOCK_H))).hull()
        h += blk + wedge
        h -= z_cyl(1.6, TOP - 7.0, TOP + 1, x, y, 24)
    return h


def _marks(m, z0, z1, top_view):
    """+ at PLUS_Y, - at MINUS_Y, engraved between z0 and z1 next to the pins (inside the sleeve outline)."""
    px = TERM_X + 6.0
    m -= box((px - 2.5, px + 2.5), (PLUS_Y - 1.0 - 0.5, PLUS_Y - 1.0 + 0.5), (z0, z1))
    m -= box((px - 0.5, px + 0.5), (PLUS_Y - 1.0 - 2.5, PLUS_Y - 1.0 + 2.5), (z0, z1))
    m -= box((px - 2.5, px + 2.5), (MINUS_Y + 0.5, MINUS_Y + 1.5), (z0, z1))
    return m


def top_plate():
    p = box(ROOF_X, (-ROOF_Y, ROOF_Y), ROOF_Z)
    # raised face into the sleeve: the battery stops at its old top (5.0); the shell lip is at 5.0-5.1 in front
    p += box((BACK_IN + 0.3, ROOF_X[1]), (-W_IN / 2 + 0.3, W_IN / 2 - 0.3), (BAT_TOP, TOP + 0.01))
    for x, y in ROOF_SCREWS:
        p -= z_cyl(2.3, BAT_TOP - 1, ROOF_Z[1] + 1, x, y, 24)
    for y in (PLUS_Y, MINUS_Y):
        p -= z_cyl(1.6, BAT_TOP - 1, ROOF_Z[1] + 1, TERM_X, y, 24)
        p -= z_cyl(3.6, ROOF_Z[1] - GROOVE_D, ROOF_Z[1] + 1, TERM_X, y, 32)  # solder blob
        p -= box((ROOF_X[0] - 1, TERM_X), (y - GROOVE_W / 2, y + GROOVE_W / 2), (ROOF_Z[1] - GROOVE_D, ROOF_Z[1] + 1))
    # info contact stays free
    p -= box((BACK_IN, BACK_IN + v28.INFO["depth_x"]), (INFO_Y - v28.INFO["w"] / 2, INFO_Y + v28.INFO["w"] / 2),
             (BAT_TOP - 1, BAT_TOP + 0.8))
    p = _marks(p, BAT_TOP - 1, BAT_TOP + 0.5, False)  # on the face the battery touches
    p = _marks(p, ROOF_Z[1] - 0.5, ROOF_Z[1] + 1, True)  # on top, where the leads are soldered
    return p


def top_cover():
    z0, z1 = ROOF_Z[1], ROOF_Z[1] + COVER_T
    c = box(ROOF_X, (-ROOF_Y, ROOF_Y), (z0, z1))
    for x, y in ROOF_SCREWS:
        c -= z_cyl(2.3, z0 - 1, z1 + 1, x, y, 24)
        c -= Manifold.cylinder(1.3, 1.15, 2.1, 32).translate([x, y, z1 - 1.3 + 0.01])  # countersink from above
    for y in (PLUS_Y, MINUS_Y):
        c -= z_cyl(3.6, z0 - 1, z0 + COVER_GROOVE_D, TERM_X, y, 32)
        c -= box((ROOF_X[0] - 1, TERM_X), (y - GROOVE_W / 2, y + GROOVE_W / 2), (z0 - 1, z0 + COVER_GROOVE_D))
    return _marks(c, z1 - 0.5, z1 + 1, True)


def bottom_lid():
    z1 = BOTTOM
    z0 = z1 - LID_T
    lid = box(PLATE_X, (-PLATE_Y, PLATE_Y), (z0, z1))
    for x, y in PLATE_SCREWS:
        lid -= z_cyl(2.3, z0 - 1, z1 + 1, x, y, 24)
        lid -= Manifold.cylinder(1.3, 2.1, 1.15, 32).translate([x, y, z0 - 0.01])
    sp = SPRING
    xc = (BACK_IN + 0.2 + FRONT_IN) / 2  # under the middle of the pack
    for d, y in SPRINGS:
        root, tip = xc - d * sp["len"] / 2, xc + d * sp["len"] / 2
        xs = sorted((root, tip + d * 1.0))
        ys = (y - sp["w"] / 2, y + sp["w"] / 2)
        # slot around the tongue, through the lid
        lid -= box(xs, (ys[0] - sp["gap"], ys[1] + sp["gap"]), (z0 - 1, z1 + 1))
        tongue = box(sorted((root - d * 0.01, tip)), ys, (z1 - sp["t"], z1))
        # bump at the free end: 0.4 to the battery bottom + 0.8 preload
        bx = sorted((tip - d * 4.0, tip))
        tongue += box(bx, (ys[0] + 1.0, ys[1] - 1.0), (z1 - 0.01, z1 + sp["bump"]))
        lid += tongue
    # arrow on top pointing back (label side of the battery goes there), engraved
    zc = z1 - 0.5
    ax = BACK_IN + 13.0
    lid -= box((ax - 4.0, ax + 3.0), (-0.6, 0.6), (zc, z1 + 1))
    for k in range(4):
        lid -= box((ax - 4.0 + k * 0.8, ax - 3.2 + k * 0.8), (-0.6 - k * 0.6, 0.6 + k * 0.6), (zc, z1 + 1))
    return lid


def spring_force():
    """Cantilever: F = 3 E I d / L^3, PLA E ~3500 MPa; d for the shortest and the longest pack."""
    sp = SPRING
    i = sp["w"] * sp["t"] ** 3 / 12
    out = []
    for length in LEN_RANGE:
        d = BOTTOM + sp["bump"] - (BAT_TOP - length)
        out.append((length, d, 3 * 3500 * i * d / sp["len"] ** 3, 1.5 * sp["t"] * d / sp["len"] ** 2))
    return out


def main():
    h, p, c, lid = holder(), top_plate(), top_cover(), bottom_lid()
    battery = box((BACK_IN + 0.2, BACK_IN + 0.2 + ENEGON[0]), (-ENEGON[1] / 2, ENEGON[1] / 2), (BAT_TOP - ENEGON[2], BAT_TOP))
    report = [f"battery x {BACK_IN + 0.2:.1f}..{BACK_IN + 0.2 + ENEGON[0]:.1f} (front wall {FRONT_IN:.1f}), z {BAT_TOP - ENEGON[2]:.1f}..{BAT_TOP:.1f}; "
              f"terminals x {TERM_X:.1f}, + y {PLUS_Y:+.1f}, - y {MINUS_Y:+.1f}, info y {INFO_Y:+.1f}",
              f"top plate z {ROOF_Z[0]:.1f}..{ROOF_Z[1]:.1f}, cover to {ROOF_Z[1] + COVER_T:.1f}; leads leave at z {LEAD_Z:.1f}",
              "springs: " + "; ".join(f"{L:.1f} long: {d:.2f} mm, {f:.1f} N each, strain {e * 100:.2f} %" for L, d, f, e in spring_force())
              + " (PLA yield ~2 %)"]
    others = ["BODY", "BODY_SHELL_LEFT", "BODY_SHELL_RIGHT"]
    from electronics_space import scene
    others += [n for n in scene.graph.nodes_geometry if n not in others + ["BATTERY", "ENCLOSURE_FOR_V1"]
               and not n.startswith("sim_")]
    import electronics_case_v210 as ec
    mine = (("battery", battery), ("holder", h), ("top plate", p), ("top cover", c), ("bottom lid", lid))
    for name, o in [(n, None) for n in others] + [("ELECTRONICS_CASE", ec.case())]:
        try:
            o = o if o is not None else b.to_manifold(part(name))
        except Exception:
            continue
        hits = [f"{lab} {(o ^ m).volume():.1f}" for lab, m in mine if (o ^ m).volume() > 0.05]
        if hits:
            report.append(f"{name}: " + ", ".join(hits) + " mm3")
    pairs = [("battery", "holder"), ("battery", "top plate"), ("battery", "bottom lid"), ("holder", "top plate"),
             ("holder", "bottom lid"), ("top plate", "top cover")]
    dm = dict(mine)
    report.append("; ".join(f"{a} vs {q} {(dm[a] ^ dm[q]).volume():.2f}" for a, q in pairs) + " mm3")
    for name, man in (("ducky_npf_holder_v213", h), ("ducky_npf_top_plate", p), ("ducky_npf_top_cover", c),
                      ("ducky_npf_bottom_lid", lid)):
        m = b.to_trimesh(man)
        m.export(b.HERE / "stl" / f"{name}.stl")
        report.append(b.check(name, m))
    print("\n".join(report))
    render(h, p, c, lid, battery, ec.case())


def render(h, p, c, lid, battery, case):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from render import draw, style
    parts = [(b.to_trimesh(h), "#4a90d9", "NPF_HOLDER"), (b.to_trimesh(p), "#d9534f", "NPF_TOP_PLATE"),
             (b.to_trimesh(c), "#e0a030", "NPF_TOP_COVER"), (b.to_trimesh(lid), "#9b59b6", "NPF_BOTTOM_LID"),
             (b.to_trimesh(battery), "#888888", "NP-F550"), (b.to_trimesh(case), "#5cb85c", "ELECTRONICS_CASE"),
             (part("BODY_SHELL_LEFT"), "#bbbbbb", "BODY_SHELL")]
    fig, axs = plt.subplots(1, 3, figsize=(21, 8))
    for m, col, lab in parts:
        for ax, o, n, k, l in ((axs[0], [0, PLUS_Y, 0], [0, 1, 0], [0, 2], lab),
                               (axs[1], [0, 0, ROOF_Z[1] - 0.9], [0, 0, 1], [0, 1], None),
                               (axs[2], [TERM_X, 0, 0], [1, 0, 0], [1, 2], None)):
            try:
                draw(ax, m, o, n, k, col, l) if l else draw(ax, m, o, n, k, col)
            except ValueError:
                pass
    style(axs[0], f"side, y = {PLUS_Y:+.1f} (through the + contact)", "x", "z")
    style(axs[1], f"top, z = {ROOF_Z[1] - 0.9:.1f} (pin pockets and lead grooves)", "x", "y")
    style(axs[2], f"x = {TERM_X:.1f} (through both contacts), seen from behind", "y", "z")
    axs[2].invert_xaxis()
    axs[0].legend(loc="lower left", fontsize=8)
    plt.tight_layout()
    plt.savefig(b.HERE / "png" / "npf_holder_v213.png", dpi=80)


if __name__ == "__main__":
    main()
