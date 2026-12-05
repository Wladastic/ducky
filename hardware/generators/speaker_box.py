"""Sound box for the 40 mm speaker (4 ohm 3 W): a closed back chamber (cup) with a grille cover that
clamps the speaker flange. Goes on the back of the new electronics case, facing backwards; two M3 screws
through the cover lugs and the cup bosses into the case wall (M3 x 35, nut or heat insert in the case).

Speaker (measured 16.11.): flange 40 x 3 mm, 1.5 mm step inwards, basket 37 -> 33 mm over 9 mm,
magnet 18 x 5 mm, 19 mm deep in total (cone front up to 2 mm before the flange).
Box axis = z: z 0 is the closed back that sits on the case, the grille is at the top.
  python speaker_box.py  ->  stl/speaker_box_40mm*.stl + png/speaker_box_section.png"""
from pathlib import Path

import matplotlib
import numpy as np
import trimesh

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from build_mf90 import cyl, to_trimesh  # noqa: E402

OUT = Path(__file__).parent / "stl"
FLANGE_D, FLANGE_T = 40.0, 3.0
BASKET_D, BASKET_L = 37.0, 9.0
MAGNET_D, MAGNET_L = 18.0, 5.0
CONE_FRONT = 2.0  # cone/surround in front of the flange
FIT = 0.4  # radial clearance
WALL, FLOOR, AIR = 2.2, 2.4, 6.0  # air behind the magnet
TOP_T = 2.0  # grille plate
LEDGE_Z = FLOOR + AIR + MAGNET_L + BASKET_L  # flange rests here
RIM_Z = LEDGE_Z + FLANGE_T + CONE_FRONT + 1.0  # room for the cone in front of the flange
OUTER_D = FLANGE_D + 2 * FIT + 2 * WALL
SCREW_D, BOSS_D = 3.4, 7.5
BOSS_R = OUTER_D / 2 + BOSS_D / 2 - 1.5  # boss centres from the axis (overlap the wall)
CABLE_D = 3.5


def cup():
    body = cyl(OUTER_D, 0, RIM_Z)
    for s in (1, -1):
        body += cyl(BOSS_D, 0, RIM_Z, u=0, w=s * BOSS_R)
    body -= cyl(BASKET_D + 2 * FIT, FLOOR, LEDGE_Z + 0.01)  # chamber
    body -= cyl(FLANGE_D + 2 * FIT, LEDGE_Z, RIM_Z + 1)  # flange seat and cone room
    for s in (1, -1):
        body -= cyl(SCREW_D, -1, RIM_Z + 1, u=0, w=s * BOSS_R)
    # cable hole through the side wall just below the flange (solder tabs sit on the basket rim)
    hole = cyl(CABLE_D, 0, OUTER_D, seg=32).rotate([0, 90, 0]).translate([0, 0, LEDGE_Z - CABLE_D / 2 - 0.8])
    return body - hole


def cover():
    plate = cyl(OUTER_D, 0, TOP_T)
    for s in (1, -1):
        plate += cyl(BOSS_D, 0, TOP_T, u=0, w=s * BOSS_R)
    # clamp ring presses the flange onto the ledge, the cone moves freely inside it
    gap = RIM_Z - (LEDGE_Z + FLANGE_T)
    plate += cyl(FLANGE_D - 0.2, -gap, 0) - cyl(FLANGE_D - 2.4, -gap - 1, 1)  # presses only the outer 1.1 mm of the flange
    for s in (1, -1):
        plate -= cyl(SCREW_D, -gap - 1, TOP_T + 1, u=0, w=s * BOSS_R)
    # grille: hex pattern of 2.6 mm holes inside 33 mm
    pitch, hole = 3.6, 2.6
    for i in range(-6, 7):
        for j in range(-6, 7):
            x = (i + 0.5 * (j % 2)) * pitch
            y = j * pitch * np.sqrt(3) / 2
            if np.hypot(x, y) < 33 / 2 - hole / 2:
                plate -= cyl(hole, -1, TOP_T + 1, u=x, w=y, seg=16)
    return plate


def speaker_outline():
    """(r, z) polygon of the speaker as it sits in the cup."""
    z0 = LEDGE_Z
    return np.array([(0, z0 - BASKET_L - MAGNET_L), (MAGNET_D / 2, z0 - BASKET_L - MAGNET_L), (MAGNET_D / 2, z0 - BASKET_L),
                     (33 / 2, z0 - BASKET_L), (BASKET_D / 2, z0), (FLANGE_D / 2, z0), (FLANGE_D / 2, z0 + FLANGE_T),
                     (16, z0 + FLANGE_T + CONE_FRONT), (0, z0 + FLANGE_T + CONE_FRONT)])


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    c, k = to_trimesh(cup()), to_trimesh(cover())
    c.export(OUT / "speaker_box_40mm.stl")
    k.export(OUT / "speaker_box_40mm_grille.stl")
    air = np.pi * ((BASKET_D / 2 + FIT) ** 2 * (LEDGE_Z - FLOOR)) - np.pi * (MAGNET_D / 2) ** 2 * MAGNET_L \
        - np.pi / 3 * BASKET_L * ((BASKET_D / 2) ** 2 + (BASKET_D / 2) * 16.5 + 16.5 ** 2) * 0.35  # basket mostly open
    for name, m in (("box", c), ("grille", k)):
        ext = m.bounds[1] - m.bounds[0]
        print(f"{name}: {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm, watertight {m.is_watertight}, "
              f"{m.volume / 1000 * 1.24 * 0.6:.0f} g PLA at ~60 % fill")
    print(f"total height with grille {RIM_Z + TOP_T:.1f} mm, screw spacing {2 * BOSS_R:.1f} mm, back chamber ~{air / 1000:.0f} cm3")
    # section through the axis with the speaker drawn in
    fig, ax = plt.subplots(figsize=(6, 4.5))
    for m, col in ((c, "#8aa"), (k.copy().apply_translation([0, 0, RIM_Z]), "#c96")):
        sec = m.section(plane_origin=[0, 0, 0], plane_normal=[1, 0, 0])
        if sec is not None:
            for e in sec.discrete:
                ax.fill(e[:, 1], e[:, 2], color=col, alpha=0.8, lw=0.5, ec="k")
    sp = speaker_outline()
    ax.fill(np.r_[sp[:, 0], -sp[::-1, 0]], np.r_[sp[:, 1], sp[::-1, 1]], color="#444", alpha=0.6, label="speaker")
    ax.set_aspect("equal")
    ax.set_xlabel("mm")
    ax.set_title("speaker box, cut through the axis (grille on top, back side down)")
    ax.legend(loc="lower right")
    Path("png").mkdir(exist_ok=True)
    fig.savefig("png/speaker_box_section.png", dpi=130, bbox_inches="tight")
    print("png/speaker_box_section.png")
