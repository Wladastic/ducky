"""Neck pitch keeps its rear support, as at the ankle: mf90_frame_pivot.stl has a closed back with
a Ø5.8 pin in the Ø6 hole of the right body shell where the 1910's rear disc was bolted, and the
MF90 output moves out by ANKLE_DISC_S, so the left shell's disc lobe moves out with it.
Head pitch stays single-sided: moving the front arm of HEAD_PIT_ out the same way made it hit
the head at -25 deg roll, so the MF90 reaches back through a window in its rear arm instead.
Also writes both body shells with the small relief behind the hip yaw MF90."""
import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold
from shapely.geometry import Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

import build_mf90 as b
import head_build as hb

ENV_P = b.mf90_envelope(b.ANKLE_SHAFT_TOP, b.CLEAR)
DISC_ROOM = b.cyl(b.DISC_D + 1.0, b.ANKLE_DISC_S - b.HUB_L - 0.5, b.ANKLE_DISC_S + b.DISC_T - 0.01)
PIVOT = b.ankle_frame(pivot=True)


def tm(man):
    return b.to_trimesh(man)


def section_poly(man, s):
    sec = tm(man).section(plane_origin=[0, 0, s], plane_normal=[0, 0, 1])
    return unary_union([Polygon(d[:, :2]).buffer(0) for d in sec.discrete]) if sec is not None else Polygon()


def prism(poly, s0, s1):
    polys = [poly] if poly.geom_type == "Polygon" else list(poly.geoms)
    rings = [np.asarray(orient(p, 1.0).exterior.coords)[:-1] for p in polys if p.area > 0.5]
    return Manifold.extrude(CrossSection(rings), s1 - s0).translate([0, 0, s0])


def need_pivot(M, joint, lo, hi):
    origin, axis = hb.axis_of(joint)
    deg = np.arange(lo, hi + 0.1, 5)
    return hb.swept(b.place(ENV_P, M), origin, axis, deg) - hb.swept(b.place(hb.BODY, M), origin, axis, deg)


def in_servo(mesh, M):
    return b.to_manifold(mesh.copy().apply_transform(np.linalg.inv(M)))


def move_lobe(L, delta):
    """Left shell in neck servo coordinates: the disc lobe (s 3.6..6.6) is what the s = 5 section
    has beyond the wall that continues at s = 8.5."""
    diff = section_poly(L, 5.0).difference(section_poly(L, 8.5).buffer(0.3))
    keep = [g for g in getattr(diff, "geoms", [diff]) if g.area > 5 and np.hypot(g.centroid.x, g.centroid.y) < 15]
    lobe_area = unary_union(keep).buffer(0.2)
    region = prism(lobe_area, 3.0, 7.2)
    lobe = L ^ region
    moved = lobe.translate([0, 0, delta])
    s0, s1 = moved.bounding_box()[2], moved.bounding_box()[5]
    # the 0.3 mm left between lobe and wall is closed again where the lobe lands
    band = lobe_area.buffer(0.6).difference(lobe_area.buffer(-0.3)).intersection(section_poly(L, (s0 + s1) / 2).buffer(0.6))
    return (L - region) + moved + prism(band, s0 + 0.05, s1 - 0.05), lobe.volume()


if __name__ == "__main__":
    parts = hb.registered()
    M30 = hb.servo_placement("neck_pitch_joint")[0]
    M31 = hb.servo_placement("head_pitch_joint")[0]
    delta = b.ANKLE_DISC_S
    hip = {side: hb.servo_placement(f"{side}_hip_yaw_joint")[0] for side in ("left", "right")}

    # left shell: lobe moved, room for the neck MF90 swept, disc room, hip yaw relief
    L_sim, Mreg_L = parts["BODY_SHELL_LEFT"][0], parts["BODY_SHELL_LEFT"][1]
    L = in_servo(L_sim, M30)
    L, lobe_vol = move_lobe(L, delta)
    L -= DISC_ROOM
    L = L.transform(M30[:3, :].tolist())  # back to sim
    L -= need_pivot(M30, "neck_pitch_joint", -90, 60)
    L -= hb.need(hip["left"])
    # right shell: only the hip yaw relief; the pivot pin runs in its lobe's Ø6 hole
    R = b.to_manifold(parts["BODY_SHELL_RIGHT"][0]) - hb.need(hip["right"])
    # HEAD_PIT_: room for the open-frame MF90 swept over head pitch
    P = b.to_manifold(parts["HEAD_PIT_"][0]) - hb.need(M31, ("head_pitch_joint", -90, 90))

    # checks
    open_mf90 = b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR) + b.frame(b.THIGH_SHAFT_TOP)
    neck_link = [b.place(ENV_P + PIVOT, M30), b.place(open_mf90, M31)] + \
        [b.to_manifold(parts[n][0]) for n in ("NECK_01", "NECK_02")]
    neck_all = Manifold()
    for m in neck_link:
        neck_all += m
    pins = b.place(b.cyl(b.PIVOT_D, -40, -22.9), M30)
    trunk = [("shell L", L), ("shell R", R)] + [(f"sim trunk#{s['idx']}", b.to_manifold(s["mesh"]))
                                                 for s in hb.S if s["link"] == "trunk_base"
                                                 and s["idx"] not in (1, 22) and s["mesh"].is_watertight]
    o30, a30 = hb.axis_of("neck_pitch_joint")
    o31, a31 = hb.axis_of("head_pitch_joint")
    print(f"left shell lobe moved: {lobe_vol:.0f} mm3")
    print(f"neck MF90+frame 30 vs 31: {(b.place(ENV_P + PIVOT, M30) ^ b.place(open_mf90, M31)).volume():.1f} mm3")
    for hp in (-90, 0, 90):
        Rh = trimesh.transformations.rotation_matrix(np.radians(hp), a31, o31)
        moving = (neck_all - pins) + P.transform(Rh[:3, :].tolist())
        worst = {}
        for deg in np.arange(-90, 61, 10):
            Rn = trimesh.transformations.rotation_matrix(np.radians(deg), a30, o30)
            mv = moving.transform(Rn[:3, :].tolist())
            for name, part in trunk:
                v = (mv ^ part).volume()
                if v > 0.5:
                    worst[name] = max(worst.get(name, (0, 0)), (round(v, 1), deg))
        print(f"head pitch {hp:+d}: neck -90..60 vs trunk: {worst or 'frei'}")
    hp_hits = []
    for deg in np.arange(-90, 91, 10):
        Rh = trimesh.transformations.rotation_matrix(np.radians(deg), a31, o31)
        v = (P.transform(Rh[:3, :].tolist()) ^ (neck_all - pins)).volume()
        if v > 0.5:
            hp_hits.append((int(deg), round(v, 1)))
    print(f"HEAD_PIT_ over head pitch -90..90 vs neck: {hp_hits or 'frei'}")

    for name, man, Mreg in (("BODY_SHELL_LEFT", L, Mreg_L), ("BODY_SHELL_RIGHT", R, parts["BODY_SHELL_RIGHT"][1]),
                            ("HEAD_PIT_", P, parts["HEAD_PIT_"][1])):
        src = trimesh.load(b.SRC / f"V5_AUDIO_VIDEO_{name}.stl")
        out = tm(man.transform(np.linalg.inv(Mreg)[:3, :].tolist()))
        out.export(b.OUT / f"V5_AUDIO_VIDEO_{name}_mf90.stl")
        print(f"V5_AUDIO_VIDEO_{name}_mf90: watertight {out.is_watertight}, volume {src.volume:.0f} -> {out.volume:.0f} mm3, "
              f"extents {np.round(src.extents, 1)} -> {np.round(out.extents, 1)}")
