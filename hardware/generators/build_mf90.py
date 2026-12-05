"""Build MF90 parts for the XgoDuck V5 legs: output disc, frames, modified thigh shells, feet and hip brackets.

Servo frame (mm): s along the joint axis, s = 0 at the front face of the HD-1910 body,
+s towards the output; u from the axis towards the far end of the 1910 case; w = s x u.
The 1910 body fills u -9.5..24.5, w -10..10, s -23..0; its output disc s 0..3 (Ø16).
MF90 values are datasheet numbers; those marked "drawing" are scaled from its sketches.
Measure them and the spline before printing.
"""
import os
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

HERE = Path(__file__).parent
SRC = Path.home() / "local_ai/xgoduck_hardware/structure/V5_AUDIO_VIDEO_"
# Where the MF90 lead leaves the case is not measured yet. Default: far end (first design).
# MF90_KABEL=welle builds the second version for a lead at the shaft end (as on the SG90) into
# stl/kabel_wellenseite/.
CABLE_AT_SHAFT = os.environ.get("MF90_KABEL") == "welle"
OUT = HERE / "stl" / "kabel_wellenseite" if CABLE_AT_SHAFT else HERE / "stl"

# HD-1910 interface
DISC_D, DISC_T = 16.0, 3.0
DISC_PCD = 12.0
BODY_U, BODY_W, BODY_S = (-9.5, 24.5), (-10.0, 10.0), (-23.0, 0.0)
BODY_CORNER_R = 2.0  # the 1910 case has rounded vertical edges
# The head roll servo and the mouth servo sit in V5 pockets of exactly the 1910's size (34.0 x 20,
# walls on all four sides, 0.12 mm off our placement). A printed 1910-sized frame does not go in;
# these two get this much less per side (corner radius shrinks with it, around the face pilots).
HEAD_FIT = 0.4
FACE_HOLES = ((22.5, -8.0), (22.5, 8.0), (-7.5, -8.0), (-7.5, 8.0))  # u, w; the 1910's four through holes
# MF90 (Miuzei datasheet). "drawing": measured in its sketches, scaled by the dimensioned
# 32.2 mm tab length (top views) and 32.7 mm height (side view); its 4.9 mm is the tab overhang.
SHAFT_TO_END = 5.8  # drawing, both top views
CASE_L, CASE_W = 22.6, 12.2
TAB_L = 32.2
TAB_HOLE_SPACING = 27.6
SHAFT_TO_CASE_TOP = 10.2
SHAFT_TO_BOTTOM = 32.7
SHAFT_D = 4.6
CASE_TOP_TO_TAB_TOP = 3.8  # drawing
TAB_T = 2.2  # drawing
SHAFT_EXPOSED = 4.5  # drawing: spline above the gear tower
TOWER_D = 11.8  # drawing shows about 10; kept larger as clearance
LOBE_D, LOBE_U = 8.3, 5.5  # drawing: keyhole towards the case centre, as high as the tower
# Fit
CLEAR = 0.3  # per side around the MF90 case and tabs
SHAFT_BORE_D = 4.95  # Ø4.6 20T spline; 4.4 and 4.7 printed too tight, the 4.7 disc scaled to 105 % (4.94) fits (18.11.)
SCREW_D = 2.3  # M2 shaft screw
# its head sinks into the disc where the disc is thick enough above the shaft (18.11.: the head was in the way)
SCREW_HEAD_D, SCREW_HEAD_T = 4.4, 1.6
SHOULDER_T = 1.0
HUB_D, HUB_CLEAR = 8.0, 0.4
# M2x6 self-tapping screws cut their thread into these pilots (disc pattern, 1910 face
# holes, tab ledges); printed holes come out about 0.2 mm small
PILOT_D, PILOT_L = 1.8, 4.5
DISC_HOLE_D = PILOT_D
CABLE_W = 5.0
# Second version: the SG90 in hand has its lead at the shaft end, low on the case, and it cannot
# be moved inside (the motor is in the way). Room for it from the case end face up to just below
# the tab screw pilot; closed floors lead it under the case to the far end.
CABLE_ROOM = 2.5
GROOVE_W, GROOVE_D = (3.1, 6.2), 1.3

DISC_SHAFT_TOP = DISC_T - SHOULDER_T  # disc coordinates, disc s 0..DISC_T
HUB_L = SHAFT_EXPOSED - DISC_SHAFT_TOP - HUB_CLEAR
CASE_U = (-SHAFT_TO_END, CASE_L - SHAFT_TO_END)
TAB_U = (CASE_U[0] - (TAB_L - CASE_L) / 2, CASE_U[1] + (TAB_L - CASE_L) / 2)
TAB_HOLE_U = (sum(CASE_U) / 2 - TAB_HOLE_SPACING / 2, sum(CASE_U) / 2 + TAB_HOLE_SPACING / 2)


def levels(shaft_top):
    """MF90 heights along s for a given shaft top."""
    case_top = shaft_top - SHAFT_TO_CASE_TOP
    tab_top = case_top - CASE_TOP_TO_TAB_TOP
    return {"shaft_top": shaft_top, "tower_top": shaft_top - SHAFT_EXPOSED, "case_top": case_top,
            "tab_top": tab_top, "tab_bottom": tab_top - TAB_T, "case_bottom": shaft_top - SHAFT_TO_BOTTOM}


def box(u, w, s):
    return Manifold.cube([u[1] - u[0], w[1] - w[0], s[1] - s[0]]).translate([u[0], w[0], s[0]])


def cyl(d, s0, s1, u=0.0, w=0.0, seg=96):
    return Manifold.cylinder(s1 - s0, d / 2, d / 2, seg).translate([u, w, s0])


# 18.11.: in the printed frames the disc rubbed on the frame top (designed flush with it, and the servos sit deeper
# than the drawing says). the small ring underneath 2 mm higher -> the disc sits 2 mm higher on the shaft and
# the hub is 2 mm longer, so the spline grips as deep as before (4.1 mm) and the hub keeps its 0.4 mm to the tower.
DISC_RAISE, HUB_EXTRA = 2.0, 2.0


def output_disc(raise_mm=DISC_RAISE, hub_extra=HUB_EXTRA):
    """raise_mm: the disc sits that much higher on the shaft (shallower bore); hub_extra: longer hub below it."""
    disc = cyl(DISC_D, 0, DISC_T) + cyl(HUB_D, -HUB_L - hub_extra, 0)
    disc -= cyl(SHAFT_BORE_D, -HUB_L - hub_extra - 1, DISC_SHAFT_TOP - raise_mm)
    disc -= cyl(SCREW_D, DISC_SHAFT_TOP - raise_mm - 0.1, DISC_T + 1)
    if SHOULDER_T + raise_mm >= SCREW_HEAD_T + 1.0:
        disc -= cyl(SCREW_HEAD_D, DISC_T - SCREW_HEAD_T, DISC_T + 1)
    for k in range(4):
        a = np.pi / 4 + k * np.pi / 2
        disc -= cyl(DISC_HOLE_D, -HUB_L - hub_extra - 1, DISC_T + 1, DISC_PCD / 2 * np.cos(a), DISC_PCD / 2 * np.sin(a), 32)
    return disc


# Beak: as in the original, the servo sits inside the jaw's side wall, its spline through the centre
# hole, and the disc bolts on from outside into the wall's Ø16.5 x 1 mm recess (jaw_measure.py).
JAW_PAD = (24.05, 20.3)  # y, z of the pad centre in the V5 JAW file; the wall runs x 40..44, recess 43..44
JAW_HOLE_D = 8.5  # centre hole opened up from Ø5.5 for the disc hub
MOUTH_SCREW_CLEAR_D, MOUTH_SINK_D = 2.3, 4.0


def mouth_disc():
    """Output disc for the beak, put on from outside: hub into the opened centre hole, M2 countersunk
    screws through the disc into the jaw's four Ø2 holes (they print about 1.8)."""
    disc = cyl(DISC_D, 0, DISC_T) + cyl(HUB_D, -HUB_L, 0)
    disc -= cyl(SHAFT_BORE_D, -HUB_L - 1, DISC_SHAFT_TOP)
    disc -= cyl(SCREW_D, DISC_SHAFT_TOP - 0.1, DISC_T + 1)
    for k in range(4):
        a = np.pi / 4 + k * np.pi / 2
        u, w = DISC_PCD / 2 * np.cos(a), DISC_PCD / 2 * np.sin(a)
        disc -= cyl(MOUTH_SCREW_CLEAR_D, -1, DISC_T + 1, u, w, 32)
        disc -= Manifold.cylinder(1.0, MOUTH_SCREW_CLEAR_D / 2, MOUTH_SINK_D / 2, 32).translate([u, w, DISC_T - 1.0 + 0.001])
    return disc


def jaw_opened():
    """V5 JAW with the pad's centre hole opened to JAW_HOLE_D (or drill the printed jaw)."""
    jaw = to_manifold(trimesh.load(SRC / "V5_AUDIO_VIDEO_JAW.stl"))
    y, z = JAW_PAD
    hole = Manifold.cylinder(8.0, JAW_HOLE_D / 2, JAW_HOLE_D / 2, 64).transform(
        placement((38.0, y, z), (0, 1, 0), (1, 0, 0))[:3, :].tolist())
    return jaw - hole


def rounded_box(u, w, s, r):
    corners = [cyl(2 * r, s[0], s[1], cu, cw, 48) for cu in (u[0] + r, u[1] - r) for cw in (w[0] + r, w[1] - r)]
    return Manifold.batch_hull(corners)


def cable_zone(shaft_top, s_low, w_hi=CABLE_W / 2):
    """Where the lead leaves the case: beside its shaft-end face, from s_low up to just below the
    tab screw pilot."""
    top = levels(shaft_top)["tab_bottom"] - PILOT_L - 0.5
    return box((CASE_U[0] - CABLE_ROOM, CASE_U[0] + 0.01), (-CABLE_W / 2, w_hi), (s_low, top))


def outer(back_s, front_s, fit=0.0):
    """1910 body, optionally smaller by fit per side in u and w."""
    return rounded_box((BODY_U[0] + fit, BODY_U[1] - fit), (BODY_W[0] + fit, BODY_W[1] - fit),
                       (back_s, front_s), BODY_CORNER_R - fit)


def frame(shaft_top, floor_t=None, pivot=False, back_s=BODY_S[0], fit=0.0):
    """1910-shaped holder with the MF90 shaft on the 1910 axis and its tabs on a ledge.
    With floor_t the back face (at back_s) is closed and carries a locating boss and an axle screw
    pilot, or with pivot a pin that runs in the Ø6 hole where the 1910's rear disc was bolted."""
    lv = levels(shaft_top)
    c = CLEAR
    pocket_from = back_s - 1 if floor_t is None else back_s + floor_t
    f = outer(back_s, BODY_S[1], fit)
    f -= box((CASE_U[0] - c, CASE_U[1] + c), (-CASE_W / 2 - c, CASE_W / 2 + c), (pocket_from, BODY_S[1] + 1))
    f -= box((TAB_U[0] - c, TAB_U[1] + c), (-CASE_W / 2 - c, CASE_W / 2 + c), (lv["tab_bottom"], BODY_S[1] + 1))
    for u in TAB_HOLE_U:
        f -= cyl(PILOT_D, lv["tab_bottom"] - PILOT_L, lv["tab_bottom"] + 0.1, u, 0, 32)
    for u, w in FACE_HOLES:
        f -= cyl(PILOT_D, back_s - 1, BODY_S[1] + 1, u, w, 32)
    slot_top = lv["tab_bottom"] - PILOT_L - 0.5
    if not CABLE_AT_SHAFT:
        # cable slot under the far tab, stopping short of its screw
        f -= box((CASE_U[1], BODY_U[1] + 1), (-CABLE_W / 2, CABLE_W / 2), (pocket_from, slot_top))
    elif floor_t is None:
        # open back: the lead drops past the back face beside the shaft end
        f -= cable_zone(shaft_top, pocket_from)
        f -= box((CASE_U[1], BODY_U[1] + 1), (-CABLE_W / 2, CABLE_W / 2), (pocket_from, slot_top))
    else:
        # closed floor: down beside the shaft end, along a channel under the case, out at the far end
        g0 = pocket_from - GROOVE_D
        f -= cable_zone(shaft_top, g0, GROOVE_W[1])
        f -= box((CASE_U[0] - CABLE_ROOM, BODY_U[1] + 1), GROOVE_W, (g0, pocket_from + 0.01))
        # out at the far end through the first design's slot, widened down to the channel; the slot
        # also leaves room to tilt the servo in, and takes a lead at the far end as well
        f -= box((CASE_U[1] - 0.01, BODY_U[1] + 1), (-CABLE_W / 2, GROOVE_W[1]), (g0, pocket_from + 2.0))
        f -= box((CASE_U[1], BODY_U[1] + 1), (-CABLE_W / 2, CABLE_W / 2), (pocket_from, slot_top))
        # 18.11.: the newer MF90s (smoky case) have a stiff lead that leaves the shaft-end face straight out near
        # the bottom and cannot be bent down; the channel above was closed at the top, so the servo could not go
        # in. Slot through the whole shaft-end wall, open at the front: the lead slides down it and sticks out
        # (at least 4 mm free outside over the joint travel, cable_room_check.py). That end's tab screw goes,
        # the far one holds.
        f -= box((BODY_U[0] - 1, CASE_U[0] + 0.01), (-CABLE_W / 2, CABLE_W / 2), (pocket_from, BODY_S[1] + 1))
    if pivot:
        # the printed pin is sheared across its layers; an M3 screw through it carries the load
        f += cyl(PIVOT_D, back_s - PIVOT_L, back_s + 0.01)
        f -= cyl(PIVOT_SCREW_D, back_s - PIVOT_L - 1, pocket_from + 0.01, seg=32)
        f -= cyl(PIVOT_HEAD_D, pocket_from - PIVOT_HEAD_T, pocket_from + 0.01, seg=48)
    elif floor_t is not None:
        f += cyl(BOSS_D, back_s - BOSS_L, back_s + 0.01)
        f -= cyl(AXLE_PILOT_D, back_s - BOSS_L - 1, pocket_from + 0.01, seg=32)
    return f


def mouth_dummy(fit=HEAD_FIT):
    """Stands in for the mouth 1910: same body, face holes and front disc, so the jaw stays fixed."""
    d = outer(*BODY_S, fit) + cyl(DISC_D, 0, DISC_T)
    d -= cyl(SCREW_D, -1, DISC_T + 1, seg=32)
    for k in range(4):
        a = np.pi / 4 + k * np.pi / 2
        d -= cyl(DISC_HOLE_D, -6, DISC_T + 1, DISC_PCD / 2 * np.cos(a), DISC_PCD / 2 * np.sin(a), 32)
    for u, w in FACE_HOLES:
        d -= cyl(PILOT_D, BODY_S[0] - 1, BODY_S[1] + 1, u, w, 32)
    return d


def mf90_envelope(shaft_top, clear=0.0):
    """Solid MF90 for clash checks: case, tabs, gear tower with an assumed lobe. The shaft
    turns with the output and is left out."""
    lv = levels(shaft_top)
    c = clear
    e = box((CASE_U[0] - c, CASE_U[1] + c), (-CASE_W / 2 - c, CASE_W / 2 + c), (lv["case_bottom"] - c, lv["case_top"] + c))
    e += box((TAB_U[0] - c, TAB_U[1] + c), (-CASE_W / 2 - c, CASE_W / 2 + c), (lv["tab_bottom"] - c, lv["tab_top"] + c))
    tower = (lv["case_top"], lv["tower_top"] + c)
    e += Manifold.batch_hull([cyl(TOWER_D + 2 * c, *tower), cyl(LOBE_D + 2 * c, *tower, LOBE_U)])
    return e


def to_manifold(m):
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def to_trimesh(m):
    # drop sliver edges (from swept cuts) that would collapse when written as float32 STL
    mesh = m.simplify(0.002).to_mesh()
    # manifold output is already indexed; merging close vertices again can break seams
    return trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts, process=False)


def placement(origin, u_dir, axis=(0, 0, 1)):
    a = np.asarray(axis, float)
    u = np.asarray(u_dir, float)
    w = np.cross(a, u)
    M = np.eye(4)
    M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = u, w, a, origin
    return M


def place(man, M):
    return man.transform(M[:3, :].tolist())


# Thigh shells: axis holes and the case direction (towards the two standoffs), STL coordinates.
# The V5 shells equal the V2 ones; the V5 support plate's holes sit on FACE_HOLES.
FRONT_Z = 5.1 + 23.0  # standoff tops + 1910 body = front face
THIGH_SHAFT_TOP = DISC_SHAFT_TOP  # disc s 0..3 as on the 1910
THIGHS = {
    "V5_AUDIO_VIDEO_THIGH_LEFT_SHELL": [((-11.0, 17.88), (0, -1, 0)), ((11.0, -17.88), (-1, 0, 0))],
    "V5_AUDIO_VIDEO_THIGH_RIGHT_SHELL": [((11.0, 17.88), (0, -1, 0)), ((-11.0, -17.88), (1, 0, 0))],
}

# Ankle: the 1910 sits in the shank. The shank plate clamps its back face (s = -23) and holds
# the passive axle; the foot's driven cheek bolts to the disc, the other cheek carries the
# 10x15x3 bearing. The MF90 is longer, so the disc and the driven cheek move out by ANKLE_DISC_S.
ANKLE_FLOOR_T = 3.0
ANKLE_SHAFT_TOP = BODY_S[0] + ANKLE_FLOOR_T + SHAFT_TO_BOTTOM
ANKLE_DISC_S = ANKLE_SHAFT_TOP + SHOULDER_T - DISC_T  # the 1910 disc starts at s = 0
# The first print broke the foot's bearing lip: the 1910 left 0.4 mm between shank plate and bearing
# cheek, too little for three printed parts in the stack. The ankle frame's back face moves 0.6 mm
# towards the servo (floor 2.4), shaft and disc stay; the axle still sits 2.4 of 3 mm in the bearing.
ANKLE_BACK_SHIFT = 0.6
# The bearing is held outwards by a lip only 0.5 mm wide and 0.8 mm thick; a ring behind it
# (outside the cheek, clear of the inner race and the axle screw head) makes it 2.3 mm.
LIP_RING_R, LIP_RING_T = (7.0, 10.0), 1.5
BOSS_D, BOSS_L, AXLE_PILOT_D = 4.8, 2.5, 1.9  # boss into the shank's Ø5 hole, M2.3 axle screw
# Neck and head pitch use the same layout; their rear 1910 disc was bolted over a Ø6 hole, which
# now takes a printed pin as a plain bearing.
PIVOT_D, PIVOT_L = 5.8, 7.3
PIVOT_SCREW_D, PIVOT_HEAD_D, PIVOT_HEAD_T = 3.2, 5.8, 2.0  # M3x10, head sunk in the floor
SHANK = "V5_AUDIO_VIDEO_SHANK_01"
# Shank plate STL -> servo frame (u, w, s): axle hole at x = 22.5, face holes at x = 0, z = 5 on the servo.
SHANK_TO_SERVO = np.array([[-1, 0, 0, 22.5], [0, -1, 0, 0], [0, 0, 1, -28.0], [0, 0, 0, 1]], float)
FOOT_AXIS_YZ = (7.0, 16.5)  # ankle axis in the V5 foot files, along x
SOLE_TOP = 9.5
SHELF_BOTTOM = 3.0  # the moved cheek stands on a shelf that stays clear of the floor
FEET = ("V5_AUDIO_VIDEO_LEFT_FOOT", "V5_AUDIO_VIDEO_RIGHT_FOOT")

# Hip roll: the 1910 stands in the hip yaw bracket, back face on its base plate (z 0..3), output up,
# near end against the wall that carries the yaw disc. The MF90 passes through a window in the plate.
# Hip yaw needs no part changes: behind the servo the body shell is hollow (hip_check.py).
HIP_BRACKETS = ("V5_AUDIO_VIDEO_HIP_YAW_01", "V5_AUDIO_VIDEO_HIP_YAW_02")
HIP_PLATE_T = 3.0
HIP_ROLL_AXIS_XY = (0.0, -3.34)  # rear boss hole; the near-end screw holes sit 7.5 towards +y


def ankle_frame(pivot=False):
    if pivot:
        return frame(ANKLE_SHAFT_TOP, ANKLE_FLOOR_T, pivot=True)
    return frame(ANKLE_SHAFT_TOP, ANKLE_FLOOR_T - ANKLE_BACK_SHIFT, back_s=BODY_S[0] + ANKLE_BACK_SHIFT)


def hip_bracket_frame():
    x, y = HIP_ROLL_AXIS_XY
    return placement((x, y, HIP_PLATE_T - BODY_S[0]), (0, -1, 0))


def tab_relief(shaft_top):
    """The MF90 tabs reach 0.2 mm past the 1910 near end. A band 3 mm below the estimated tab
    down to the case top covers where the real tabs may sit."""
    lv = levels(shaft_top)
    c = CLEAR + 0.2
    return box((TAB_U[0] - c, TAB_U[1] + c), (-CASE_W / 2 - c, CASE_W / 2 + c), (lv["tab_bottom"] - 3, lv["case_top"]))


def case_window(shaft_top, back_s):
    """Opening for the MF90 case through a plate behind the 1910 back face, wide enough for the
    shaft position to be off by 0.5 mm."""
    c = CLEAR + 0.6
    s_low = levels(shaft_top)["case_bottom"] - 5
    window = box((CASE_U[0] - c, CASE_U[1] + c), (-CASE_W / 2 - c, CASE_W / 2 + c), (s_low, back_s + 0.01))
    if not CABLE_AT_SHAFT:
        return window
    return window + (cable_zone(shaft_top, s_low) ^ box((-50, 50), (-50, 50), (s_low, back_s + 0.01)))


def ray_solids(mesh, start, d):
    locs, _, _ = mesh.ray.intersects_location([start], [d], multiple_hits=True)
    t = np.unique(np.round((locs - start) @ d, 4))
    return t.reshape(-1, 2)


def driven_cheek(mesh):
    """Side (+1/-1 along x) and |x| of the inner face of the cheek that bolts to the disc."""
    y, z = FOOT_AXIS_YZ
    side = None
    for sgn in (1, -1):
        sec = mesh.section(plane_origin=[sgn * 17.0, 0, 0], plane_normal=[1, 0, 0])
        diam = [np.ptp(d[:, 1]) for d in sec.discrete if np.hypot(*(d[:, 1:].mean(0) - (y, z))) < 0.5]
        if any(abs(dm - 6.0) < 0.3 for dm in diam):
            side = sgn
    hits = ray_solids(mesh, np.array([0.0, y, z + 4.5]), np.array([side, 0.0, 0.0]))
    return side, hits[0, 0]


def foot_servo_frame(side, inner):
    y, z = FOOT_AXIS_YZ
    return placement((side * (inner - DISC_T), y, z), (0, 0, 1), (side, 0, 0))


def rotate_about_foot_axis(deg):
    y, z = FOOT_AXIS_YZ
    return trimesh.transformations.rotation_matrix(np.radians(deg), [1, 0, 0], [0, y, z])


def lip_ring(mesh, side):
    """Ring on the outside of the bearing cheek, behind the lip that holds the bearing."""
    y, z = FOOT_AXIS_YZ
    r = (LIP_RING_R[0] + 7.5) / 2
    lip = ray_solids(mesh, np.array([side * 5.0, y, z + r]), np.array([-side, 0.0, 0.0]))
    x_out = side * 5.0 - side * lip[-1, 1]
    M = placement((x_out, y, z), (0, 0, 1), (-side, 0, 0))
    ring = cyl(2 * LIP_RING_R[1], -0.05, LIP_RING_T) - cyl(2 * LIP_RING_R[0], -1, LIP_RING_T + 1)
    top = mesh.bounds[1, 2]
    return place(ring, M) ^ box((-60, 60), (-60, 60), (0, top))


def modified_foot(mesh, side, inner, M):
    """Driven cheek moved out by ANKLE_DISC_S, standing on a shelf beside the sole; the bearing lip
    backed by a ring."""
    foot = to_manifold(mesh)
    far = 60.0
    xs = (inner - 0.01, far) if side > 0 else (-far, -inner + 0.01)
    base = mesh.section(plane_origin=[0, 0, SOLE_TOP + 0.05], plane_normal=[0, 0, 1])
    ys = np.vstack([d for d in base.discrete if side * d[:, 0].mean() > inner])[:, 1]
    cheek = foot ^ box(xs, (ys.min(), ys.max()), (SOLE_TOP - 0.3, far))  # 0.3 of sole fuses it to the shelf
    foot -= box(xs, (-far, far), (SOLE_TOP + 0.01, far))
    lo, hi = cheek.bounding_box()[:3], cheek.bounding_box()[3:]
    shelf_x = (lo[0], hi[0] + ANKLE_DISC_S) if side > 0 else (lo[0] - ANKLE_DISC_S, hi[0])
    shelf = box(shelf_x, (lo[1], hi[1]), (SHELF_BOTTOM, SOLE_TOP))
    foot += cheek.translate([side * ANKLE_DISC_S, 0, 0]) + shelf + lip_ring(mesh, side)
    return foot - place(cyl(DISC_D + 1.0, ANKLE_DISC_S - 0.5, ANKLE_DISC_S + DISC_T - 0.01), M)


def shank_plate(shift=0.0):
    return to_manifold(trimesh.load(SRC / f"{SHANK}.stl")).transform(SHANK_TO_SERVO[:3, :].tolist()).translate([0, 0, shift])


def shank_side(mf90=False, envelope=True):
    """Parts that turn with the shank, in the servo frame: shank plate, ankle frame and MF90 case,
    or the 1910 body."""
    if not mf90:
        return shank_plate() + rounded_box(BODY_U, BODY_W, BODY_S, BODY_CORNER_R)
    return shank_plate(ANKLE_BACK_SHIFT) + ankle_frame() + \
        (mf90_envelope(ANKLE_SHAFT_TOP, CLEAR) if envelope else Manifold())


def sweep(foot, parts, M, angles=range(-90, 91, 5)):
    placed = place(parts, M)
    return [(a, (foot ^ place(placed, rotate_about_foot_axis(a))).volume()) for a in angles]


def check(name, m):
    return f"{name}: watertight {m.is_watertight}, volume {m.volume:.0f} mm3, extents {np.round(m.extents, 2)}"


def head_parts():
    """Frame for the head roll servo and the mouth dummy, both with HEAD_FIT play in their pockets."""
    OUT.mkdir(exist_ok=True)
    parts = [("mf90_frame_head_roll", frame(THIGH_SHAFT_TOP, fit=HEAD_FIT))]
    if not CABLE_AT_SHAFT:
        parts += [("mouth_dummy_1910", mouth_dummy()), ("mf90_mouth_disc", mouth_disc()),
                  ("V5_AUDIO_VIDEO_JAW_mf90", jaw_opened())]
    out = []
    for name, man in parts:
        m = to_trimesh(man)
        m.export(OUT / f"{name}.stl")
        out.append(check(name, m))
    return out


def main():
    OUT.mkdir(exist_ok=True)
    report = []
    thigh_frame = frame(THIGH_SHAFT_TOP)
    ankle = ankle_frame()
    assert abs(levels(ANKLE_SHAFT_TOP)["case_bottom"] - (BODY_S[0] + ANKLE_FLOOR_T)) < 1e-9
    for name, man in (("mf90_output_disc", output_disc()), ("mf90_frame", thigh_frame),
                      ("mf90_frame_ankle", ankle),
                      ("mf90_frame_pivot", ankle_frame(pivot=True))):
        m = to_trimesh(man)
        m.export(OUT / f"{name}.stl")
        report.append(check(name, m))
    report += head_parts()
    for name, fr, top in (("thigh", thigh_frame, THIGH_SHAFT_TOP), ("ankle", ankle, ANKLE_SHAFT_TOP)):
        disc = output_disc().translate([0, 0, top - DISC_SHAFT_TOP])
        report.append(f"{name}: frame vs MF90 {(fr ^ mf90_envelope(top)).volume():.2f} mm3, "
                      f"disc vs MF90 {(disc ^ mf90_envelope(top)).volume():.2f} mm3, levels "
                      + ", ".join(f"{k} {v:.1f}" for k, v in levels(top).items()))

    thigh_lv = levels(THIGH_SHAFT_TOP)
    for name, seats in THIGHS.items():
        src = trimesh.load(SRC / f"{name}.stl")
        shell = to_manifold(src)
        envs = []
        for (x, y), u_dir in seats:
            M = placement((x, y, FRONT_Z), u_dir)
            shell -= place(case_window(THIGH_SHAFT_TOP, BODY_S[0]), M)
            envs.append(place(mf90_envelope(THIGH_SHAFT_TOP) + thigh_frame, M))
        out = to_trimesh(shell)
        out.export(OUT / f"{name}_mf90.stl")
        overlap = sum((shell ^ e).volume() for e in envs)
        report.append(f"{check(name + '_mf90', out)}; was {src.volume:.0f} mm3, overlap with frame+MF90 {overlap:.2f} mm3, "
                      f"MF90 {-(thigh_lv['case_bottom'] + FRONT_Z):.1f} mm beyond the outer face")

    for name in FEET:
        src = trimesh.load(SRC / f"{name}.stl")
        side, inner = driven_cheek(src)
        M = foot_servo_frame(side, inner)
        foot = modified_foot(src, side, inner, M)
        out = to_trimesh(foot)
        out.export(OUT / f"{name}_mf90.stl")
        report.append(f"{check(name + '_mf90', out)}; was {src.volume:.0f} mm3, driven cheek x {side * inner:+.2f} "
                      f"moved out {ANKLE_DISC_S:.1f} mm")
        new = sweep(foot, shank_side(mf90=True), M)
        old = sweep(to_manifold(src), shank_side(), M)
        disc_fit = (place(output_disc().translate([0, 0, ANKLE_DISC_S]), M) ^ foot).volume()
        # gap between shank plate and bearing cheek: largest shift of the plate towards it that stays clear
        plate = place(shank_plate(ANKLE_BACK_SHIFT), M)
        gap = max([g for g in np.arange(0.0, 1.51, 0.05)
                   if (foot ^ plate.translate(list(-g * M[:3, 2]))).volume() < 0.01] or [0.0])
        report.append(f"  sweep +-90 deg, overlap mm3 (new | original 1910): "
                      + " ".join(f"{a}:{n:.1f}|{o:.1f}" for (a, n), (_, o) in zip(new, old) if n > 0.05 or o > 0.05)
                      + f"; disc vs foot {disc_fit:.2f} mm3; plate to bearing cheek >= {gap:.2f} mm")
    M = hip_bracket_frame()
    for name in HIP_BRACKETS:
        src = trimesh.load(SRC / f"{name}.stl")
        part = to_manifold(src) - place(case_window(THIGH_SHAFT_TOP, BODY_S[0]) + tab_relief(THIGH_SHAFT_TOP), M)
        out = to_trimesh(part)
        out.export(OUT / f"{name}_mf90.stl")
        overlap = (part ^ place(mf90_envelope(THIGH_SHAFT_TOP) + thigh_frame, M)).volume()
        report.append(f"{check(name + '_mf90', out)}; was {src.volume:.0f} mm3, overlap with frame+MF90 {overlap:.2f} mm3, "
                      f"MF90 {-(thigh_lv['case_bottom'] - BODY_S[0]) - HIP_PLATE_T:.1f} mm below the plate")
    (OUT / "report.txt").write_text("\n".join(report) + "\n")
    print("\n".join(report))


if __name__ == "__main__":
    main()
