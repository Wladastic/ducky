"""Could an MF90 drive the beak? Mouth MF90 (in its 1910-sized frame) shifted outwards along its axis by d
(disc through an enlarged jaw hole), against the head parts it sits in and the head yaw servo, which
moves relative to it when the head rolls (+-25 deg)."""
import numpy as np
import trimesh

import build_mf90 as b
from head_check import registered, servo_placement
from head_build import mouth_placement, need, axis_of, swept

parts = registered()
M = mouth_placement(parts)
jaw, M_jaw = parts["JAW"][0], parts["JAW"][1]
# jaw wall at the disc: entry/exit along the servo axis through the disc centre and the 4 screw holes
axis = M[:3, 2]
for du, dw in ((0, 0), (4.24, 4.24), (6.5, 0), (9.0, 0)):
    p = (M @ np.array([du, dw, -1.0, 1.0]))[:3]
    locs, _, _ = jaw.ray.intersects_location([p], [axis], multiple_hits=True)
    t = sorted(((locs - p) @ axis) - 1.0) if len(locs) else []
    print(f"jaw along the axis at r {np.hypot(du, dw):4.1f}: surfaces at s = {np.round(t, 2)}")

others = {}
for pname, (mesh, M_r, _, _) in parts.items():
    if pname == "JAW":
        continue
    f = b.OUT / f"V5_AUDIO_VIDEO_{pname}_mf90.stl"
    others[pname] = b.to_manifold(trimesh.load(f).apply_transform(M_r) if f.exists() else mesh)
yaw_M = servo_placement("head_yaw_joint")[0]
yaw_need = b.place(b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR) + b.frame(b.THIGH_SHAFT_TOP), yaw_M)
origin, ax = axis_of("head_roll_joint")
yaw_swept = swept(yaw_need, origin, ax, np.arange(-25, 25.1, 5))
for d in (0.0, 3.0, 5.0):
    T = M @ trimesh.transformations.translation_matrix([0, 0, d])
    env = b.place(b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR), T)
    fr = b.place(b.frame(b.THIGH_SHAFT_TOP, fit=b.HEAD_FIT), M)  # frame stays in its pocket
    rows = [f"{n} {(env ^ m).volume():.0f}" for n, m in others.items() if (env ^ m).volume() > 0.5]
    print(f"shift {d:.0f} mm: MF90 vs " + (", ".join(rows) or "head parts 0")
          + f" | vs head yaw servo over roll +-25: {(env ^ yaw_swept).volume():.0f} mm3"
          + f" | frame vs head yaw servo: {(fr ^ yaw_swept).volume():.0f} mm3")


def where(m, M):
    if m.volume() < 0.5:
        return "-"
    v = b.to_trimesh(m).apply_transform(np.linalg.inv(M)).vertices
    return " ".join(f"{k} {v[:, i].min():.1f}..{v[:, i].max():.1f}" for i, k in enumerate("uws"))


jaw_m = b.to_manifold(jaw)
print("where, in the unshifted mouth servo frame (u along the case, s along the axis, jaw wall at s 3..7):")
for d in (4.0, 7.0):
    T = M @ trimesh.transformations.translation_matrix([0, 0, d])
    env = b.place(b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR), T)
    print(f"shift {d:.0f}: vs head yaw servo {(env ^ yaw_swept).volume():.0f} mm3 at {where(env ^ yaw_swept, M)}")
    for n, m in others.items():
        ov = env ^ m
        if ov.volume() > 0.5:
            print(f"   vs {n} {ov.volume():.0f} mm3 at {where(ov, M)}")
    print(f"   vs JAW {(env ^ jaw_m).volume():.0f} mm3 at {where(env ^ jaw_m, M)}")

print("jaw wall around the axis (s 3..7 expected), per angle: radius where material ends")
for ang in range(0, 360, 30):
    a = np.radians(ang)
    ends = []
    for r in np.arange(6.0, 26.1, 0.5):
        p = (M @ np.array([r * np.cos(a), r * np.sin(a), -1.0, 1.0]))[:3]
        locs, _, _ = jaw.ray.intersects_location([p], [axis], multiple_hits=True)
        ends.append(len(locs) > 0 and np.min((locs - p) @ axis) - 1.0 < 4.0)
    ends = np.array(ends)
    rs = np.arange(6.0, 26.1, 0.5)
    print(f"  {ang:3d} deg: wall at r " + (f"{rs[ends].min():.1f}..{rs[ends].max():.1f}, gaps {int((~ends[(rs >= rs[ends].min()) & (rs <= rs[ends].max())]).sum())}" if ends.any() else "none"))
for d in (7.5, 8.0):
    T = M @ trimesh.transformations.translation_matrix([0, 0, d])
    env = b.place(b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR), T)
    tabs = b.place(b.box((-20, b.BODY_U[0] + b.HEAD_FIT), (-15, 15), (-40, 0)), M)
    sup = others["HEAD_SERVO_SUPPORT"]
    print(f"shift {d}: vs head yaw servo {(env ^ yaw_swept).volume():.1f} mm3; vs support: near-end tab "
          f"{(env ^ sup ^ tabs).volume():.1f} mm3 at {where(env ^ sup ^ tabs, M)}, rest {((env ^ sup) - tabs).volume():.1f} mm3 at {where((env ^ sup) - tabs, M)}")
