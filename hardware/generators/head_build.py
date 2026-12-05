"""MF90 in the neck and head (V5), plus the hip yaw relief in the body shells.

Every servo sits in mf90_frame.stl at the 1910 position, output disc unchanged, the case
reaching 7.7 mm further back. Parts in the way get the room the MF90 needs beyond what the
1910 already had, swept over the joint travel where the part moves relative to the servo.
Work happens in the sim assembly (q = 0) with the print parts registered onto it
(head_check.py); the cuts are mapped back into each print file."""
import numpy as np
import trimesh
from manifold3d import Manifold

import build_mf90 as b
from head_check import registered, servo_placement, S, T, joints
from assembly import servo_frame


def axis_of(joint):
    origin, axis, _ = servo_frame(T, S, joints, joint)
    return origin, axis


def mouth_placement(parts):
    """Mouth servo: its disc bolts to the JAW side wall (4 holes on Ø12 around y 24.05, z 20.3)."""
    jaw, M_reg = trimesh.load(b.SRC / "V5_AUDIO_VIDEO_JAW.stl"), parts["JAW"][1]
    y, z = 24.05, 20.3
    face = b.ray_solids(jaw, np.array([0.0, y, z + 4.5]), np.array([1.0, 0, 0]))[0, 0]
    servo = next(s for s in S if s["link"] == "head_roll" and s["idx"] == 0)
    c = trimesh.transform_points([servo["mesh"].vertices.mean(0)], np.linalg.inv(M_reg))[0]
    u = np.array([0.0, c[1] - y, c[2] - z])
    M_print = b.placement((face - b.DISC_T, y, z), u / np.linalg.norm(u), (1, 0, 0))
    return M_reg @ M_print


def swept(man, origin, axis, degrees):
    out = Manifold()
    for deg in degrees:
        R = trimesh.transformations.rotation_matrix(np.radians(deg), axis, origin)
        out += man.transform(R[:3, :].tolist())
    return out


ENV = b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR) + b.tab_relief(b.THIGH_SHAFT_TOP)
if b.CABLE_AT_SHAFT:  # lead bends right at the case
    ENV += b.cable_zone(b.THIGH_SHAFT_TOP, b.levels(b.THIGH_SHAFT_TOP)["case_bottom"] - 1.5)
BODY = b.rounded_box(b.BODY_U, b.BODY_W, b.BODY_S, b.BODY_CORNER_R)


def need(M, motion=None):
    """Room the MF90 needs beyond the 1910, in sim coordinates, optionally swept."""
    env, body = b.place(ENV, M), b.place(BODY, M)
    if motion:
        origin, axis = axis_of(motion[0])
        degrees = np.arange(motion[1], motion[2] + 0.1, 5)
        env, body = swept(env, origin, axis, degrees), swept(body, origin, axis, degrees)
    return env - body


if __name__ == "__main__":
    parts = registered()
    hip = {side: servo_placement(f"{side}_hip_yaw_joint")[0] for side in ("left", "right")}
    head = {name: servo_placement(f"{name}_joint")[0] for name in ("neck_pitch", "head_pitch", "head_yaw", "head_roll")}
    head["mouth"] = mouth_placement(parts)
    # (servo, part, relative motion of the part: joint, from, to degrees)
    plan = [
        ("head_yaw", "HEAD_YAW_", None), ("head_yaw", "HEAD_PIT_", ("head_yaw_joint", -90, 90)),
        ("head_roll", "HEAD_YAW_", ("head_roll_joint", -25, 25)),
    ] + [(s, p, None if s == "head_roll" else ("head_roll_joint", -25, 25)) for s in ("head_yaw", "head_roll")
         for p in ("HEAD_BOTTOM", "HEAD_SERVO_SUPPORT", "NONE_28", "EYE", "JAW")]
    # The mouth servo is left out: its longer case meets the head yaw servo when the head rolls.
    # Neck pitch, head pitch and the body shells are built in head_pivot.py.
    places = {**hip, **head}
    cuts = {}
    for servo, part, motion in plan:
        mesh, M_reg, _, _ = parts[part]
        n = need(places[servo], motion)
        hit = (n ^ b.to_manifold(mesh)).volume()
        print(f"{servo:10s} vs {part:18s} {'swept ' + str(motion[1:]) if motion else 'static':16s} needs {hit:7.1f} mm3")
        if hit > 0.5:
            cuts[part] = cuts.get(part, Manifold()) + n.transform(np.linalg.inv(M_reg)[:3, :].tolist())
    # servo against servo, and the neck against the rest of the trunk
    roll = ("head_roll_joint", -25, 25)
    v = (need(head["head_yaw"]) ^ need(head["head_roll"], roll)).volume()
    print(f"head yaw MF90 vs head roll MF90 over roll -25..25: {v:.1f} mm3")
    for part, cut in cuts.items():
        src = trimesh.load(b.SRC / f"V5_AUDIO_VIDEO_{part}.stl")
        out = b.to_trimesh(b.to_manifold(src) - cut)
        out.export(b.OUT / f"V5_AUDIO_VIDEO_{part}_mf90.stl")
        print(f"V5_AUDIO_VIDEO_{part}_mf90: watertight {out.is_watertight}, volume {src.volume:.0f} -> {out.volume:.0f} mm3")
