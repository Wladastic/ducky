"""Room for the MF90 lead OUTSIDE the shaft-end wall of the closed-floor frames (ankle, neck pivot): the new
MF90s (smoky case, 17.11.) have a stiff lead that leaves the case end face straight out near the bottom.
Sim assembly at q = 0, every non-servo part as obstacle; zone u from the frame's end face outwards,
w +-2.5 (lead 4 mm wide), s from the case bottom up 8 mm.  python cable_room_check.py"""
import numpy as np

import build_mf90 as b
from assembly import link_transforms, servo_frame, shells

T, joints = link_transforms()
S = shells(T)
print("joints:", [j for j in joints if "ankle" in j or "neck" in j])


def placement_of(name):
    origin, axis, servo = servo_frame(T, S, joints, name)
    c = servo["mesh"].vertices.mean(0) - origin
    u = c - (c @ axis) * axis
    return b.placement(origin + 3.0 * axis, u / np.linalg.norm(u), -axis), servo


lv = b.levels(b.ANKLE_SHAFT_TOP)
for joint in [j for j in joints if "ankle" in j or "neck_pitch" in j]:
    M, servo = placement_of(joint)
    res = {}
    for d in (1, 2, 3, 4, 6, 8):
        zone = b.place(b.box((b.BODY_U[0] - d, b.BODY_U[0] - 0.01), (-2.5, 2.5), (lv["case_bottom"], lv["case_bottom"] + 8)), M)
        hit = []
        for s in S:
            if s is servo or s["kind"] == "servo":
                continue
            try:
                m = b.to_manifold(s["mesh"])
            except Exception:
                continue
            v = (zone ^ m).volume()
            if v > 0.05:
                hit.append(f"{s['link']}#{s['idx']} {v:.1f}")
        res[d] = hit
    print(f"{joint}: " + "; ".join(f"{d} mm out: {'free' if not h else ', '.join(h)}" for d, h in res.items()), flush=True)


# The joint moves: the foot turns against the shank (ankle), the trunk against the neck servo (neck pitch).
# Turn the zone about the joint axis instead and test it against the moving side's parts.
import trimesh  # noqa: E402

for joint, other_link in (("left_ankle_joint", "left_ankle"), ("right_ankle_joint", "right_ankle"), ("neck_pitch_joint", "trunk_base")):
    M, servo = placement_of(joint)
    origin, axis, _ = servo_frame(T, S, joints, joint)
    movers = []
    for s in S:
        if s["link"] == other_link and s["kind"] != "servo":
            try:
                movers.append((f"{s['link']}#{s['idx']}", b.to_manifold(s["mesh"])))
            except Exception:
                pass
    for d in (2, 3, 4):
        zone = b.place(b.box((b.BODY_U[0] - d, b.BODY_U[0] - 0.01), (-2.5, 2.5), (lv["case_bottom"], lv["case_bottom"] + 8)), M)
        worst = []
        for deg in range(-90, 91, 15):
            R = trimesh.transformations.rotation_matrix(np.radians(deg), axis, origin)
            z = zone.transform(R[:3, :].tolist())
            v = sum((z ^ m).volume() for _, m in movers)
            if v > 0.05:
                worst.append(f"{deg:+d} deg {v:.1f}")
        print(f"{joint} zone {d} mm out, turned -90..90 deg vs {other_link}: {'free' if not worst else '; '.join(worst)}", flush=True)
