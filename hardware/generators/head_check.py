"""MF90-sized servos at the neck and head joints, in the sim assembly (q = 0) with the V5 print
parts registered onto their sim counterparts. Reports what the longer case runs into."""
import numpy as np
import trimesh

import build_mf90 as b
from assembly import link_transforms, shells, servo_frame

T, joints = link_transforms()
S = shells(T)
PAIRS = {  # V5 print part -> (sim link, shell index)
    "BODY_SHELL_LEFT": ("trunk_base", 1), "BODY_SHELL_RIGHT": ("trunk_base", 22),
    "NECK_01": ("neck_pitch", 0), "NECK_02": ("neck_pitch", 2),
    "HEAD_PIT_": ("head_pitch", 0), "HEAD_YAW_": ("head_yaw", 0),
    "HEAD_SERVO_SUPPORT": ("head_roll", 1), "HEAD_BOTTOM": ("head_roll", 5),
    "NONE_28": ("head_roll", 3), "JAW": ("head_roll", 8), "EYE": ("head_roll", 4),
}


def sim_part(link, idx):
    return next(s for s in S if s["link"] == link and s["idx"] == idx)


# HEAD_PIT_ looks the same after a half turn about the head pitch servo's u axis (its arms swap), so
# ICP lands either way from run to run. HEAD_PIT__mf90.stl has its window in one arm, and that arm
# belongs behind the MF90: of the two poses take the one where the built part clears the MF90.
SWAP_ARMS = {"HEAD_PIT_": ("head_pitch_joint", -11.5)}  # joint, servo s midway between the arms


def arm_side(name, M):
    built = b.OUT / f"V5_AUDIO_VIDEO_{name}_mf90.stl"
    if name not in SWAP_ARMS or not built.exists():
        return M
    joint, s_mid = SWAP_ARMS[name]
    Ms = servo_placement(joint)[0]
    R = Ms @ trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0], [0, 0, s_mid]) @ np.linalg.inv(Ms)
    env = b.place(b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR), Ms)
    mesh = trimesh.load(built)
    return min((M, R @ M), key=lambda P: (b.to_manifold(mesh.copy().apply_transform(P)) ^ env).volume())


def registered():
    out = {}
    for name, (link, idx) in PAIRS.items():
        sim = sim_part(link, idx)["mesh"]
        part = trimesh.load(b.SRC / f"V5_AUDIO_VIDEO_{name}.stl")
        np.random.seed(0)  # same samples every run
        M, _ = trimesh.registration.mesh_other(part, sim, samples=3000, scale=False, icp_first=20, icp_final=100)
        M = arm_side(name, M)
        moved = part.copy().apply_transform(M)
        p, _ = trimesh.sample.sample_surface(moved, 2000)
        err = np.median(np.abs(trimesh.proximity.signed_distance(sim, p)))
        out[name] = (moved, M, err, link)
    return out


def servo_placement(name):
    origin, axis, servo = servo_frame(T, S, joints, name)
    c = servo["mesh"].vertices.mean(0) - origin
    u = c - (c @ axis) * axis
    return b.placement(origin + 3.0 * axis, u / np.linalg.norm(u), -axis), servo


if __name__ == "__main__":
    parts = registered()
    for name, (mesh, _, err, link) in parts.items():
        print(f"{name:20s} -> sim {link}: median {err:.2f} mm")
    for joint in ("neck_pitch_joint", "head_pitch_joint", "head_yaw_joint", "head_roll_joint"):
        M, servo = servo_placement(joint)
        env = b.place(b.mf90_envelope(b.THIGH_SHAFT_TOP), M)
        inv = np.linalg.inv(M)
        hits = []
        for name, (mesh, _, _, link) in parts.items():
            ov = env ^ b.to_manifold(mesh)
            if ov.volume() > 0.05:
                v = b.to_trimesh(ov).apply_transform(inv).vertices
                hits.append(f"{name} ({link}) {ov.volume():.0f} mm3 at u {v[:, 0].min():.1f}..{v[:, 0].max():.1f} "
                            f"w {v[:, 1].min():.1f}..{v[:, 1].max():.1f} s {v[:, 2].min():.1f}..{v[:, 2].max():.1f}")
        print(f"{joint} (servo in {servo['link']}): " + ("; ".join(hits) or "frei"))
