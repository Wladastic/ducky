"""Do the built *_mf90 head/neck parts still clear their MF90s with today's registration? ICP can put
a (nearly) symmetric part in a turned pose, and the cut made in one run then sits on the wrong arm.
Also: how symmetric is each part under a half turn about the u axis of its servo (arm swap)?"""
import numpy as np
import trimesh

import build_mf90 as b
from head_check import registered, servo_placement

parts = registered()
open_env = b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR)
pivot_env = b.mf90_envelope(b.ANKLE_SHAFT_TOP, b.CLEAR)
envs = {"neck_pitch": b.place(pivot_env, servo_placement("neck_pitch_joint")[0])}
for j in ("head_pitch", "head_yaw", "head_roll"):
    envs[j] = b.place(open_env, servo_placement(f"{j}_joint")[0])
for name in ("HEAD_PIT_", "HEAD_YAW_", "HEAD_SERVO_SUPPORT", "HEAD_BOTTOM", "NONE_28", "BODY_SHELL_LEFT", "BODY_SHELL_RIGHT"):
    f = b.OUT / f"V5_AUDIO_VIDEO_{name}_mf90.stl"
    mesh, M_r, err, link = parts[name]
    mf = b.to_manifold(trimesh.load(f).apply_transform(M_r))
    orig = b.to_manifold(mesh)
    hits = {j: round((e ^ mf).volume(), 1) for j, e in envs.items()}
    orig_hits = {j: round((e ^ orig).volume(), 1) for j, e in envs.items()}
    print(f"{name:18s} fit {err:.3f} | mf90 part vs MF90s at q=0: {hits} | original: {orig_hits}")
# half turn of HEAD_PIT_ about the u axis through the middle between its arms (s = -11.5)
M = servo_placement("head_pitch_joint")[0]
R = M @ trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0], [0, 0, -11.5]) @ np.linalg.inv(M)
for name in ("HEAD_PIT_", "HEAD_YAW_"):
    o = b.to_manifold(parts[name][0])
    t = o.transform(R[:3, :].tolist())
    print(f"{name}: volume {o.volume():.0f}, differs from its half-turned self by {(o - t).volume():.0f} mm3 (about head pitch u axis)")
