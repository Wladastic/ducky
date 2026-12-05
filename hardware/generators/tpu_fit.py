"""Where does MOUTH_BOTTOM_TPU sit on the JAW? Neither the 3MF assembly nor the sim has it. Multi-start
ICP of the TPU onto the jaw (24 axis turns x a few offsets, JAW print coordinates); a part that
mates has many of its points right on the jaw. Reports the best poses."""
import itertools

import numpy as np
import trimesh

import build_mf90 as b

jaw = trimesh.load(b.SRC / "V5_AUDIO_VIDEO_JAW.stl")
tpu = trimesh.load(b.SRC / "V5_AUDIO_VIDEO_MOUTH_BOTTOM_TPU.stl")
pts, _ = trimesh.sample.sample_surface(tpu, 1500, seed=0)
pts -= tpu.bounds.mean(0)
rots = []
for perm in itertools.permutations(range(3)):
    for signs in itertools.product((1, -1), repeat=3):
        R = np.zeros((3, 3))
        for i, (j, sg) in enumerate(zip(perm, signs)):
            R[j, i] = sg
        if np.linalg.det(R) > 0:
            rots.append(R)
lo, hi = jaw.bounds
starts = [np.array([x, y, z]) for x in (0.0,) for y in np.linspace(lo[1], hi[1], 5) for z in np.linspace(lo[2], hi[2], 4)]
res = []
for R in rots:
    for t in starts:
        M0 = np.eye(4); M0[:3, :3] = R; M0[:3, 3] = t
        M, _, cost = trimesh.registration.icp(pts, jaw, initial=M0, max_iterations=40, scale=False)
        _, d, _ = jaw.nearest.on_surface(trimesh.transform_points(pts, M))
        res.append(((d < 0.3).mean(), float(np.median(d)), M))
res.sort(key=lambda r: -r[0])
for frac, med, M in res[:6]:
    c = trimesh.transform_points([[0, 0, 0]], M)[0]
    print(f"on the jaw {frac:.0%}, median {med:.2f} mm, centre {np.round(c, 1)}")
np.save(b.HERE / "tpu_best.npy", res[0][2] @ trimesh.transformations.translation_matrix(-tpu.bounds.mean(0)))
