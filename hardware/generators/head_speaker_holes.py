"""The V5 head top shell (NONE_28) has two speaker grilles on its underside: where are they, how big,
and which round rings hold the speakers? Assembled sim frame, mm.  python head_speaker_holes.py"""
import numpy as np
import trimesh
from scipy import ndimage

s = trimesh.load("assembly/mf90.glb")
T, g = s.graph["NONE_28"]
m = s.geometry[g].copy().apply_transform(T).apply_scale(1000)
lo, hi = m.bounds
print(f"NONE_28 x {lo[0]:.1f}..{hi[0]:.1f} y {lo[1]:.1f}..{hi[1]:.1f} z {lo[2]:.1f}..{hi[2]:.1f}")
xs = np.arange(lo[0], hi[0], 0.5)
ys = np.arange(lo[1], hi[1], 0.5)
X, Y = np.meshgrid(xs, ys, indexing="ij")
org = np.c_[X.ravel(), Y.ravel(), np.full(X.size, lo[2] - 5)]
hit = m.ray.intersects_any(org, np.tile([0, 0, 1.0], (len(org), 1))).reshape(X.shape)
outline = ndimage.binary_fill_holes(ndimage.binary_closing(hit, iterations=6))
open_ = outline & ~hit
lab, n = ndimage.label(ndimage.binary_closing(open_, iterations=3))
print("see-through openings (slats merged):")
for i in range(1, n + 1):
    c = np.argwhere(lab == i)
    if len(c) < 40:
        continue
    px, py = xs[c[:, 0]], ys[c[:, 1]]
    print(f"  centre x {px.mean():6.1f} y {py.mean():6.1f}; x {px.min():.1f}..{px.max():.1f}, y {py.min():.1f}..{py.max():.1f};"
          f" open {len(c) * 0.25:.0f} mm2")
for z in np.arange(lo[2] + 1, hi[2], 2):
    sec = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    if sec is None:
        continue
    rings = []
    for e in sec.discrete:
        c = e.mean(0)
        r = np.linalg.norm(e[:, :2] - c[:2], axis=1)
        if 6 < r.mean() < 30 and r.std() < 0.08 * r.mean():
            rings.append(f"({c[0]:.1f}, {c[1]:.1f}) d={2 * r.mean():.1f}")
    if rings:
        print(f"z={z:.0f}: round loops {rings}")
