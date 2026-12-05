"""Plot planar cross-sections of an STL at several heights along one axis (PNG)."""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh

path, axis = Path(sys.argv[1]), "xyz".index(sys.argv[2])
levels = [float(v) for v in sys.argv[3].split(",")]
out = Path(sys.argv[4])
m = trimesh.load(path)
normal = np.eye(3)[axis]
other = [i for i in range(3) if i != axis]
fig, axes = plt.subplots(1, len(levels), figsize=(4.2 * len(levels), 4.6))
for ax, z in zip(np.atleast_1d(axes), levels):
    origin = np.zeros(3)
    origin[axis] = z
    sec = m.section(plane_origin=origin, plane_normal=normal)
    if sec is not None:
        for e in sec.discrete:
            ax.plot(e[:, other[0]], e[:, other[1]], "k-", lw=0.8)
    ax.set_title(f"{'xyz'[axis]} = {z}")
    ax.set_aspect("equal")
    ax.grid(True, lw=0.3)
    ax.set_xlim(m.bounds[0, other[0]] - 2, m.bounds[1, other[0]] + 2)
    ax.set_ylim(m.bounds[0, other[1]] - 2, m.bounds[1, other[1]] + 2)
    ax.set_xlabel("xyz"[other[0]]); ax.set_ylabel("xyz"[other[1]])
fig.suptitle(path.name)
fig.tight_layout()
fig.savefig(out, dpi=90)
