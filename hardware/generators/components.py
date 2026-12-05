"""List the connected shells of each XgoDuck link mesh (sim assets, link frame, metres → mm)."""
import sys
from pathlib import Path

import numpy as np
import trimesh

ASSETS = Path.home() / "local_ai/xgoduck_rl/src/mjlab_microduck/robot/xgoduck/assets"

for name in sys.argv[1:]:
    mesh = trimesh.load(ASSETS / f"{name}.stl")
    parts = mesh.split(only_watertight=False)
    print(f"== {name}: {len(parts)} shells, bbox {np.round(mesh.extents * 1000, 1)}")
    rows = []
    for i, p in enumerate(parts):
        ext = np.round(np.sort(p.extents)[::-1] * 1000, 1)
        rows.append((abs(p.volume) * 1e9, i, ext, np.round(p.bounds.mean(axis=0) * 1000, 1), len(p.faces)))
    for vol, i, ext, ctr, nf in sorted(rows, key=lambda r: -r[0])[:25]:
        print(f"  #{i:3d} vol {vol:9.0f} mm3  extents {ext}  center {ctr}  faces {nf}")
