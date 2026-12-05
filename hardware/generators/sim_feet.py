"""Sim foot meshes for the MF90 build: the V5 print foot is registered onto the sim foot (foot + TPU
pad), its driven cheek is removed there and the modified print foot is added. Written in metres
next to the sim assets as {left,right}_ankle_mf90.stl."""
from pathlib import Path

import numpy as np
import trimesh

import build_mf90 as b

ASSETS = Path.home() / "local_ai/xgoduck_rl/src/mjlab_microduck/robot/xgoduck/assets"
SIM_FEET = {"V5_AUDIO_VIDEO_LEFT_FOOT": "left_ankle", "V5_AUDIO_VIDEO_RIGHT_FOOT": "right_ankle"}

for name, sim_name in SIM_FEET.items():
    sim = trimesh.load(ASSETS / f"{sim_name}.stl")
    sim.apply_scale(1000.0)
    src = trimesh.load(b.SRC / f"{name}.stl")
    M, _ = trimesh.registration.mesh_other(src, sim, samples=3000, scale=False, icp_first=20, icp_final=100)
    p, _ = trimesh.sample.sample_surface(src.copy().apply_transform(M), 3000)
    err = np.abs(trimesh.proximity.signed_distance(sim, p))
    side, inner = b.driven_cheek(src)
    xs = (inner - 0.01, inner + 5.0) if side > 0 else (-inner - 5.0, -inner + 0.01)
    old_cheek = b.box(xs, (-40, 40), (b.SOLE_TOP + 0.01, 40))
    new = trimesh.load(b.OUT / f"{name}_mf90.stl")
    T = M[:3, :].tolist()
    out = b.to_trimesh((b.to_manifold(sim) - old_cheek.transform(T)) + b.to_manifold(new).transform(T))
    print(f"{sim_name}: print foot on sim foot median {np.median(err):.2f} mm, p95 {np.percentile(err, 95):.2f} mm; "
          f"watertight {out.is_watertight}, extents {np.round(sim.extents, 1)} -> {np.round(out.extents, 1)} mm")
    out.apply_scale(0.001)
    out.export(ASSETS / f"{sim_name}_mf90.stl")
