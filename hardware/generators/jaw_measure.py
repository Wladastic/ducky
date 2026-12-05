"""The jaw's servo pad (V5 JAW, print coordinates): centre hole, screw holes, wall, measured with rays
along +x through the side wall at the disc position (y 24.05, z 20.3; head_build.mouth_placement)."""
import numpy as np
import trimesh

import build_mf90 as b

jaw = trimesh.load(b.SRC / "V5_AUDIO_VIDEO_JAW.stl")
y0, z0 = 24.05, 20.3
print("jaw bounds", np.round(jaw.bounds, 2).tolist())


def wall(y, z):
    locs, _, _ = jaw.ray.intersects_location([[0.0, y, z]], [[1.0, 0, 0]], multiple_hits=True)  # from inside to the +x wall
    xs = np.sort(locs[:, 0]) if len(locs) else np.array([])
    return xs[:2] if len(xs) else None


for r in np.arange(0, 11.01, 0.25):
    hits = [wall(y0 + r * np.cos(a), z0 + r * np.sin(a)) for a in np.radians(np.arange(0, 360, 45))]
    solid = sum(h is not None for h in hits)
    xs = [np.round(h, 2).tolist() for h in hits if h is not None][:1]
    print(f"r {r:5.2f}: material at {solid}/8 angles, first wall {xs}")
