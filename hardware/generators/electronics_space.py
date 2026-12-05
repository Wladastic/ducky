"""Where the trunk electronics and the head camera board go (assembled frame of assembly/mf90.glb, mm,
x forward, y left, z up). Result 16.11.:
- ENCLOSURE_FOR_V1 (original controller lid) sits on the back of the BATTERY case: x -59.9..-34.4,
  y +-29.9, z -68.8..6.2; open towards the battery, 3 M3 screws along x at (y, z) = (-8.9, -63.1),
  (19.0, -63.1), (-24.1, -12.3): clearance 3.6 in the lid, 2.8 (thread-forming) in the battery case.
  Back wall has a 15.4 x 17.6 window at y 0.2..15.6, z -65.9..-48.3.
- BATTERY case inner ~43 (y) x 71 (z): the Lumix 7.2 V pack (47.5 x 35.5 x 17.5) fits standing.
- FACE_CAMERA holds the camera behind EYE: x 75.9..100.3, y +-25.8, z 96.4..119.3.
  python electronics_space.py"""
import numpy as np
import trimesh

scene = trimesh.load("assembly/mf90.glb")


def part(name):
    T, g = scene.graph[name]
    return scene.geometry[g].copy().apply_transform(T).apply_scale(1000)


def loops(m, axis, at):
    o = np.zeros(3)
    o[axis] = at
    sec = m.section(plane_origin=o, plane_normal=np.eye(3)[axis])
    out = []
    for e in ([] if sec is None else sec.discrete):
        c = e.mean(0)
        r = np.linalg.norm(e - c, axis=1)
        out.append((c, 2 * r.mean(), r.std() / max(r.mean(), 1e-6), e.min(0), e.max(0)))
    return out


for name in ["ENCLOSURE_FOR_V1", "BATTERY", "BODY", "FACE", "FACE_CAMERA", "EYE", "FACE_TOF", "FACE_LIGHT"]:
    lo, hi = part(name).bounds
    print(f"{name:18s} min {np.round(lo, 1)} max {np.round(hi, 1)}")
for name, xs in (("ENCLOSURE_FOR_V1", (-59, -50, -44, -38)), ("BATTERY", (-34.8, -15))):
    m = part(name)
    for x in xs:
        L = loops(m, 0, x)
        print(f"{name} x={x}: holes", [(np.round(c[1:], 1).tolist(), round(d, 1)) for c, d, sd, lo, hi in L if d < 6 and sd < 0.12],
              "| regions", [(np.round(lo[1:], 1).tolist(), np.round(hi[1:], 1).tolist()) for c, d, sd, lo, hi in L if d >= 6][:5])
