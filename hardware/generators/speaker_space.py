"""Where does the 40 mm speaker fit in the head or the trunk (argv[1] = head | trunk)? Voxel search in the assembled MF90 model (sim frame, mm).
Speaker (the measurements 16.11.): flange 40 mm x 3 mm, basket 37 -> 33 mm over 9 mm, magnet 18 mm x 5 mm,
19 mm deep with the cone front; 1 mm clearance all round. It must sit inside the head (convex hull of the
head shells), touch nothing, and its front must lie against a shell wall (sound holes there).
Prints the best spots per direction the speaker faces.  python speaker_space.py"""
import sys

import numpy as np
import trimesh
from scipy.ndimage import binary_closing, binary_dilation, binary_fill_holes
from scipy.signal import fftconvolve

P = 1.0  # voxel, mm
CLEAR = 1.0
REGION = sys.argv[1] if len(sys.argv) > 1 else "head"
SHELLS = {"head": ["NONE_28", "HEAD_BOTTOM", "FACE", "EYE"],
          "trunk": ["BODY_SHELL_LEFT", "BODY_SHELL_RIGHT", "BODY", "BATTERY", "ENCLOSURE_FOR_V1"]}[REGION]
scene = trimesh.load("assembly/mf90.glb")
meshes = {}
for n in scene.graph.nodes_geometry:
    T, g = scene.graph[n]
    meshes[n] = scene.geometry[g].copy().apply_transform(T).apply_scale(1000)
hull = trimesh.util.concatenate([meshes[n] for n in SHELLS]).convex_hull
lo, hi = hull.bounds[0] - 3, hull.bounds[1] + 3
shape = np.ceil((hi - lo) / P).astype(int)
idx = np.indices(shape).reshape(3, -1).T
pts = lo + (idx + 0.5) * P
n_f, c_f = hull.face_normals, hull.triangles_center  # convex: inside = behind every face plane
inside = np.ones(len(pts), bool)
for nrm, c in zip(n_f, c_f):
    inside &= (pts - c) @ nrm <= 0
inside = inside.reshape(shape)


def vox(m):
    g = np.zeros(shape, bool)
    s = m.sample(int(m.area / (P * P) * 4) + 1000)
    k = np.floor((s - lo) / P).astype(int)
    k = k[np.all((k >= 0) & (k < shape), axis=1)]
    g[tuple(k.T)] = True
    if m.is_watertight:  # solid parts: fill the inside too (closed surface voxels)
        g = binary_fill_holes(binary_closing(g, iterations=1)) | g
    return g


head = [n for n, m in meshes.items() if (m.bounds[1][2] > 70 and m.bounds[0][2] > 30) if REGION == "head"] or \
       [n for n, m in meshes.items() if np.all(m.bounds[0] < hi) and np.all(m.bounds[1] > lo)]
V = {n: vox(meshes[n]) for n in head}
shell = np.zeros(shape, bool)
for n in SHELLS:
    shell |= V[n]
near_wall = binary_dilation(shell, iterations=3)


def speaker(axis, sign):
    """Voxel kernel of the speaker, front layer marked; facing +axis if sign > 0."""
    prof = [(2, 40), (3, 40), (9, 37), (5, 18)]  # (depth, diameter), front to back
    depth = sum(d for d, _ in prof)
    r = 21
    k = np.zeros((depth, 2 * r + 1, 2 * r + 1), bool)
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    z = 0
    for d, dia in prof:
        k[z:z + d] = (yy ** 2 + xx ** 2) <= (dia / 2 + CLEAR) ** 2
        z += d
    front = np.zeros_like(k)
    front[0] = k[0]
    if sign > 0:
        k, front = k[::-1], front[::-1]
    order = {0: (0, 1, 2), 1: (1, 0, 2), 2: (1, 2, 0)}[axis]
    return np.transpose(k, order), np.transpose(front, order)


def search(cut=()):
    occ = np.zeros(shape, bool)
    for n, v in V.items():
        if n not in cut:
            occ |= v
    blocked = binary_dilation(occ, iterations=int(CLEAR / P)) | ~inside
    out = {}
    for (axis, sign), label in NAMES.items():
        k, front = speaker(axis, sign)
        hits = fftconvolve(blocked.astype(float), k[::-1, ::-1, ::-1].astype(float), mode="valid")
        free = hits < 0.5
        shift = [0, 0, 0]
        shift[axis] = -sign * 2  # front layer 2 mm further out lies near a shell wall
        nw = np.roll(near_wall, shift, axis=(0, 1, 2))
        wall = fftconvolve(nw.astype(float), front[::-1, ::-1, ::-1].astype(float), mode="valid") / front.sum()
        ok = free & (wall > 0.6)
        c = np.argwhere(ok)
        centre = lo + (c + np.array(k.shape) / 2) * P
        best = centre[np.argsort(-wall[ok])][:1]
        out[label] = (int(free.sum()), int(ok.sum()), best[0] if len(best) else None)
    return out


NAMES = {(0, 1): "forward (face)", (0, -1): "backward", (1, 1): "left", (1, -1): "right",
         (2, 1): "up (top of head)", (2, -1): "down"}
CUTS = {"head": (("all parts as they are", ()), ("HEAD_SERVO_SUPPORT may get a hole", ("HEAD_SERVO_SUPPORT",))),
        "trunk": (("all parts as they are", ()), ("without the old controller lid (new case planned)", ("ENCLOSURE_FOR_V1",)))}
for title, cut in CUTS[REGION]:
    print(f"== {title}")
    for label, (n_free, n_ok, best) in search(cut).items():
        where = f", e.g. centre {np.round(best, 0)}" if best is not None else ""
        print(f"  facing {label:18s}: free spots {n_free:6d}, against a wall {n_ok:6d}{where}")
