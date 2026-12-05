"""Room behind the face for the ESP32-S3-CAM: from the back of FACE, rays go backwards (into the head)
over the face area; the first part hit gives the free depth. Uses the mf90 3D model (assembly/mf90.glb,
metres, sim frame), where the face sits as in the V5 3MF assembly."""
import json

import numpy as np
import trimesh

scene = trimesh.load("assembly/mf90.glb")
info = json.load(open("assembly/mf90.json"))["parts"]
meshes = {}
for node in scene.graph.nodes_geometry:
    T, g = scene.graph[node]
    meshes[node] = scene.geometry[g].copy().apply_transform(T)
face = meshes["FACE"]
skip = {"FACE", "EYE", "FACE_CAMERA", "FACE_LIGHT", "FACE_TOF"}
others = trimesh.util.concatenate([m for n, m in meshes.items() if n not in skip])
# face normal: the face is thin along one axis; the eye sits in front of it
c = face.bounding_box_oriented.primitive.transform
ax = c[:3, :3][:, np.argmin(face.bounding_box_oriented.primitive.extents)]
if (meshes["EYE"].centroid - face.centroid) @ ax < 0:
    ax = -ax  # ax points out of the face, forward
up = np.array([0, 0, 1.0]); side = np.cross(up, ax); side /= np.linalg.norm(side); up = np.cross(ax, side)
cam = meshes["EYE"].centroid
back = face.vertices @ ax
print(f"face {np.round(face.extents * 1000, 1)} mm, forward axis {np.round(ax, 2)}, camera hole centre {np.round(cam * 1000, 1)} mm")
rows = []
for dz in np.arange(-0.016, 0.0161, 0.004):
    row = []
    for dx in np.arange(-0.026, 0.0261, 0.004):
        p = cam + side * dx + up * dz
        p = p - ax * (p @ ax - back.min()) + ax * 0.0005  # start on the face's back plane
        locs, _, _ = others.ray.intersects_location([p], [-ax])
        d = np.linalg.norm(locs - p, axis=1).min() * 1000 if len(locs) else 99
        row.append(d)
    rows.append(row)
print("free depth behind the face in mm (columns: side -26..+26 mm, rows: down -16..+16 mm around the camera hole)")
for dz, row in zip(np.arange(-16, 17, 4), rows):
    print(f"{dz:+4d} " + " ".join(f"{v:4.0f}" for v in row))
