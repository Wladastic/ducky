"""The assembled duck from a Bambu Studio 3MF (xgoduck_hardware/3DManufacturingFormat): every volume
in the pose of the project's assembly view (Metadata/model_settings.config <assemble>).

  volumes(path) -> list of dict(name, object, mesh) with the mesh in assembly coordinates (mm)"""
import re
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

NS = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
P_NS = "{http://schemas.microsoft.com/3dmanufacturing/production/2015/06}"
HW = Path.home() / "local_ai/xgoduck_hardware/3DManufacturingFormat"


def matrix(text):
    """3MF 3x4 row-major-by-column transform '-> 4x4'."""
    v = [float(x) for x in text.split()]
    M = np.eye(4)
    M[:3, :3] = np.array(v[:9]).reshape(3, 3).T
    M[:3, 3] = v[9:12]
    return M


def meshes(z, path):
    """objectid -> trimesh for one sub-model file."""
    out = {}
    root = ET.fromstring(z.read(path.lstrip("/")))
    for obj in root.iter(f"{{{NS['m']}}}object"):
        mesh = obj.find("m:mesh", NS)
        if mesh is None:
            continue
        v = np.array([[float(p.get(k)) for k in "xyz"] for p in mesh.find("m:vertices", NS)])
        f = np.array([[int(t.get(k)) for k in ("v1", "v2", "v3")] for t in mesh.find("m:triangles", NS)])
        out[obj.get("id")] = trimesh.Trimesh(v, f, process=False)
    return out


def volumes(path, with_component=True):
    z = zipfile.ZipFile(path)
    model = ET.fromstring(z.read("3D/3dmodel.model"))
    comps = {}
    for obj in model.find("m:resources", NS).findall("m:object", NS):
        c = obj.find("m:components", NS)
        if c is not None:
            comps[obj.get("id")] = [(k.get(f"{P_NS}path"), k.get("objectid"), matrix(k.get("transform", "1 0 0 0 1 0 0 0 1 0 0 0")))
                                    for k in c.findall("m:component", NS)]
    settings = ET.fromstring(z.read("Metadata/model_settings.config"))
    names, parts = {}, {}
    for obj in settings.findall("object"):
        names[obj.get("id")] = next((m.get("value") for m in obj.findall("metadata") if m.get("key") == "name"), obj.get("id"))
        parts[obj.get("id")] = [next((m.get("value") for m in p.findall("metadata") if m.get("key") == "name"), "")
                                for p in obj.findall("part")]
    inst, vol = {}, {}
    for a in settings.iter("assemble_item"):
        if a.get("instance_id") is not None:
            inst[a.get("object_id")] = matrix(a.get("transform"))
        elif a.get("volume_id") is not None:
            vol[(a.get("object_id"), int(a.get("volume_id")))] = matrix(a.get("transform"))
    cache, out = {}, []
    for oid, clist in comps.items():
        if oid not in inst:
            continue
        for k, (sub, sid, C) in enumerate(clist):
            if sub not in cache:
                cache[sub] = meshes(z, sub)
            mesh = cache[sub][sid].copy()
            T = inst[oid] @ vol.get((oid, k), np.eye(4)) @ (C if with_component else np.eye(4))
            mesh.apply_transform(T)
            vname = parts[oid][k] if k < len(parts.get(oid, [])) else f"{names.get(oid, oid)}_{k}"
            out.append({"name": vname or names.get(oid, oid), "object": names.get(oid, oid), "mesh": mesh})
    return out


def kabsch(A, B):
    """Rigid transform taking points A onto B (same order)."""
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    M = np.eye(4)
    M[:3, :3] = Vt.T @ np.diag([1, 1, d]) @ U.T
    M[:3, 3] = cb - M[:3, :3] @ ca
    return M


def stl_poses(stl_dir, prefix, project="xgoduckV5.3mf"):
    """Print STL name -> 4x4 pose in the project's assembly frame. The STLs are the project's
    volumes moved onto the plate, triangles in the same order, so the pose is exact (Kabsch on the
    triangle centres). Copies (_01/_02) each take a different volume."""
    vols = volumes(HW / project)
    used, out = set(), {}
    for f in sorted(Path(stl_dir).glob(f"{prefix}*.stl")):
        name = f.stem.removeprefix(prefix)
        stl = trimesh.load(f, process=False)
        best = None
        for i, v in enumerate(vols):
            if i in used or len(v["mesh"].faces) != len(stl.faces):
                continue
            if re.sub(r"_\d\d$", "", name) not in (v["name"], re.sub(r"\.stl$", "", v["name"], flags=re.I)):
                continue
            M = kabsch(stl.triangles_center, v["mesh"].triangles_center)
            res = float(np.abs(trimesh.transform_points(stl.triangles_center, M) - v["mesh"].triangles_center).max())
            if res < 0.01 and (best is None or res < best[1]):
                best = (M, res, i)
        if best:
            used.add(best[2])
            out[name] = best[0]
    far = "FACE_CAMERA" not in out or np.linalg.norm(out["FACE_CAMERA"][:3, 3] - out.get("FACE", np.eye(4))[:3, 3]) > 150
    if "FACE" in out and far and (Path(stl_dir) / f"{prefix}FACE_CAMERA.stl").exists():  # left on its plate
        face = trimesh.load(Path(stl_dir) / f"{prefix}FACE.stl").apply_transform(out["FACE"])
        out["FACE_CAMERA"] = camera_pose(face, trimesh.load(Path(stl_dir) / f"{prefix}FACE_CAMERA.stl"))
    return out



def camera_pose(face, stl):
    """FACE_CAMERA is not in the project's assembly. It is a plate (four screw holes) with a lens tube
    along print z. Estimated: the tube runs forward through the face's Ø20 camera hole into the eye,
    the plate lies on the screw bosses at the back of the face, long side level.
    face: FACE in assembly coordinates (front +y, down +z)."""
    lo, hi = face.bounds
    xs, zs = np.meshgrid(np.arange(lo[0], hi[0], 0.25), np.arange(lo[2], hi[2], 0.25))
    org = np.c_[xs.ravel(), np.full(xs.size, lo[1] - 5), zs.ravel()]
    hit = face.ray.intersects_any(org, np.tile([0, 1.0, 0], (len(org), 1)))
    holes = org[~hit]
    mid = holes[np.abs(holes[:, 0] - (lo[0] + hi[0]) / 2) < 8]  # the camera hole, in the middle
    cx = (mid[:, 0].min() + mid[:, 0].max()) / 2
    col = mid[(np.abs(mid[:, 0] - cx) < 1.0) & (mid[:, 2] > lo[2] + 1.0)]  # minus misses at the outline
    cz = (col[:, 2].min() + col[:, 2].max()) / 2
    areas = [(z, stl.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1]).to_planar()[0].area)
             for z in np.arange(0.1, 5.0, 0.1)]
    plate_top = max(z for z, a in areas if a > 0.5 * max(a for _, a in areas))
    R = np.eye(4)
    R[:3, :3] = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)  # print x -> x, y -> -z, z -> +y
    T = trimesh.transformations.translation_matrix([cx, lo[1], cz])
    return T @ R @ trimesh.transformations.translation_matrix([0, 0, -plate_top])

if __name__ == "__main__":
    import sys
    for v in volumes(HW / (sys.argv[1] if len(sys.argv) > 1 else "xgoduckV5.3mf")):
        m = v["mesh"]
        print(f"{v['object']:28s} {v['name']:28s} faces {len(m.faces):6d} centre {np.round(m.bounds.mean(0), 1)} extents {np.round(m.extents, 1)}")

