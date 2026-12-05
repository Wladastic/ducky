"""A MuJoCo robot's visual meshes at q = 0 as one GLB for the Duck Menu 3D view (MicroDuck for the
side-by-side comparison), decimated like assembly_glb.py: `.venv/bin/python sim_glb.py`

Writes assembly/microduck.glb (metres, Z up) and assembly/microduck.json like assembly_glb.py."""
import json
import re
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from trimesh.visual.material import PBRMaterial

from assembly_glb import decimate

HERE = Path(__file__).parent
OUT = HERE / "assembly"
ROBOT = Path.home() / "local_ai/xgoduck_rl/src/mjlab_microduck/robot/microduck/robot_walk.xml"
COLORS = {
    "MicroDuck print part": (205, 207, 212, 255),
    "Servo XL330 (bought)": (60, 62, 70, 255),
    "Electronics": (60, 150, 90, 255),
    "Bearings / other": (150, 152, 160, 255),
}


def category(mesh_name):
    n = mesh_name.lower()
    if "xl330" in n or "servo" in n:
        return "Servo XL330 (bought)"
    if "bearing" in n or "screw" in n or "nut" in n:
        return "Bearings / other"
    if any(k in n for k in ("pcb", "board", "battery", "bno", "imu", "camera", "speaker", "esp", "rpi", "raspberry",
                            "np_f970", "lens")) and "holder" not in n:
        return "Electronics"
    return "MicroDuck print part"


def main():
    model = mujoco.MjModel.from_xml_path(str(ROBOT))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    scene, info = trimesh.Scene(), {}
    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or model.geom_contype[g] or model.geom_conaffinity[g]:
            continue  # visual meshes only
        m = model.geom_dataid[g]
        v0, nv = model.mesh_vertadr[m], model.mesh_vertnum[m]
        f0, nf = model.mesh_faceadr[m], model.mesh_facenum[m]
        verts = model.mesh_vert[v0:v0 + nv] @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g]
        # its shells are smooth CAD surfaces: keep more faces than assembly_glb does
        mesh = decimate(trimesh.Trimesh(verts, model.mesh_face[f0:f0 + nf], process=False), keep=0.4, floor=4000)
        mesh_name = model.mesh(m).name or f"mesh{m}"
        body = model.body(model.geom_bodyid[g]).name
        cat = category(mesh_name)
        mesh.visual = trimesh.visual.TextureVisuals(material=PBRMaterial(
            baseColorFactor=COLORS[cat], metallicFactor=0.0, roughnessFactor=0.75))
        node = f"{body}__{mesh_name}__{g}"
        scene.add_geometry(mesh, node_name=node, geom_name=node)
        label = re.sub(r"_+", " ", re.sub(r"__configuration__.*", "", mesh_name)).strip()
        info[node] = {"label": f"{label} ({body})", "category": cat, "file": None, "count": 1}
    OUT.mkdir(exist_ok=True)
    scene.export(OUT / "microduck.glb")
    used = {v["category"] for v in info.values()}
    (OUT / "microduck.json").write_text(json.dumps({
        "title": "MicroDuck (Pollen Robotics, sim model)",
        "colors": {k: list(v[:3]) for k, v in COLORS.items() if k in used}, "parts": info},
        ensure_ascii=False, indent=1))
    print(f"microduck: {len(info)} meshes, {(OUT / 'microduck.glb').stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
