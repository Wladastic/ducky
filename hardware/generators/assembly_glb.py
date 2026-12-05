"""The complete MF90 duck as one GLB for the Duck Menu 3D view.

Every printed V5 part is registered onto the sim assembly (q = 0) by its oriented bounding box and
ICP; parts that the MF90 build changes are shown as their _mf90 version in the same place. At each
joint the 1910 is replaced by frame + MF90 + output disc (sim_servos.py layout); the mouth 1910
becomes the printed dummy. Meshes are decimated for the viewer.

Also builds the originals for comparison: V5 and V2 print parts with their HD-1910s, and every Ducky print set
(~/local_ai/ducky/hardware/Ducky_V2.<n>): the same poses, but each part from that version's own files (ANKLE_SHANK
and ANKLE_DISC from V2.5, NPF_HOLDER and ELECTRONICS_CASE from V2.7, the beak MF90 in its frame).
`MF90_KABEL=welle python assembly_glb.py mf90 v5 v2 ducky` writes assembly/<set>.glb (metres, Z up) and assembly/<set>.json
(title, colours, node -> file, label, category, count)."""
import json
from pathlib import Path

import numpy as np
import trimesh
from trimesh.visual.material import PBRMaterial

import ankle_b as ab
import build_mf90 as b
import head_build as hb
import head_check as hc
import make_print_sets as mps
import sim_servos as ss
import v5_3mf
from assembly import link_transforms, servo_frame, shells

OUT = b.HERE / "assembly"
FERN = "V5_AUDIO_VIDEO_MF90"  # main print set (cable at the shaft end)
COLORS = {  # category -> RGBA
    "V5 original": (205, 207, 212, 255),
    "MF90 replacement": (240, 158, 60, 255),
    "MF90 new part": (70, 140, 230, 255),
    "Ducky part": (90, 190, 120, 255),
    "Servo MF90 (bought)": (120, 84, 60, 255),
    "TPU": (70, 72, 78, 255),
    "Bearings / other": (150, 152, 160, 255),
    "V2 original": (205, 207, 212, 255),
    "Servo HD-1910 (bought)": (60, 62, 70, 255),
    "Electronics (bought)": (46, 158, 91, 255),
}
LABELS = {
    "BODY": "Body", "BODY_SHELL_LEFT": "Body shell left", "BODY_SHELL_RIGHT": "Body shell right",
    "BATTERY": "Battery cover", "FACE": "Face", "FACE_LIGHT": "Face: light", "FACE_TOF": "Face: distance sensor (ToF)",
    "FACE_CAMERA": "Face: camera holder", "EYE": "Eye", "JAW": "Lower beak", "NONE_28": "Head top shell",
    "HEAD_BOTTOM": "Head bottom", "HEAD_PIT_": "Head pitch bracket", "HEAD_YAW_": "Head yaw bracket",
    "HEAD_SERVO_SUPPORT": "Head servo support", "NECK_01": "Neck 1", "NECK_02": "Neck 2",
    "HIP_YAW_01": "Hip yaw bracket 1", "HIP_YAW_02": "Hip yaw bracket 2", "HIP_YAW_SUPPORT": "Hip yaw support",
    "HIP_ROL_OUTPUT_01": "Hip roll output 1", "HIP_ROL_OUTPUT_02": "Hip roll output 2",
    "HIP_ROL_SHELL_01": "Hip roll shell 1", "HIP_ROL_SHELL_02": "Hip roll shell 2",
    "THIGH_LEFT_SHELL": "Thigh shell left", "THIGH_RIGHT_SHELL": "Thigh shell right",
    "THIGT_SUPPORT_01": "Thigh support 1", "THIGT_SUPPORT_02": "Thigh support 2",
    "SHANK_01": "Shank 1", "SHANK_02": "Shank 2", "ANKLE_AXIS_01": "Ankle axle 1",
    "ANKLE_AXIS_02": "Ankle axle 2", "LEFT_FOOT": "Foot left", "RIGHT_FOOT": "Foot right",
    "FOOT_BOTTOM_TPU_01": "Sole (TPU) 1", "FOOT_BOTTOM_TPU_02": "Sole (TPU) 2",
    "MOUTH_BOTTOM_TPU": "Beak bottom (TPU)", "MOUTH_UP_TPU": "Beak top (TPU)",
    "ENCLOSURE_FOR_V1": "Backpack (board V1)", "NPF_HOLDER": "Battery holder (NP-F550)",
    "ELECTRONICS_CASE": "Electronics case", "NPF_CONTACT_PLATE": "Battery contact plate",
    "NPF_CONTACT_COVER": "Battery contact cover", "NPF_TOP_PLATE": "Battery contact plate (top)",
    "NPF_TOP_COVER": "Battery contact cover (top)", "NPF_BOTTOM_LID": "Battery bottom lid (springs)", "ELECTRONICS_LID": "Electronics case lid", "ANKLE_SHANK": "Ankle shank + frame", "ANKLE_DISC": "Ankle disc",
    "FRAME": "Servo frame", "FRAME_HEAD_ROLL": "Servo frame (tight pocket)", "FRAME_NECK": "Servo frame (neck)",
    "FRAME_ANKLE": "Ankle frame", "OUTPUT_DISC": "Output disc", "OUTPUT_DISC_NECK": "Output disc (neck)",
    "OUTPUT_DISC_ANKLE_NECK": "Output disc (ankle / neck)", "MOUTH_DISC": "Beak disc", "ENCLOSURE_FOR_V1P1": "Backpack (board V1.1)",
    # V2 names
    "HEAD_COVER": "Head cover", "HEAD_PITCH": "Head pitch bracket", "HEAD_PLATFORM": "Head platform",
    "head_yaw": "Head yaw bracket", "EYE_HOUSING": "Eye housing", "NECK_CONNECTOR_PLATE_01": "Neck plate 1",
    "NECK_CONNECTOR_PLATE_02": "Neck plate 2", "ROLL_SERVO_COVER_PLATE_01": "Roll servo cover 1",
    "ROLL_SERVO_COVER_PLATE_02": "Roll servo cover 2", "THIGH_SUPPORT_01": "Thigh support 1",
    "THIGH_SUPPORT_02": "Thigh support 2", "ankle_axis_01": "Ankle axle 1", "ankle_axis_02": "Ankle axle 2",
}
JOINT_NAMES = {
    "hip_yaw": "hip yaw", "hip_roll": "hip roll", "hip_pitch": "hip pitch", "knee": "knee", "ankle": "ankle",
    "neck_pitch": "neck pitch", "head_pitch": "head pitch", "head_yaw": "head yaw", "head_roll": "head roll",
}


def joint_label(name):
    side = "left " if name.startswith("left_") else "right " if name.startswith("right_") else ""
    key = name.removeprefix("left_").removeprefix("right_").removesuffix("_joint")
    return f"{side}{JOINT_NAMES.get(key, key)}"


def obb_extents(mesh):
    return np.sort(mesh.bounding_box_oriented.primitive.extents)


def register(part, target):
    np.random.seed(0)  # same samples every run
    M, _ = trimesh.registration.mesh_other(part, target, samples=1500, scale=False, icp_first=10, icp_final=60)
    pts, _ = trimesh.sample.sample_surface(part.copy().apply_transform(M), 1500, seed=0)
    _, dist, _ = target.nearest.on_surface(pts)
    return M, float(np.median(dist))


def one_sided(mesh, M, target):
    pts, _ = trimesh.sample.sample_surface(mesh.copy().apply_transform(M), 1500, seed=0)
    _, dist, _ = target.nearest.on_surface(pts)
    return float(np.median(dist))


def joint_anchored(name, mesh, T, S, joints, soles=()):
    """Thigh shells and feet sit on a servo whose frame build_mf90 knows in the STL: map that
    frame onto the sim servo frame. Tries every matching joint; returns (M, error, joint).
    A foot turns about its ankle axis: with soles (from the 3MF assembly, in sim coordinates) the
    angle puts the foot's flat bottom on its sole; the sim foot has the sole fused to it and
    fits only to about 1 mm."""
    bottom = None
    if name.endswith("_FOOT") and soles:
        down = (mesh.face_normals[:, 2] < -0.99) & (mesh.triangles_center[:, 2] < 0.3)
        bottom = mesh.triangles_center[down][::max(1, int(down.sum() // 400))]
    sim_M = {}
    for j in joints:
        origin, axis, servo = servo_frame(T, S, joints, j)
        c = servo["mesh"].vertices.mean(0) - origin
        u = c - (c @ axis) * axis
        sim_M[j] = (b.placement(origin + 3.0 * axis, u / np.linalg.norm(u), -axis), servo["link"])
    stl_frames = []
    if name.startswith("THIGH_"):
        stl_frames = [b.placement((x, y, b.FRONT_Z), u) for (x, y), u in b.THIGHS[f"V5_AUDIO_VIDEO_{name}"]]
        names = [j for j in joints if "hip_pitch" in j or "knee" in j]
    elif name.endswith("_FOOT"):
        side, inner = b.driven_cheek(mesh)
        stl_frames = [b.foot_servo_frame(side, inner)]
        names = [j for j in joints if "ankle" in j and j.startswith(name.split("_")[0].lower())]  # LEFT_FOOT on left_ankle
    best = None
    for F in stl_frames:
        for j in names:
            M0 = sim_M[j][0] @ np.linalg.inv(F)
            # a foot turns about the ankle against its servo: search that angle, the shells
            # sit on their servo and need none
            child = joints[j][1]
            link = child if name.endswith("_FOOT") else sim_M[j][1]
            target = trimesh.util.concatenate([s["mesh"] for s in S if s["link"] == link and s["kind"] != "servo"])
            origin, axis = sim_M[j][0][:3, 3], sim_M[j][0][:3, 2]
            if bottom is not None:
                sole = min(soles, key=lambda m: np.linalg.norm(m.centroid - target.centroid))
                def err_at(deg):
                    R = trimesh.transformations.rotation_matrix(np.radians(deg), axis, origin) @ M0
                    _, d, _ = sole.nearest.on_surface(trimesh.transform_points(bottom, R))
                    return float(np.median(d)), R
                coarse = min(range(-180, 180, 2), key=lambda d: err_at(d)[0])
                deg = min(np.arange(coarse - 2, coarse + 2.01, 0.1), key=lambda d: err_at(d)[0])
                e, M = err_at(deg)
                if best is None or e < best[1]:
                    best = (M, e, j)
                continue
            angles = range(-180, 180, 5) if name.endswith("_FOOT") else [0]
            for deg in angles:
                M = trimesh.transformations.rotation_matrix(np.radians(deg), axis, origin) @ M0
                err = one_sided(mesh, M, target)
                if best is None or err < best[1]:
                    best = (M, err, j)
    if name.endswith("_FOOT") and bottom is None:
        pts, _ = trimesh.sample.sample_surface(mesh, 2000, seed=1)
        link = joints[best[2]][1]
        target = trimesh.util.concatenate([s["mesh"] for s in S if s["link"] == link and s["kind"] != "servo"])
        M, _, _ = trimesh.registration.icp(pts, target, initial=best[0], max_iterations=60)
        best = (M, one_sided(mesh, M, target), best[2])
    return best


def decimate(mesh, keep=0.15, floor=1500):
    target = max(floor, int(len(mesh.faces) * keep))
    if len(mesh.faces) <= target:
        return mesh
    return mesh.simplify_quadric_decimation(face_count=target)


def where_from(err):
    if err == -1.0:
        return {"source": "Pose from the assembly view of the V5 3MF project"}
    if err == -2.0:
        return {"source": "Pose estimated: tube through the camera hole into the eye, plate on the screw bosses"}
    return {"fit_mm": round(err, 2)}


def from_3mf(placed, mf90, parts):
    """The V5 project's assembly view (v5_3mf.py) holds about half the parts in their real place,
    in the sim's q = 0 pose. Parts registered well on the sim (fit < 0.3 mm) tie it to the sim; every
    part it holds goes there, through the nearest such anchor. The parts the MF90 build cuts keep
    their head_check.py pose, so the cuts stay where they were made."""
    poses = v5_3mf.stl_poses(b.SRC, "V5_AUDIO_VIDEO_")
    anchors = {n: placed[n][0] @ np.linalg.inv(P) for n, P in poses.items() if n in placed and placed[n][2] < 0.3}

    def agree(A, B):
        D = A @ np.linalg.inv(B)
        return np.trace(D[:3, :3]) > 1 + 2 * np.cos(np.radians(1.0)) and np.linalg.norm(D[:3, 3]) < 1.5
    # copies (SHANK_01/02) may have swapped with their twin: keep the anchors that agree with most
    best = max(anchors, key=lambda n: sum(agree(anchors[n], anchors[m]) for m in anchors), default=None)
    anchors = {n: X for n, X in anchors.items() if best and agree(X, anchors[best])}
    centre = {n: P[:3, 3] for n, P in poses.items()}
    keep = ss.MODIFIED if mf90 else set()
    moved = []
    for name, P in poses.items():
        if name in keep or name not in parts or not anchors:
            continue
        a = min(anchors, key=lambda n: np.linalg.norm(centre[n] - centre[name]))
        if np.linalg.norm(centre[a] - centre[name]) > 250:  # left on the plate (> 400 mm away), not in the assembly
            continue
        placed[name] = (anchors[a] @ P, None, -2.0 if name == "FACE_CAMERA" else -1.0)  # < 0: not fitted
        moved.append(name)
    print(f"3MF assembly: {len(moved)} parts placed through anchors {sorted(anchors)}: {sorted(moved)}")


STRUCTURE = Path.home() / "local_ai/xgoduck_hardware/structure"
SETS = {  # id -> title, print folder, file prefix, MF90 build or the original with 1910s
    "mf90": ("MF90 build (V5 print parts)", "V5_AUDIO_VIDEO_", True),
    "v5": ("V5 original (HD-1910)", "V5_AUDIO_VIDEO_", False),
    "v2": ("V2 original (HD-1910)", "V2_STANDARD_", False),
}
DUCKY = Path.home() / "local_ai/ducky/hardware"
DUCKY_SETS = {}  # id -> print folder of that version
for _d in sorted(DUCKY.glob("Ducky_V2.*"), key=lambda d: int(d.name.rsplit(".", 1)[1])):
    _date = (_d / "CHANGES.md").read_text().splitlines()[0].split("(")[-1].split()[0] if (_d / "CHANGES.md").exists() else ""
    _id = "ducky_" + _d.name.removeprefix("Ducky_").lower().replace(".", "_")
    SETS[_id] = (f"Ducky {_d.name.removeprefix('Ducky_')} ({_date})", "V5_AUDIO_VIDEO_", True)
    DUCKY_SETS[_id] = _d


def version_files(vdir):
    """name -> (count, path) of a Ducky print folder and its electronics/."""
    out = {}
    for p in sorted(vdir.glob("*x_*.stl")) + sorted((vdir / "electronics").glob("*x_*.stl")):
        count, name = p.stem.split("x_", 1)
        out[name] = (int(count), p)
    return out


def label_for(name):
    key = name.removeprefix("2x_").removeprefix("4x_")
    return LABELS.get(key, LABELS.get(key.upper(), key.replace("_", " ")))


_FITS = {}  # (folder, mf90) -> poses: the Ducky versions share one fit


def fit(folder, mf90):
    if (folder, mf90) in _FITS:
        return _FITS[(folder, mf90)]
    T, joints = link_transforms()
    S = shells(T)
    joint_servos = {}
    for name in joints:
        _, _, servo = servo_frame(T, S, joints, name)
        joint_servos[name] = servo
    used_servo_ids = {id(s) for s in joint_servos.values()}
    # everything except the 1910s at the joints (the jaw, for one, has a 1910-like volume)
    sim = [s for s in S if id(s) not in used_servo_ids]
    sim_ext = [obb_extents(s["mesh"]) for s in sim]

    # print part -> best sim part. The sim pieces can be bigger (V2 vs V5 shells, parts fused with
    # their neighbours), so the fit is one-sided: print part onto sim surface.
    files = sorted((STRUCTURE / folder).glob(f"{folder}*.stl"))
    cands = []
    parts = {}
    sim_index = {(s["link"], s["idx"]): j for j, s in enumerate(sim)}
    v5 = folder == "V5_AUDIO_VIDEO_"
    paired = hc.registered() if v5 else {}  # same poses as the MF90 build (head_check.py)
    for f in files:
        name = f.stem.removeprefix(folder)
        if any(k in name for k in ("tire", "TIRE", "ENCLOSURE_FOR_V1P1")):
            continue  # roller skates and the second backpack variant are not mounted
        mesh = trimesh.load(f)
        parts[name] = mesh
        if name in paired:  # paired by hand in head_check.py; V5 and sim may differ a little
            _, M, err, _ = paired[name]
            j = sim_index[hc.PAIRS[name]]
            cands.append((min(err, 0.59), name, j, M) if err < 1.5 else (err, name, j, M))
            continue
        ext = obb_extents(mesh)
        for j, s in enumerate(sim):
            ratio = s["mesh"].area / max(mesh.area, 1e-6)
            if np.all(sim_ext[j] > ext - 4.0) and np.all(sim_ext[j] < ext + 12.0) and 0.6 < ratio < 2.5:
                M, err = register(mesh, s["mesh"])
                cands.append((err, name, j, M))
    cands.sort(key=lambda c: c[0])
    placed, taken = {}, set()
    for err, name, j, M in cands:
        # a sim piece of about the same size takes one print part; a bigger, fused one can take several
        alike = sim[j]["mesh"].area < 1.3 * parts[name].area
        if err < 0.6 and name not in placed and not (alike and j in taken):
            placed[name] = (M, j, err)
            taken.add(j)
    if v5:
        from_3mf(placed, mf90, parts)
        soles = [parts[n].copy().apply_transform(placed[n][0]) for n in ("FOOT_BOTTOM_TPU_01", "FOOT_BOTTOM_TPU_02")
                 if n in placed]
        for name in ("THIGH_LEFT_SHELL", "THIGH_RIGHT_SHELL", "LEFT_FOOT", "RIGHT_FOOT"):
            if name.endswith("_FOOT") or name not in placed:
                M, err, joint = joint_anchored(name, parts[name], T, S, joints, soles)
                print(f"{name}: anchored on {joint}, fit {err:.2f} mm" + (" (foot bottom to sole)" if soles and name.endswith("_FOOT") else ""))
                if err < 2.0:
                    placed[name] = (M, None, err)
    _FITS[(folder, mf90)] = (T, joints, S, joint_servos, sim, taken, parts, placed, paired)
    return _FITS[(folder, mf90)]


def main(set_id="mf90"):
    title, folder, mf90 = SETS[set_id]
    original_cat = "V2 original" if folder.startswith("V2") else "V5 original"
    OUT.mkdir(exist_ok=True)
    T, joints, S, joint_servos, sim, taken, parts, placed, paired = fit(folder, mf90)

    scene = trimesh.Scene()
    info = {}

    def add(node, mesh, category, label, file=None, count=1, extra=None):
        mesh = decimate(mesh)
        mesh.visual = trimesh.visual.TextureVisuals(material=PBRMaterial(
            baseColorFactor=COLORS[category], metallicFactor=0.0, roughnessFactor=0.75))
        mesh.apply_scale(0.001)
        scene.add_geometry(mesh, node_name=node, geom_name=node)
        info[node] = {"label": label, "category": category, "file": file, "count": count, **(extra or {})}

    mf90_files = {k.removeprefix("V5_AUDIO_VIDEO_").removesuffix("_mf90.stl"): v
                  for k, v in mps.PARTS.items() if k.startswith("V5_AUDIO_VIDEO_")} if mf90 else {}
    vdir = DUCKY_SETS.get(set_id)
    vfiles = version_files(vdir) if vdir else {}

    def vmesh(name):
        return trimesh.load(vfiles[name][1])

    def vfile(name):
        return str(vfiles[name][1].relative_to(DUCKY)), vfiles[name][0]

    for name, (M, j, err) in sorted(placed.items()):
        label = label_for(name)
        if vdir:
            if name not in vfiles:
                continue  # replaced in this version (SHANK_01/02 by ANKLE_SHANK, BATTERY by NPF_HOLDER, ...)
            file, count = vfile(name)
            if name in mf90_files:
                add(name, vmesh(name).apply_transform(M), "MF90 replacement", label, file, count,
                    {"original": f"V5_AUDIO_VIDEO_/V5_AUDIO_VIDEO_{name}.stl", **where_from(err)})
            else:
                add(name, vmesh(name).apply_transform(M), "TPU" if "TPU" in name.replace("OUTPUT", "") else original_cat, label, file, count,
                    where_from(err))
            continue
        if name in mf90_files:
            mesh = trimesh.load(b.OUT / f"V5_AUDIO_VIDEO_{name}_mf90.stl").apply_transform(M)
            count, short = mf90_files[name]
            add(name, mesh, "MF90 replacement", label, f"{FERN}/{count}x_{short}.stl", count,
                {"original": f"V5_AUDIO_VIDEO_/V5_AUDIO_VIDEO_{name}.stl", **where_from(err)})
        else:
            category = "TPU" if "TPU" in name.replace("OUTPUT", "") else original_cat
            file = f"{FERN}/1x_{name}.stl" if mf90 else f"{folder}/{folder}{name}.stl"  # the print set has them all
            add(name, parts[name].copy().apply_transform(M), category, label, file, 1, where_from(err))

    for name in ("NPF_HOLDER", "NPF_CONTACT_PLATE", "NPF_CONTACT_COVER", "NPF_TOP_PLATE", "NPF_TOP_COVER", "NPF_BOTTOM_LID",
                 "ELECTRONICS_CASE", "ELECTRONICS_LID"):  # built in this frame
        if name in vfiles:
            file, count = vfile(name)
            add(name, vmesh(name), "Ducky part", label_for(name), file, count, {"source": "Built in place (back_v2.py, npf_holder_v28.py / npf_holder_v213.py, electronics_case_v210.py)"})
    if "ELECTRONICS_LID" in vfiles:  # V2.10 on: the bought electronics in their places (blocks in measured sizes)
        import electronics_case_v210 as ec
        real_cam = int(vdir.name.rsplit(".", 1)[1]) >= 11  # the camera pupil since V2.11 (face_camera.py)
        for cid, clabel, man in ec.components() + [c for c in ec.head_components() if c[0] != "ov3660" or real_cam]:
            add(f"elec_{cid}", b.to_trimesh(man), "Electronics (bought)", clabel)

    # sim parts that no placed print part covers: bearings and the like, shown for context
    shown = trimesh.util.concatenate([decimate(parts[n].copy(), 0.1).apply_transform(M) for n, (M, _, _) in placed.items()])
    for j, s in enumerate(sim):
        if j in taken or s["kind"] == "servo":
            continue
        if "NPF_HOLDER" in vfiles and s["link"] == "trunk_base" and s["mesh"].bounds[1][0] < -35.0:
            continue  # the sim's block behind the old battery case: the holder and the case replace it (V2.8 on)
        pts, _ = trimesh.sample.sample_surface(s["mesh"], 300, seed=0)
        _, dist, _ = shown.nearest.on_surface(pts)
        if (dist < 1.5).mean() > 0.5:
            continue
        kind = "bearing" if s["kind"] == "bearing" else "unassigned"
        add(f"sim_{s['link']}_{s['idx']}", s["mesh"].copy(), "Bearings / other", f"{kind} ({s['link']})")

    # joints: frame + MF90 + disc in place of the 1910, or the 1910 itself
    for name in joints:
        where = joint_label(name)
        if not mf90:
            add(f"servo_{name}", joint_servos[name]["mesh"].copy(), "Servo HD-1910 (bought)",
                f"HD-1910 – {where}", None, 1, {"joint": name})
            continue
        origin, axis, servo = servo_frame(T, S, joints, name)
        c = servo["mesh"].vertices.mean(0) - origin
        u = c - (c @ axis) * axis
        M = b.placement(origin + 3.0 * axis, u / np.linalg.norm(u), -axis)
        kind = ss.LAYOUT.get(name, "open")
        if vdir:
            top, ds = (b.THIGH_SHAFT_TOP, 0.0) if kind == "open" else (b.ANKLE_SHAFT_TOP, b.ANKLE_DISC_S)
            first = lambda *names: next(n for n in names if n in vfiles)
            if kind == "open":
                frame_name, disc_name = ("FRAME_HEAD_ROLL" if name == "head_roll_joint" else "FRAME"), "OUTPUT_DISC"
            elif kind == "pivot":
                frame_name, disc_name = "FRAME_NECK", first("OUTPUT_DISC_NECK", "OUTPUT_DISC_ANKLE_NECK", "OUTPUT_DISC")
            elif "ANKLE_SHANK" in vfiles:  # ankle B (V2.5): shank + frame in one, disc from outside the foot cheek
                frame_name, disc_name, ds = "ANKLE_SHANK", "ANKLE_DISC", ab.CHEEK_OUT
            else:
                frame_name, disc_name = "FRAME_ANKLE", first("OUTPUT_DISC_ANKLE_NECK", "OUTPUT_DISC")
            for node, n, shift, cat, lab in ((f"frame_{name}", frame_name, 0.0, "MF90 new part", f"{label_for(frame_name)} – {where}"),
                                             (f"disc_{name}", disc_name, ds, "MF90 new part", f"{label_for(disc_name)} – {where}")):
                file, count = vfile(n)
                add(node, vmesh(n).apply_translation([0, 0, shift]).apply_transform(M), cat, lab, file, count, {"joint": name})
            add(f"mf90_{name}", b.to_trimesh(b.place(ss.mf90_model(top), M)), "Servo MF90 (bought)", f"MF90 – {where}",
                None, 1, {"joint": name})
            continue
        if kind == "open":
            top, disc_s = b.THIGH_SHAFT_TOP, 0.0
            if name == "head_roll_joint":  # pocket without play in HEAD_SERVO_SUPPORT
                fr, frame_file = b.frame(top, fit=b.HEAD_FIT), "1x_FRAME_HEAD_ROLL.stl"
            else:
                fr, frame_file = b.frame(top), "10x_FRAME.stl"
        else:
            top, disc_s = b.ANKLE_SHAFT_TOP, b.ANKLE_DISC_S
            fr = b.ankle_frame(pivot=kind == "pivot")
            frame_file = "1x_FRAME_NECK.stl" if kind == "pivot" else "2x_FRAME_ANKLE.stl"
        add(f"frame_{name}", b.to_trimesh(b.place(fr, M)), "MF90 new part", f"Servo frame – {where}",
            f"{FERN}/{frame_file}", int(frame_file.split("x_")[0]), {"joint": name})
        add(f"mf90_{name}", b.to_trimesh(b.place(ss.mf90_model(top), M)), "Servo MF90 (bought)", f"MF90 – {where}",
            None, 1, {"joint": name})
        add(f"disc_{name}", b.to_trimesh(b.place(b.output_disc().translate([0, 0, disc_s]), M)), "MF90 new part",
            f"Output disc – {where}", f"{FERN}/14x_OUTPUT_DISC.stl", 14, {"joint": name})
    if vdir:  # beak: the 15th MF90 in a FRAME_HEAD_ROLL, MOUTH_DISC into the jaw (head_build.py)
        Mm = hb.mouth_placement(paired)
        for node, n in (("frame_mouth", "FRAME_HEAD_ROLL"), ("disc_mouth", "MOUTH_DISC")):
            file, count = vfile(n)
            add(node, vmesh(n).apply_transform(Mm), "MF90 new part", f"{label_for(n)} – beak", file, count)
        add("mf90_mouth", b.to_trimesh(b.place(ss.mf90_model(b.THIGH_SHAFT_TOP), Mm)), "Servo MF90 (bought)",
            "MF90 – beak", None, 1)
    for j, s in enumerate(sim):
        if s["kind"] == "servo" and j not in taken and not vdir:
            if mf90:
                add(f"mouth_dummy_{s['link']}_{s['idx']}", s["mesh"].copy(), "MF90 new part",
                    "Beak dummy (printed block, no servo)", f"{FERN}/1x_MOUTH_DUMMY.stl", 1)
            else:
                add(f"servo_mouth_{s['link']}_{s['idx']}", s["mesh"].copy(), "Servo HD-1910 (bought)",
                    "HD-1910 – beak", None, 1)

    glb = OUT / f"{set_id}.glb"
    scene.export(glb)
    used = {v["category"] for v in info.values()}
    (OUT / f"{set_id}.json").write_text(json.dumps({
        "title": title, "colors": {k: list(v[:3]) for k, v in COLORS.items() if k in used},
        "parts": info}, ensure_ascii=False, indent=1))
    unmatched = sorted(set(parts) - set(placed))
    faces = sum(len(g.faces) for g in scene.geometry.values())
    worst = max((e for _, _, e in placed.values() if e >= 0), default=0.0)
    print(f"{set_id}: placed {len(placed)}/{len(parts)} print parts (worst fit {worst:.2f} mm), "
          f"{len(sim) - len(taken)} sim-only parts, {len(joints)} joints; {faces} faces, {glb.stat().st_size / 1e6:.1f} MB")
    print("not placed:", unmatched or "-")


if __name__ == "__main__":
    import sys
    ids = [i for a in sys.argv[1:] or ["mf90"] for i in (sorted(DUCKY_SETS) if a == "ducky" else [a])]
    for set_id in ids:
        main(set_id)
