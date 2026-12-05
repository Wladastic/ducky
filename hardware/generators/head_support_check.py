"""HEAD_SERVO_SUPPORT against the head servos: which servo sits under it, and what of the MF90,
its frame and the 1910 shell overlaps the printed (mf90) support in the sim assembly (q = 0)."""
import numpy as np
import trimesh

import build_mf90 as b
from head_check import registered, servo_placement, S
from head_build import mouth_placement

parts = registered()
sup, M_reg, err, link = parts["HEAD_SERVO_SUPPORT"]
print(f"HEAD_SERVO_SUPPORT -> {link}: median fit {err:.2f} mm, extents {np.round(sup.extents, 1)}")
mf = trimesh.load(b.OUT / "V5_AUDIO_VIDEO_HEAD_SERVO_SUPPORT_mf90.stl").apply_transform(M_reg)
mf_m = b.to_manifold(mf)
orig_m = b.to_manifold(sup)

places = {n: servo_placement(f"{n}_joint") for n in ("neck_pitch", "head_pitch", "head_yaw", "head_roll")}
places["mouth"] = (mouth_placement(parts), next(s for s in S if s["link"] == "head_roll" and s["idx"] == 0))
frame = b.frame(b.THIGH_SHAFT_TOP)
env = b.mf90_envelope(b.THIGH_SHAFT_TOP, b.CLEAR)
for name, (M, shell) in places.items():
    d = trimesh.proximity.signed_distance(sup, shell["mesh"].vertices)
    fr, en = b.place(frame, M), b.place(env, M)
    sh = b.to_manifold(shell["mesh"])
    print(f"{name:10s} 1910 shell gap to support {-d.max():6.2f} mm | overlap with mf90 support: "
          f"1910 {(sh ^ mf_m).volume():6.1f}  frame {(fr ^ mf_m).volume():6.1f}  MF90 {(en ^ mf_m).volume():6.1f} mm3 "
          f"| with original support: frame {(fr ^ orig_m).volume():6.1f}  MF90 {(en ^ orig_m).volume():6.1f}")


def where(m, M):
    """Bounding box of a sim-space solid in servo (u, w, s) coordinates."""
    if m.volume() < 0.05:
        return "-"
    v = b.to_trimesh(m).apply_transform(np.linalg.inv(M)).vertices
    return " ".join(f"{k} {v[:, i].min():.1f}..{v[:, i].max():.1f}" for i, k in enumerate("uws"))


for name in ("head_roll", "mouth"):
    M, shell = places[name]
    sh = b.to_manifold(shell["mesh"])
    print(f"{name}: frame∩support at {where(b.place(frame, M) ^ mf_m, M)}")
    print(f"{name}: MF90∩support  at {where(b.place(env, M) ^ mf_m, M)}")
    print(f"{name}: 1910∩support  at {where(sh ^ mf_m, M)}")
    v = trimesh.transform_points(shell["mesh"].vertices, np.linalg.inv(M))
    print(f"{name}: 1910 shell extent " + " ".join(f"{k} {v[:, i].min():.1f}..{v[:, i].max():.1f}" for i, k in enumerate("uws")))

# Section views in each servo's (u, w, s) frame: support (grey), 1910 shell (outline), frame (blue), MF90 (orange)
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from render import draw, style

fig, axes = plt.subplots(2, 3, figsize=(18, 11))
for row, name in enumerate(("head_roll", "mouth")):
    M, shell = places[name]
    inv = np.linalg.inv(M)
    loc = {"Halter (MF90-Version)": (mf.copy().apply_transform(inv), "#555555"),
           "1910 (Sim)": (shell["mesh"].copy().apply_transform(inv), "#2aa84a"),
           "Rahmen / Dummy": (b.to_trimesh(frame), "#2a7fd4"),
           "MF90": (b.to_trimesh(env), "#d4682a")}
    for ax, (title, origin, normal, cols) in zip(axes[row], (
            ("Schnitt w = -8 (Seite)", [0, -8.0, 0], [0, 1, 0], [0, 2]),
            ("Schnitt w = 0 (Mitte)", [0, 0.0, 0], [0, 1, 0], [0, 2]),
            ("Schnitt s = -8 (quer)", [0, 0, -8.0], [0, 0, 1], [0, 1]))):
        for label, (m, color) in loc.items():
            draw(ax, m, origin, normal, cols, color, label)
        style(ax, f"{name}: {title}", "uws"[cols[0]] + " [mm]", "uws"[cols[1]] + " [mm]")
        ax.set_xlim(-40, 50); ax.set_ylim(-40, 25)
    axes[row][0].legend(loc="lower left", fontsize=8)
fig.tight_layout()
fig.savefig(b.HERE / "png" / "head_support_check.png", dpi=80)

# Play of the HEAD_FIT parts (head roll frame, mouth dummy) against every registered head part
others = []
for pname, (mesh, M_r, _, _) in parts.items():
    f = b.OUT / f"V5_AUDIO_VIDEO_{pname}_mf90.stl"
    others.append(trimesh.load(f).apply_transform(M_r) if f.exists() else mesh)
world = trimesh.util.concatenate(others)
world_m = b.to_manifold(world)
fit_parts = {"head_roll": b.frame(b.THIGH_SHAFT_TOP, fit=b.HEAD_FIT), "mouth": b.mouth_dummy()}
placed = {n: b.place(m, places[n][0]) for n, m in fit_parts.items()}
print(f"head roll frame vs mouth dummy: {(placed['head_roll'] ^ placed['mouth']).volume():.2f} mm3")
half = {"+u": b.BODY_U[1] - b.HEAD_FIT, "-u": -b.BODY_U[0] - b.HEAD_FIT, "+w": b.BODY_W[1] - b.HEAD_FIT, "-w": -b.BODY_W[0] - b.HEAD_FIT}
for name, man in placed.items():
    M = places[name][0]
    gaps = {k: np.inf for k in half}
    for u0 in (0.0, 7.5, 15.0):
        for w0 in (-5.0, 0.0, 5.0):
            for s in (-2.0, -5.0, -9.0, -15.0, -21.0):
                start = (M @ np.array([u0, w0, s, 1.0]))[:3]
                for d, lab in (((1, 0, 0), "+u"), ((-1, 0, 0), "-u"), ((0, 1, 0), "+w"), ((0, -1, 0), "-w")):
                    locs, _, _ = world.ray.intersects_location([start], [M[:3, :3] @ np.array(d, float)])
                    if len(locs):
                        along = {"+u": u0, "-u": -u0, "+w": w0, "-w": -w0}[lab]
                        gaps[lab] = min(gaps[lab], np.linalg.norm(locs - start, axis=1).min() + along - half[lab])
    print(f"{name} with HEAD_FIT {b.HEAD_FIT}: overlap with head parts {(man ^ world_m).volume():.2f} mm3, "
          "min gap " + ", ".join(f"{k} {v:+.2f}" for k, v in gaps.items()))
    for (pname, (mesh, M_r, _, _)), o in zip(parts.items(), others):
        ov = man ^ b.to_manifold(o)
        if ov.volume() > 0.05:
            print(f"   {name} vs {pname}: {ov.volume():.2f} mm3 at {where(ov, M)}")
