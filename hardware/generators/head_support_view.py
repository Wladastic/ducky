"""HEAD_SERVO_SUPPORT in its print coordinates with what sits in it at q = 0: head roll frame + MF90
(blue/orange) and the mouth dummy (green). 3D views and top sections -> png/head_support_view.png"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

import build_mf90 as b
from head_check import registered, servo_placement
from head_build import mouth_placement
from render import draw, style

parts = registered()
_, M_reg, _, _ = parts["HEAD_SERVO_SUPPORT"]
inv = np.linalg.inv(M_reg)
sup = trimesh.load(b.OUT / "V5_AUDIO_VIDEO_HEAD_SERVO_SUPPORT_mf90.stl")
M_roll = inv @ servo_placement("head_roll_joint")[0]
M_mouth = inv @ mouth_placement(parts)
solids = {
    "Kopf-Servohalter": (sup, "#666666"),
    "Rahmen Kopf-Rollen": (b.to_trimesh(b.place(b.frame(b.THIGH_SHAFT_TOP, fit=b.HEAD_FIT), M_roll)), "#2a7fd4"),
    "MF90 Kopf-Rollen": (b.to_trimesh(b.place(b.mf90_envelope(b.THIGH_SHAFT_TOP), M_roll)), "#d4682a"),
    "Scheibe Kopf-Rollen": (b.to_trimesh(b.place(b.output_disc(), M_roll)), "#e0c040"),
    "Schnabel-Dummy": (b.to_trimesh(b.place(b.mouth_dummy(), M_mouth)), "#2aa84a"),
}
for name, (m, _) in solids.items():
    if name != "Kopf-Servohalter":
        print(f"{name}: x {m.bounds[0, 0]:.1f}..{m.bounds[1, 0]:.1f} y {m.bounds[0, 1]:.1f}..{m.bounds[1, 1]:.1f} "
              f"z {m.bounds[0, 2]:.1f}..{m.bounds[1, 2]:.1f}")


def shade(m, color):
    n = m.face_normals
    light = np.clip(n @ np.array([0.3, -0.4, 0.85]), 0, 1) * 0.6 + 0.4
    rgb = np.array(matplotlib.colors.to_rgb(color))
    return np.clip(rgb[None] * light[:, None], 0, 1)


fig = plt.figure(figsize=(20, 12))
for k, (elev, azim, title) in enumerate(((65, -60, "schräg von oben"), (90, -90, "von oben (+z)"), (-60, -60, "schräg von unten"))):
    ax = fig.add_subplot(2, 3, k + 1, projection="3d")
    for name, (m, color) in solids.items():
        ax.add_collection3d(Poly3DCollection(m.triangles, facecolors=shade(m, color), edgecolor="none",
                                             alpha=0.55 if name == "Kopf-Servohalter" else 1.0))
        ax.plot([], [], color=color, lw=6, label=name)
    ax.set_xlim(-40, 40); ax.set_ylim(-40, 40); ax.set_zlim(-30, 50); ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev, azim); ax.set_title(title); ax.set_xlabel("x"); ax.set_ylabel("y")
    if k == 0:
        ax.legend(loc="upper left", fontsize=8)
for k, z in enumerate((2.0, 9.0, 16.0)):
    ax = fig.add_subplot(2, 3, 4 + k)
    for name, (m, color) in solids.items():
        draw(ax, m, [0, 0, z], [0, 0, 1], [0, 1], color, name if k == 0 else None)
    style(ax, f"Schnitt z = {z} (Druckbett z = 0)", "x [mm]", "y [mm]")
    ax.set_xlim(-40, 40); ax.set_ylim(-35, 35)
    if k == 0:
        ax.legend(loc="lower left", fontsize=8)
fig.tight_layout()
fig.savefig(b.HERE / "png" / "head_support_view.png", dpi=75)

# one picture for the build: oblique view + section through the two side walls of the pocket
fig = plt.figure(figsize=(16, 7.5))
ax = fig.add_subplot(1, 2, 1, projection="3d")
for name, (m, color) in solids.items():
    ax.add_collection3d(Poly3DCollection(m.triangles, facecolors=shade(m, color), edgecolor="none",
                                         alpha=0.55 if name == "Kopf-Servohalter" else 1.0))
    ax.plot([], [], color=color, lw=6, label=name)
ax.set_xlim(-40, 40); ax.set_ylim(-40, 40); ax.set_zlim(-30, 50); ax.set_box_aspect((1, 1, 1))
ax.view_init(65, -60); ax.set_axis_off(); ax.legend(loc="upper left", fontsize=9)
ax.set_title("Kopf-Servohalter, Druckbett unten")
ax = fig.add_subplot(1, 2, 2)
for name, (m, color) in solids.items():
    draw(ax, m, [0, 0, 9.0], [0, 0, 1], [0, 1], color, name)
style(ax, "Schnitt 9 mm über dem Druckbett", "x [mm]", "y [mm]")
ax.set_xlim(-40, 42); ax.set_ylim(-48, 30)
ax.annotate("linke Wand", (-22.5, -27), (-38, -40), arrowprops=dict(arrowstyle="->"), fontsize=10)
ax.annotate("rechte Wand", (10, -27), (16, -40), arrowprops=dict(arrowstyle="->"), fontsize=10)
ax.text(-6, -45, "Lücke 34,0 mm = 1910-Servo ohne Spiel\nFRAME_HEAD_ROLL: 33,2 mm", ha="center", fontsize=10)
ax.text(28, 0, "Schnabel-\nPlatzhalter", ha="center", fontsize=10)
ax.legend(loc="upper left", fontsize=8)
fig.tight_layout()
fig.savefig(b.HERE / "png" / "head_roll_frame_fit.png", dpi=90)
