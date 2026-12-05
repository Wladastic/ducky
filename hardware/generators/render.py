"""Section views of the MF90 build: thigh base plate and hip-pitch axis, ankle along its axis."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from matplotlib.patches import PathPatch
from matplotlib.path import Path as MPath

import build_mf90 as b


def draw(ax, mesh, origin, normal, cols, color, label=None):
    sec = mesh.section(plane_origin=origin, plane_normal=normal)
    if sec is not None:
        verts, codes = [], []
        for d in sec.discrete:
            p = d[:, cols]
            verts += p.tolist()
            codes += [MPath.MOVETO] + [MPath.LINETO] * (len(p) - 2) + [MPath.CLOSEPOLY]
            ax.plot(p[:, 0], p[:, 1], color=color, lw=0.8)
        ax.add_patch(PathPatch(MPath(verts, codes), facecolor=color, alpha=0.5, lw=0))
    if label:
        ax.plot([], [], color=color, lw=6, alpha=0.6, label=label)


def style(ax, title, xl, yl):
    ax.set_title(title); ax.set_aspect("equal"); ax.grid(lw=0.3); ax.set_xlabel(xl); ax.set_ylabel(yl)


def thigh():
    name = "V5_AUDIO_VIDEO_THIGH_LEFT_SHELL"
    shell, orig = trimesh.load(b.OUT / f"{name}_mf90.stl"), trimesh.load(b.SRC / f"{name}.stl")
    (x, y), u = b.THIGHS[name][0]
    M = b.placement((x, y, b.FRONT_Z), u)
    top = b.THIGH_SHAFT_TOP
    fig, axes = plt.subplots(1, 3, figsize=(17, 6))
    for ax, (title, m) in zip(axes[:2], (("Original, Bodenplatte z = 1", orig), ("MF90-Version, Bodenplatte z = 1", shell))):
        draw(ax, m, [0, 0, 1.0], [0, 0, 1], [0, 1], "#555555")
        style(ax, title, "x [mm]", "y [mm]")
    ax = axes[2]
    for label, man, color in (("Schale (geändert)", None, "#555555"), ("MF90-Rahmen", b.frame(top), "#2a7fd4"),
                              ("MF90 (Datenblatt)", b.mf90_envelope(top), "#d4682a"),
                              ("Abtriebsscheibe", b.output_disc(), "#2aa84a")):
        m = shell if man is None else b.to_trimesh(b.place(man, M))
        draw(ax, m, [x, 0, 0], [1, 0, 0], [1, 2], color, label)
    ax.axhspan(b.FRONT_Z, b.FRONT_Z + 1.0, color="#999999", alpha=0.3, label="Stützplatte (original)")
    style(ax, f"Schnitt durch die Hüft-Nick-Achse (x = {x})", "y [mm]", "z [mm]")
    ax.legend(loc="lower left", fontsize=8)
    fig.tight_layout()
    fig.savefig(b.OUT / "thigh_left_mf90_sections.png", dpi=95)


def ankle():
    name = "V5_AUDIO_VIDEO_LEFT_FOOT"
    orig = trimesh.load(b.SRC / f"{name}.stl")
    side, inner = b.driven_cheek(orig)
    M = b.foot_servo_frame(side, inner)
    plate = b.to_manifold(trimesh.load(b.SRC / f"{b.SHANK}.stl")).transform(b.SHANK_TO_SERVO[:3, :].tolist())
    y0 = b.FOOT_AXIS_YZ[0]
    fig, axes = plt.subplots(1, 2, figsize=(15, 6))
    views = (
        ("Original: HD-1910", [("Fuß", orig, "#555555"), ("Schienbeinplatte", plate, "#8a5ad4"),
                               ("HD-1910", b.rounded_box(b.BODY_U, b.BODY_W, b.BODY_S, b.BODY_CORNER_R), "#d4682a"),
                               ("1910-Scheibe", b.cyl(b.DISC_D, 0, b.DISC_T), "#2aa84a")]),
        ("MF90-Version", [("Fuß (geändert)", trimesh.load(b.OUT / f"{name}_mf90.stl"), "#555555"),
                          ("Schienbeinplatte (0,6 näher am Servo)", b.shank_plate(b.ANKLE_BACK_SHIFT), "#8a5ad4"),
                          ("MF90-Rahmen Knöchel", b.ankle_frame(), "#2a7fd4"),
                          ("MF90 (Datenblatt)", b.mf90_envelope(b.ANKLE_SHAFT_TOP), "#d4682a"),
                          ("Abtriebsscheibe", b.output_disc().translate([0, 0, b.ANKLE_DISC_S]), "#2aa84a")]),
    )
    for ax, (title, parts) in zip(axes, views):
        for label, m, color in parts:
            mesh = m if isinstance(m, trimesh.Trimesh) else b.to_trimesh(b.place(m, M))
            draw(ax, mesh, [0, y0, 0], [0, 1, 0], [0, 2], color, label)
        ax.set_xlim(-35, 45); ax.set_ylim(-2, 50)
        style(ax, f"{title}, Schnitt durch die Knöchelachse (y = {y0})", "x [mm]", "z [mm]")
        ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(b.OUT / "ankle_left_mf90_sections.png", dpi=95)


def cable():
    """Lead route in the frames, sections in the servo frame (u along the case, s along the axis)."""
    fig, axes = plt.subplots(1, 3, figsize=(18, 6))
    open_top, ank = b.THIGH_SHAFT_TOP, b.ANKLE_SHAFT_TOP
    gw = sum(b.GROOVE_W) / 2
    views = (("mf90_frame (offen), Schnitt w = 0", b.frame(open_top), open_top, 0.0),
             ("mf90_frame_ankle, Schnitt w = 0", b.ankle_frame(), ank, 0.0),
             (f"mf90_frame_ankle, Schnitt w = {gw:.1f} (Kabelkanal)", b.ankle_frame(), ank, gw))
    for ax, (title, fr, top, w) in zip(axes, views):
        draw(ax, b.to_trimesh(fr), [0, w, 0], [0, 1, 0], [0, 2], "#2a7fd4", "Rahmen")
        draw(ax, b.to_trimesh(b.mf90_envelope(top)), [0, w, 0], [0, 1, 0], [0, 2], "#d4682a", "MF90")
        lv = b.levels(top)
        u0, cb = b.CASE_U[0], lv["case_bottom"]
        if top == open_top:
            path = [(u0 + 1, cb + 2), (u0 - 1.2, cb + 2), (u0 - 1.2, cb - 6)]
        elif w == 0.0:
            path = [(u0 + 1, cb + 2), (u0 - 1.2, cb + 2), (u0 - 1.2, cb - b.GROOVE_D / 2)]
        else:
            g = cb - b.GROOVE_D / 2
            path = [(u0 + 1, cb + 2), (u0 - 1.2, cb + 2), (u0 - 1.2, g), (b.BODY_U[1] + 4, g)]
        ax.plot(*zip(*path), color="#c01010", lw=2.5, label="Kabel (Austritt an der Wellenseite)")
        ax.axvline(0, color="k", lw=0.5, ls=":")
        ax.set_xlim(-14, 30); ax.set_ylim(cb - 8, top + 3)
        style(ax, title, "u [mm] (0 = Welle)", "s [mm]")
        ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(b.OUT / "cable_route_sections.png", dpi=95)


def hip_roll():
    name = "V5_AUDIO_VIDEO_HIP_YAW_01"
    orig, mod = trimesh.load(b.SRC / f"{name}.stl"), trimesh.load(b.OUT / f"{name}_mf90.stl")
    M = b.hip_bracket_frame()
    fig, axes = plt.subplots(1, 3, figsize=(16, 6))
    for ax, (title, m) in zip(axes[:2], (("Original, Bodenplatte z = 1.5", orig), ("MF90-Version, Bodenplatte z = 1.5", mod))):
        draw(ax, m, [0, 0, 1.5], [0, 0, 1], [0, 1], "#555555")
        style(ax, title, "x [mm]", "y [mm]")
    ax = axes[2]
    for label, man, color in (("Gier-Bügel (geändert)", None, "#555555"), ("MF90-Rahmen", b.frame(b.THIGH_SHAFT_TOP), "#2a7fd4"),
                              ("MF90 (Datenblatt)", b.mf90_envelope(b.THIGH_SHAFT_TOP), "#d4682a"),
                              ("Abtriebsscheibe", b.output_disc(), "#2aa84a")):
        m = mod if man is None else b.to_trimesh(b.place(man, M))
        draw(ax, m, [0, 0, 0], [1, 0, 0], [1, 2], color, label)
    style(ax, "Schnitt durch die Hüft-Roll-Achse (x = 0)", "y [mm]", "z [mm]")
    ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(b.OUT / "hip_roll_mf90_sections.png", dpi=95)




def head():
    import head_build as hb
    parts = hb.registered()
    views = (("BODY_SHELL_LEFT", "neck_pitch", "Hals-Nicken: linke Schale, Lager versetzt"),
             ("HEAD_PIT_", "head_pitch", "Kopf-Nicken: Nick-Bügel"),
             ("HEAD_YAW_", "head_yaw", "Kopf-Gieren: Gier-Bügel"),
             ("HEAD_BOTTOM", "head_roll", "Kopf-Rollen: Kopfboden"))
    fig, axes = plt.subplots(1, 4, figsize=(22, 6))
    for ax, (part, joint, title) in zip(axes, views):
        M = hb.servo_placement(f"{joint}_joint")[0]
        inv = np.linalg.inv(parts[part][1]) @ M  # servo frame -> print coordinates
        orig = trimesh.load(b.SRC / f"V5_AUDIO_VIDEO_{part}.stl").apply_transform(np.linalg.inv(inv))
        mod = trimesh.load(b.OUT / f"V5_AUDIO_VIDEO_{part}_mf90.stl").apply_transform(np.linalg.inv(inv))
        draw(ax, orig, [0, 0, 0], [0, 1, 0], [0, 2], "#bbbbbb", "Original")
        draw(ax, mod, [0, 0, 0], [0, 1, 0], [0, 2], "#555555", "MF90-Version")
        if joint == "neck_pitch":
            fr, env = b.ankle_frame(pivot=True), b.mf90_envelope(b.ANKLE_SHAFT_TOP)
            env += b.output_disc().translate([0, 0, b.ANKLE_DISC_S])
        else:
            fr, env = b.frame(b.THIGH_SHAFT_TOP), b.mf90_envelope(b.THIGH_SHAFT_TOP) + b.output_disc()
        draw(ax, b.to_trimesh(fr), [0, 0, 0], [0, 1, 0], [0, 2], "#2a7fd4", "MF90-Rahmen")
        draw(ax, b.to_trimesh(env), [0, 0, 0], [0, 1, 0], [0, 2], "#d4682a", "MF90 + Scheibe")
        ax.set_xlim(-25, 40); ax.set_ylim(-40, 25)
        style(ax, title, "u [mm]", "s [mm] (Abtrieb oben)")
        ax.legend(loc="lower right", fontsize=7)
    fig.tight_layout()
    fig.savefig(b.OUT / "head_mf90_sections.png", dpi=90)


if __name__ == "__main__":
    thigh()
    ankle()
    if b.CABLE_AT_SHAFT:
        cable()
    hip_roll()
    head()
    print("ok")
