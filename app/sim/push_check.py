"""Does the trained walk policy (Duck Menu's current one, standing = walk with command 0) hold against shoves and
weights we did not plan for? Ducky V2.7/2.8 back, then extra loads (no training, the policy does not know the load):
  nominal | +120 g middle of the case | +120 g back end of the case, high | +30 g at the beak tip | +120 g case + 30 g beak
Per load, 64 ducks: stand 2 s (lean read out), then a shove (sudden velocity change, as the training pushes, which went
up to 0.3 m/s) forward / backward / left / right, 16 ducks each, then 3 s: falls. Also shoved while walking 0.2 m/s.
Side view of the standing duck per load: daily/2026-11-20/stress_side.png
Run from xgoduck_rl:  MUJOCO_GL=egl uv run python ~/local_ai/ducky/app/sim/push_check.py"""
import math
import os
import sys

import mujoco
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(__file__))
import policies  # noqa: E402
from policies import POLICIES, checkpoint, load_one, neutral_commands, stand_reset  # noqa: E402
from stress_check import DEV, WEIGHED, add_mass  # noqa: E402

OUT = os.path.expanduser(os.environ.get("OUT", "~/local_ai/daily/2026-11-20"))
N = 64
SHOVES = (0.2, 0.3, 0.45)  # m/s
CASE_MID = (-0.058, 0.0, -0.030)  # trunk_base frame, x forward
CASE_BACK_HIGH = (-0.075, 0.0, 0.0)
LOADS = [
    ("nominal", []),
    ("+120 g case middle", [("trunk_base", 0.120, CASE_MID)]),
    ("+120 g case back end, high", [("trunk_base", 0.120, CASE_BACK_HIGH)]),
    ("+30 g beak tip", [("jaw_soft", 0.030, "mouth_tip")]),
    ("+120 g case + 30 g beak", [("trunk_base", 0.120, CASE_MID), ("jaw_soft", 0.030, "mouth_tip")]),
]


def make(loads):
    orig = policies.load_env_cfg

    def patched(task, play=False):
        cfg = orig(task, play=play)
        robot = cfg.scene.entities["robot"]
        fn = robot.spec_fn

        def spec_fn():
            from mjlab_microduck.robot.xgoduck_constants import with_back_v2, with_ducky_v28_mass
            spec = with_ducky_v28_mass(with_back_v2(fn(), add_mass=False)) if WEIGHED else with_back_v2(fn())
            for body, mass, at in loads:
                at = spec.site(at).pos if isinstance(at, str) else at
                spec = add_mass(spec, body, mass, at)
            return spec
        robot.spec_fn = spec_fn
        return cfg
    policies.load_env_cfg = patched
    try:
        return policies.make_env(device=DEV, num_envs=N)[0]
    finally:
        policies.load_env_cfg = orig


def run(env, pol, steps, cmd, down):
    u, r = env.unwrapped, env.unwrapped.scene["robot"]
    for _ in range(steps):
        neutral_commands(env, cmd)
        env.step(pol(env.get_observations()))
        g = r.data.projected_gravity_b
        down |= (g[:, 2] > -0.766) | (r.data.root_link_pos_w[:, 2] < 0.105)


def shove(env, speed):
    r = env.unwrapped.scene["robot"]
    dirs = torch.tensor([(1, 0), (-1, 0), (0, 1), (0, -1)], dtype=torch.float32, device=r.data.root_link_pos_w.device)
    v = r.data.root_link_vel_w.clone()
    v[:, :2] += dirs.repeat_interleave(N // 4, 0) * speed  # world x = duck forward after stand_reset (yaw 0)
    r.write_root_link_velocity_to_sim(v)


def side_view(env, loads, ok):
    """A standing duck (first one that did not fall), the back case shown, a red dot per extra load."""
    u = env.unwrapped
    m = u.sim.mj_model
    i = int(torch.nonzero(ok)[0]) if ok.any() else 0
    d = mujoco.MjData(m)
    d.qpos[:] = u.sim.data.qpos[i].cpu().numpy()
    d.qpos[:2] -= u.scene.env_origins[i, :2].cpu().numpy()
    mujoco.mj_forward(m, d)
    case = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "back_case_collision")
    if case >= 0:
        m.geom_group[case] = 0
        m.geom_rgba[case] = (0.35, 0.55, 0.85, 0.5)
    m.vis.global_.offwidth, m.vis.global_.offheight = 640, 520
    rend = mujoco.Renderer(m, 520, 640)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = d.qpos[:3] + np.array([0, 0, -0.03])
    cam.distance, cam.azimuth, cam.elevation = 0.55, 90, -5  # from the duck's left side, head to the right
    rend.update_scene(d, cam)
    for body, _, at in loads:
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, body)
        local = m.site_pos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, at)] if isinstance(at, str) else np.array(at)
        pos = d.xpos[b] + d.xmat[b].reshape(3, 3) @ local
        sc = rend.scene
        if sc.ngeom < sc.maxgeom:
            mujoco.mjv_initGeom(sc.geoms[sc.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.008, 0, 0]), pos,
                                np.eye(3).flatten(), np.array([0.9, 0.1, 0.1, 1.0], dtype=np.float32))
            sc.ngeom += 1
    img = rend.render()
    rend.close()
    return img


def main():
    torch.inference_mode().__enter__()
    pics = []
    for name, loads in LOADS:
        env = make(loads)
        u, r = env.unwrapped, env.unwrapped.scene["robot"]
        pol = load_one(env, POLICIES["walk"][0], checkpoint(*POLICIES["walk"][1:]), device=DEV)
        print(f"--- {name}", flush=True)
        stand_reset(env)
        down = torch.zeros(N, dtype=torch.bool, device=u.device)
        run(env, pol, int(2 / u.step_dt), (0, 0, 0), down)
        g = r.data.projected_gravity_b[~down]
        lean = torch.rad2deg(torch.atan2(g[:, 0], -g[:, 2])).median().item() if len(g) else math.nan  # + = nose down
        print(f"   standing: fell {down.float().mean():.0%}, lean {lean:+.1f} deg (+ = forward)", flush=True)
        pics.append((name, side_view(env, loads, ~down)))
        if os.environ.get("SIDE_ONLY"):
            env.close()
            continue
        for cmd, label in (((0, 0, 0), "standing"), ((0.2, 0, 0), "walking 0.2")):
            row = []
            for speed in SHOVES:
                stand_reset(env)
                down = torch.zeros(N, dtype=torch.bool, device=u.device)
                run(env, pol, int(1 / u.step_dt), cmd, down)
                pre = down.clone()
                shove(env, speed)
                run(env, pol, int(3 / u.step_dt), cmd, down)
                fell = (down & ~pre).view(4, N // 4).float().mean(1) * 100
                row.append(f"{speed:.2f} m/s: {fell.mean():3.0f}% (fwd {fell[0]:.0f} back {fell[1]:.0f} "
                           f"left {fell[2]:.0f} right {fell[3]:.0f})")
            print(f"   shove while {label}: " + " | ".join(row), flush=True)
        env.close()
    import imageio.v3 as iio
    from PIL import Image, ImageDraw
    tiles = []
    for name, img in pics:
        im = Image.fromarray(img)
        ImageDraw.Draw(im).text((10, 10), name, fill=(255, 255, 255))
        tiles.append(np.asarray(im))
    iio.imwrite(os.path.join(OUT, "stress_side.png"), np.hstack(tiles))
    print("side views ->", os.path.join(OUT, "stress_side.png"), flush=True)


if __name__ == "__main__":
    main()
