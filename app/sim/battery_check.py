"""Where should the NP-F550 go? The trained walk (no new training) with the battery as extra trunk mass:
  as trained   - the model as it is
  in the case  - in the XgoDuck BATTERY case on the back (standing, 20.6 mm along x, centre x -22.7 mm)
  behind it    - one case further back, where the old controller lid was (centre x -46.5 mm), electronics in the case
Trunk frame mm, x forward, z up (hardware/generators/electronics_space.py). 64 ducks per command.
Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/battery_check.py [GRAMS]"""
import os
import sys

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(__file__))
import policies  # noqa: E402
from policies import POLICIES, checkpoint, load_one, neutral_commands, stand_reset  # noqa: E402

torch.inference_mode().__enter__()
N = 64
MASS = float(sys.argv[1]) / 1000 if len(sys.argv) > 1 else 0.110  # NP-F550 2900 mAh: about 110 g, weigh it
SIZE = np.array([20.6, 38.6, 70.8]) / 1000  # x, y, z: standing in the case like the 18650 pack
CASE, BEHIND = (-0.0227, 0.0, -0.0306), (-0.0465, 0.0, -0.0306)
OLD_PACK = 0.095  # the trunk's 250 g most likely include the original 2S 18650 pack (printed parts ~50-80 g,
# 2 servos ~40 g -> ~110-150 g left for pack + board), so swap it instead of adding: (mass, place) changes.
# "as trained" is in daily/2026-11-19/battery_check.log (ADD_ONLY=1 runs it again)
PLACES = {"NP-F in the case": [(-OLD_PACK, CASE), (MASS, CASE)],
          "NP-F behind it": [(-OLD_PACK, CASE), (MASS, BEHIND)]}
if os.environ.get("ADD_ONLY"):  # first run of 19.11.: battery on top of the trained mass
    PLACES = {"as trained": [], "in the case": [(MASS, CASE)], "behind it": [(MASS, BEHIND)]}
CMDS = [(0, 0, 0), (0.2, 0, 0), (0.35, 0, 0), (-0.15, 0, 0), (0, 0, 1.0), (0, 0, -1.0), (0.2, 0, 0.6), (0, 0.2, 0)]


def sym(v):  # fullinertia order: xx yy zz xy xz yz
    return np.array([[v[0], v[3], v[4]], [v[3], v[1], v[5]], [v[4], v[5], v[2]]])


def add_battery(spec, changes):
    for mass, at in changes:
        spec = add_mass(spec, mass, at)
    return spec


def add_mass(spec, MASS, at):
    b = spec.body("trunk_base")
    m0, c0, I0 = b.mass, np.array(b.ipos), sym(b.fullinertia)
    c1 = np.array(at)
    I1 = np.diag([(SIZE[1] ** 2 + SIZE[2] ** 2), (SIZE[0] ** 2 + SIZE[2] ** 2), (SIZE[0] ** 2 + SIZE[1] ** 2)]) * MASS / 12
    m = m0 + MASS
    c = (m0 * c0 + MASS * c1) / m
    shift = lambda mass, d: mass * (d @ d * np.eye(3) - np.outer(d, d))  # noqa: E731
    I = I0 + shift(m0, c0 - c) + I1 + shift(MASS, c1 - c)
    b.mass, b.ipos = m, c
    b.fullinertia = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]
    return spec


def run(place, at):
    orig = policies.load_env_cfg

    def patched(task, play=False):
        cfg = orig(task, play=play)
        if at:
            robot = cfg.scene.entities["robot"]
            fn = robot.spec_fn
            robot.spec_fn = lambda: add_battery(fn(), at)
        return cfg

    policies.load_env_cfg = patched
    try:
        env, _ = policies.make_env(device="cuda:1", num_envs=N)
    finally:
        policies.load_env_cfg = orig
    u = env.unwrapped
    r = u.scene["robot"]
    pol = load_one(env, POLICIES["walk"][0], checkpoint(*POLICIES["walk"][1:]), device="cuda:1")
    mm = u.sim.mj_model
    mtot = mm.body_subtreemass[[i for i in range(mm.nbody) if mm.body(i).name.endswith("trunk_base")][0]]
    print(f"--- {place}: duck {mtot * 1000:.0f} g", flush=True)
    for cmd in CMDS:
        stand_reset(env)
        for _ in range(25):
            neutral_commands(env); env.step(pol(env.get_observations()))
        down = torch.zeros(N, dtype=torch.bool, device=u.device)
        v = torch.zeros(N, 3, device=u.device)
        pitch, tq = 0.0, torch.zeros(N, device=u.device)
        n, warm = int(4 / u.step_dt), int(1 / u.step_dt)
        for k in range(n):
            neutral_commands(env, cmd); env.step(pol(env.get_observations()))
            g = r.data.projected_gravity_b
            down |= (g[:, 2] > -0.766) | (r.data.root_link_pos_w[:, 2] < 0.105)
            if k >= warm:
                v[:, :2] += r.data.root_link_lin_vel_b[:, :2]; v[:, 2] += r.data.root_link_ang_vel_b[:, 2]
                pitch += torch.rad2deg(torch.atan2(g[:, 0], -g[:, 2])).mean().item()
                tq += r.data.actuator_force.abs().max(dim=1).values
        k = n - warm
        v /= k
        line = f"cmd {str(cmd):15s} fell {down.float().mean():4.0%}, nose {'down' if pitch > 0 else 'up'} {abs(pitch / k):4.1f} deg, " \
               f"peak servo torque {(tq / k).mean():.3f} Nm"
        if any(cmd):
            axis = 0 if cmd[0] else (1 if cmd[1] else 2)
            q = torch.quantile(v[:, axis] / cmd[axis], torch.tensor([0.1, 0.5, 0.9], device=u.device)).tolist()
            line += f", achieved 10/50/90 % = {q[0]:.2f}/{q[1]:.2f}/{q[2]:.2f}"
        print(line, flush=True)
    env.close()


if __name__ == "__main__":
    for place, at in PLACES.items():
        run(place, at)
