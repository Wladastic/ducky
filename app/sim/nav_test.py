"""Room-to-room test of click-to-go in the apartment, without the viewer: a fresh map (first visit), goals in
every room one after the other (or the rooms named on the command line), 120 s each. Per goal: arrived or not, time, seconds neither walking nor turning on the way,
closest distance to a wall/furniture (from the final map) along the driven track.
His map memory is not touched (this test keeps its own: sim/memory/nav_test_map.npz).
NAV_DIR=<dir> runs the test with another nav.py (e.g. an older one) from that directory.
Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/nav_test.py"""
import math
import os
import sys

import numpy as np
import torch
from scipy.ndimage import distance_transform_edt

sys.path.insert(0, os.path.dirname(__file__))
if os.environ.get("NAV_DIR"):
    sys.path.insert(0, os.environ["NAV_DIR"])  # compare with another nav.py
from duck_sim import Brain  # noqa: E402
from nav import RES, Map, Navigator  # noqa: E402
from policies import load_policies, make_env, stand_reset  # noqa: E402

SPAWN_LOCAL = (0.8, 3.6)  # apartment_terrain origin
GOALS = {  # flat coordinates (x right, y up), clear of the furniture
    "living room": (1.0, 1.6), "study": (7.3, 1.8), "kitchen": (8.8, 4.8), "bath": (5.0, 5.7), "bedroom": (2.4, 5.5),
}

torch.inference_mode().__enter__()
env, ranges = make_env(device="cuda:1", world="apartment")
env.world_name = "nav_test"
pol = load_policies(env, device="cuda:1")
stand_reset(env)
brain = Brain(env, pol, ranges)
p0 = brain.robot.data.root_link_pos_w[0].cpu().numpy()
brain.map = Map(p0[0] - 6.0, p0[1] - 6.0, p0[0] + 10.0, p0[1] + 6.0)  # fresh, not his memory
brain.nav = Navigator(brain.map)
dt = env.unwrapped.step_dt
to_world = lambda x, y: (p0[0] + x - SPAWN_LOCAL[0], p0[1] + y - SPAWN_LOCAL[1])  # noqa: E731

LIMIT = 120.0  # s per goal: 5-8 m at 0.2 m/s plus turns
pick = sys.argv[1:] or list(GOALS)
obs = env.get_observations()
total_still = 0.0
for name in pick:
    lx, ly = GOALS[name]
    gx, gy = to_world(lx, ly)
    brain.go_to(gx, gy)
    track, still, still_run, t, fell = [], 0.0, 0.0, 0.0, 0
    why = {}  # time per navigator reason while he neither walks nor turns
    prev_mode = brain.mode
    while t < LIMIT:
        env.step(brain(obs))
        obs = env.get_observations()
        t += dt
        p = brain.robot.data.root_link_pos_w[0]
        v = brain.robot.data.root_link_lin_vel_b[0, :2].norm().item()
        w = abs(brain.robot.data.root_link_ang_vel_b[0, 2].item())
        track.append((p[0].item(), p[1].item()))
        still_run = still_run + dt if v < 0.03 and w < 0.2 and brain.nav.state != "idle" else 0.0  # neither walks nor turns
        if still_run > 0.5:
            still += dt
            r = brain.nav.reason if brain.mode == "walk" else brain.mode
            why[r] = why.get(r, 0.0) + dt
        fell += brain.mode == "standup" and prev_mode != "standup"
        prev_mode = brain.mode
        if brain.nav.state == "idle" and t > 1.0:
            break
    d = distance_transform_edt(~brain.map.occupied()) * RES
    cells = [brain.map.cell(x, y) for x, y in track]
    clear = min(d[c] for c in cells if brain.map.inside(*c))
    ok = math.hypot(track[-1][0] - gx, track[-1][1] - gy) < 0.25
    total_still += still
    print(f"{name:12s} {'arrived' if ok else 'NOT there':9s} in {t:5.1f} s, standing still {still:4.1f} s, "
          f"closest to an obstacle {clear * 100:3.0f} cm, falls {fell}, nav: {brain.nav.message}", flush=True)
    if why:
        print("    standing still because: " + ", ".join(f"{k} {v:.1f} s" for k, v in sorted(why.items(), key=lambda kv: -kv[1])), flush=True)
    brain.nav.message = ""
print(f"total standing still: {total_still:.1f} s", flush=True)
