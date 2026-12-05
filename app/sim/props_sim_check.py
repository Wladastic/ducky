"""Headless check of the objects in the full sim (22.11.): place a wall in front, walk him into it, save a training
start, and read it back. The test start is deleted again unless --keep.
Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/props_sim_check.py [--device cuda:1]"""
import argparse
import math
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(__file__))
from duck_sim import Brain  # noqa: E402
from policies import load_policies, make_env, stand_reset  # noqa: E402
from mjlab_microduck.tasks import props as P  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--device", default="cuda:1")
ap.add_argument("--keep", action="store_true")
a = ap.parse_args()
torch.inference_mode().__enter__()
env, ranges = make_env(device=a.device, props=True, back="ducky")
pol = load_policies(env, device=a.device)
stand_reset(env)
brain = Brain(env, pol, ranges)
brain.control({"prop": {"object": "Wall", "side": "front", "gap": 0.35}})
brain.control({"prop": {"object": "Shoe", "side": "left", "gap": 0.15}})
obs = env.get_observations()
u = env.unwrapped
for i in range(int(6.0 / u.step_dt)):
    brain.keys, brain.keys_at = {"w": True, "shift": True}, __import__("time").monotonic()
    obs, *_ = env.step(brain(obs))
r = brain.readings.get("face")
face = None if r is None or r[2] is None else r[2]
p = brain.robot.data.root_link_pos_w[0]
g = brain.robot.data.projected_gravity_b[0]
print(f"after 6 s walking at the wall: x {p[0]:.2f} m (wall face at 0.35), mode {brain.mode}, "
      f"tilt {math.degrees(math.acos(max(-1, min(1, -g[2].item())))):.0f} deg, face ToF {face}")
print("props in use:", sorted(P.read_poses(u)))
brain.control({"action": "savestart"})
brain(obs)
starts = P.load_starts("ducky_v210")
newest = sorted(P.STARTS_DIR.glob("start_*.json"))[-1]
print(f"{len(starts)} starts, newest {newest.name}: props {sorted(starts[-1]['props'])}, z {starts[-1]['z'] * 1000:.0f} mm")
if not a.keep:
    newest.unlink()
