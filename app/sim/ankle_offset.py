"""Ankle body height above the floor when he stands in HOME (22.11.), for the feet-based height reference in props.py.
Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/ankle_offset.py"""
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(__file__))
from policies import load_policies, make_env, stand_reset  # noqa: E402

torch.inference_mode().__enter__()
env, _ = make_env(device="cuda:1", back="ducky")
pol = load_policies(env, device="cuda:1", only=("walk",))
stand_reset(env)
robot = env.unwrapped.scene["robot"]
ank = [i for i, n in enumerate(robot.body_names) if n.split("/")[-1] in ("ankle_left", "ankle_right")]
obs = env.get_observations()
zs = []
for i in range(150):
    obs, *_ = env.step(pol["walk"](obs))
    if i > 50:
        zs.append((robot.data.body_link_pos_w[0, ank, 2].min().item(), robot.data.root_link_pos_w[0, 2].item()))
a = sum(z[0] for z in zs) / len(zs)
t = sum(z[1] for z in zs) / len(zs)
print(f"standing: lowest ankle {a * 1000:.1f} mm, trunk {t * 1000:.1f} mm above the floor")
