"""Does he get up beside walls? 512 ducks dropped in random poses in the StandUp-Walls terrain (25 % free floor, wall,
corner, furniture 17-50 cm away, xgoduck_rl/tasks/wall_terrain.py), 8 s each, 2 rounds; counted as up when the trunk is
level (tilt < 25 deg) and at standing height at the end. Old (flat) StandUp vs the one trained beside walls.
Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/standup_walls_check.py"""
import os
import sys

import torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg

sys.path.insert(0, os.path.dirname(__file__))
from policies import LOGS, checkpoint, load_one  # noqa: E402

TASK = "Mjlab-StandUp-Walls-XgoDuck-MiuzeiMF90-M6-NoFeedback"
N, ROUNDS = 512, 2
CKPTS = {"flat StandUp (Duck Menu now)": checkpoint("xgoduck_standup_miuzei_mf90_m6_nofeedback"),
         "StandUp beside walls": checkpoint("xgoduck_standup_mf90_walls_nofeedback")}

torch.inference_mode().__enter__()
cfg = load_env_cfg(TASK, play=True)
cfg.scene.num_envs = N
cfg.terminations = {k: v for k, v in cfg.terminations.items() if k in ("time_out", "nan_state")}
env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device="cuda:0"), clip_actions=load_rl_cfg(TASK).clip_actions)
u = env.unwrapped
r = u.scene["robot"]
steps = int(cfg.episode_length_s / u.step_dt) - 2
for name, ckpt in CKPTS.items():
    pol = load_one(env, TASK, ckpt, device="cuda:0")
    up = 0
    for _ in range(ROUNDS):
        env.reset()
        obs = env.get_observations()
        for _ in range(steps):
            obs = env.step(pol(obs))[0]
        g = r.data.projected_gravity_b
        up += ((g[:, 2] < -0.906) & (r.data.root_link_pos_w[:, 2] - u.scene.env_origins[:, 2] > 0.09)).sum().item()
    print(f"{name:30s} up after 8 s: {up / (N * ROUNDS):5.1%}   ({ckpt.relative_to(LOGS)})", flush=True)
