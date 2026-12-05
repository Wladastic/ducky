"""Acceptance test of a walk checkpoint in the shared full-sim env (the one driven in Duck Menu): per command 4 s,
mean body-frame speed and yaw rate over the last 3 s.  uv run python accept_walk.py TASK CKPT [world]"""
import math
import sys
import torch
sys.path.insert(0, __import__("os").path.dirname(__file__))
from policies import LOGS, load_one, make_env, neutral_commands, stand_reset  # noqa: E402
torch.inference_mode().__enter__()
task, ckpt = sys.argv[1], LOGS / sys.argv[2]
env, _ = make_env(device="cuda:1", world=sys.argv[3] if len(sys.argv) > 3 else "flat")
u = env.unwrapped
r = u.scene["robot"]
pol = load_one(env, task, ckpt, device="cuda:1")
falls = 0
for cmd in [(0.1, 0, 0), (0.2, 0, 0), (0.35, 0, 0), (-0.15, 0, 0), (0, 0, 0.4), (0, 0, 0.8), (0, 0, -0.8), (0, 0, 1.2), (0.2, 0, 0.5), (0, 0.1, 0), (0, 0.2, 0), (0, -0.2, 0), (0, 0, 0)]:
    stand_reset(env)
    for _ in range(25):
        neutral_commands(env); env.step(pol(env.get_observations()))
    vx = vy = wz = 0.0
    n = int(4 / u.step_dt)
    max_tilt = 0.0
    for k in range(n):
        neutral_commands(env, cmd); env.step(pol(env.get_observations()))
        g = r.data.projected_gravity_b[0]
        max_tilt = max(max_tilt, math.degrees(math.acos(max(-1, min(1, -g[2].item())))))
        if k >= int(1 / u.step_dt):
            v = r.data.root_link_lin_vel_b[0]; vx += v[0].item(); vy += v[1].item(); wz += r.data.root_link_ang_vel_b[0, 2].item()
    m = n - int(1 / u.step_dt)
    falls += max_tilt > 50
    print(f"cmd vx {cmd[0]:+.2f} vy {cmd[1]:+.2f} wz {cmd[2]:+.1f} -> vx {vx / m:+.2f} vy {vy / m:+.2f} wz {wz / m:+.2f}, max tilt {max_tilt:.0f}", flush=True)
print("falls:", falls)
