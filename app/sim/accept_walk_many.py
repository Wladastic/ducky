"""Acceptance of a walk checkpoint in the full-sim env with 64 ducks per command (the domain randomisation differs per duck):
median and spread of the achieved / commanded speed.  uv run python accept_walk_many.py TASK CKPT"""
import sys
import torch
sys.path.insert(0, __import__("os").path.dirname(__file__))
from policies import LOGS, load_one, make_env, neutral_commands, stand_reset  # noqa: E402
torch.inference_mode().__enter__()
N = 64
task, ckpt = sys.argv[1], LOGS / sys.argv[2]
env, _ = make_env(device="cuda:1", num_envs=N)
u = env.unwrapped
r = u.scene["robot"]
pol = load_one(env, task, ckpt, device="cuda:1")
for cmd in [(0.2, 0, 0), (0.35, 0, 0), (-0.15, 0, 0), (0, 0, 0.6), (0, 0, 1.0), (0, 0, -1.0), (0.2, 0, 0.6), (0, 0.2, 0), (0, -0.2, 0)]:
    stand_reset(env)
    for _ in range(25):
        neutral_commands(env); env.step(pol(env.get_observations()))
    v = torch.zeros(N, 3, device=u.device)
    n = int(4 / u.step_dt)
    for k in range(n):
        neutral_commands(env, cmd); env.step(pol(env.get_observations()))
        if k >= int(1 / u.step_dt):
            v[:, :2] += r.data.root_link_lin_vel_b[:, :2]; v[:, 2] += r.data.root_link_ang_vel_b[:, 2]
    v /= n - int(1 / u.step_dt)
    axis = 0 if cmd[0] else (1 if cmd[1] else 2)
    ratio = v[:, axis] / cmd[axis]
    q = torch.quantile(ratio, torch.tensor([0.1, 0.5, 0.9], device=ratio.device)).tolist()
    side = f", yaw drift {v[:, 2].mean():+.2f} rad/s" if axis != 2 else ""
    print(f"cmd {cmd} -> achieved/commanded 10/50/90 % = {q[0]:.2f} / {q[1]:.2f} / {q[2]:.2f}, below 0.3: {(ratio < 0.3).float().mean():.0%}{side}", flush=True)
