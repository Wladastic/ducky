"""Does the M6 walk teacher (joint feedback) turn? Same commands as tracking.py, in its own env."""
import math
import sys
from dataclasses import asdict
import torch
from mjlab.tasks.registry import load_rl_cfg, load_runner_cls
sys.path.insert(0, __import__("os").path.dirname(__file__))
from policies import LOGS, make_env, neutral_commands, stand_reset  # noqa: E402
torch.inference_mode().__enter__()
import sys as _s
TASK = _s.argv[1] if len(_s.argv) > 1 else "Mjlab-Velocity-Flat-XgoDuck-MiuzeiMF90-M6"
CKPT = LOGS / (_s.argv[2] if len(_s.argv) > 2 else "xgoduck_velocity_miuzei_mf90_m6/2026-11-13_19-03-33_miuzei_mf90_m6/model_2999.pt")
env, _ = make_env(base_task=TASK)
u = env.unwrapped
r = u.scene["robot"]
runner = load_runner_cls(TASK)(env, asdict(load_rl_cfg(TASK)), device="cuda:0")
runner.load(str(CKPT), load_cfg={"actor": True}, strict=True, map_location="cuda:0")
pol = runner.get_inference_policy(device="cuda:0")
for cmd in [(0.1, 0, 0), (0.2, 0, 0), (0.35, 0, 0), (-0.15, 0, 0), (0, 0, 0.8), (0, 0, -0.8), (0, 0, 1.5), (0.2, 0, 0.8), (0, 0.12, 0), (0, 0, 0)]:
    stand_reset(env)
    for _ in range(25):
        neutral_commands(env); env.step(pol(env.get_observations()))
    vx = vy = wz = 0.0
    n = int(4 / u.step_dt)
    for k in range(n):
        neutral_commands(env, cmd); env.step(pol(env.get_observations()))
        if k >= int(1 / u.step_dt):
            v = r.data.root_link_lin_vel_b[0]; vx += v[0].item(); vy += v[1].item(); wz += r.data.root_link_ang_vel_b[0, 2].item()
    m = n - int(1 / u.step_dt)
    print(f"teacher cmd vx {cmd[0]:.2f} vy {cmd[1]:.2f} wz {cmd[2]:.1f} -> vx {vx / m:+.2f} vy {vy / m:+.2f} m/s, wz {wz / m:+.2f} rad/s", flush=True)
