"""How well does the walk policy follow the commands? Body-frame speed and yaw rate over the last 3 of 4 s per command,
in the shared full-sim env and in the walk env it was trained in.  Run from xgoduck_rl."""
import math
import sys
import torch
sys.path.insert(0, __import__("os").path.dirname(__file__))
from policies import BASE_TASK, WALK_TASK, load_policies, make_env, neutral_commands, stand_reset  # noqa: E402
torch.inference_mode().__enter__()
CMDS = [(0.1, 0, 0), (0.2, 0, 0), (0.35, 0, 0), (0, 0, 0.8), (0, 0, 1.5), (0.2, 0, 0.8), (0, 0.12, 0)]
for base in (BASE_TASK, WALK_TASK):
    env, _ = make_env(base_task=base)
    u = env.unwrapped
    r = u.scene["robot"]
    pol = load_policies(env, only=("walk",))["walk"]
    for cmd in CMDS:
        stand_reset(env)
        for _ in range(25):
            neutral_commands(env)
            env.step(pol(env.get_observations()))
        vx = vy = wz = 0.0
        n = int(4 / u.step_dt)
        for k in range(n):
            neutral_commands(env, cmd)
            env.step(pol(env.get_observations()))
            if k >= int(1 / u.step_dt):
                v = r.data.root_link_lin_vel_b[0]
                vx += v[0].item(); vy += v[1].item(); wz += r.data.root_link_ang_vel_b[0, 2].item()
        m = n - int(1 / u.step_dt)
        ob = env.get_observations()["actor"][0] if "actor" in env.get_observations().keys() else env.get_observations()["policy"][0]
        cmd_obs = [round(x, 2) for x in ob[100:103].tolist()]
        g = r.data.projected_gravity_b[0]
        tilt = math.degrees(math.acos(max(-1, min(1, -g[2].item()))))
        print(f"{base.split('-Flat')[0][6:]:9s} cmd vx {cmd[0]:.2f} vy {cmd[1]:.2f} wz {cmd[2]:.1f} -> vx {vx / m:+.2f} vy {vy / m:+.2f} m/s, wz {wz / m:+.2f} rad/s, end tilt {tilt:.0f}, command in obs {cmd_obs}", flush=True)
    env.close()
