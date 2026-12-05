"""10-second smoke run of every policy in the shared full-collision env, each from its natural start.
Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/smoke_all.py"""
import sys

import numpy as np
import torch

sys.path.insert(0, __import__("os").path.dirname(__file__))
from policies import load_policies, make_env, neutral_commands, stand_reset  # noqa: E402

torch.inference_mode().__enter__()
env, walk_ranges = make_env()
u = env.unwrapped
robot = u.scene["robot"]
pol = load_policies(env)
print("walk ranges", walk_ranges)


def state():
    g = robot.data.projected_gravity_b[0]
    tilt = float(torch.rad2deg(torch.acos(torch.clamp(-g[2], -1, 1))))
    p = robot.data.root_link_pos_w[0].cpu().numpy()
    return tilt, p


def run(pid, seconds, twist=(0.0, 0.0, 0.0)):
    max_tilt, pitch_turn, prev = 0.0, 0.0, None
    for _ in range(int(seconds / u.step_dt)):
        neutral_commands(env, twist)
        env.step(pol[pid](env.get_observations()))
        tilt, p = state()
        max_tilt = max(max_tilt, tilt)
        w = robot.data.root_link_ang_vel_b[0, 1].item()
        pitch_turn += w * u.step_dt
    return max_tilt, np.degrees(pitch_turn)


def reset():
    stand_reset(env)
    for _ in range(50):  # 1 s standing on the walk policy
        neutral_commands(env)
        env.step(pol["walk"](env.get_observations()))
    tilt, p = state()
    print(f"   (after reset: tilt {tilt:.1f}, z {p[2] * 1000:.0f} mm)")


def report(label, max_tilt, extra=""):
    tilt, p = state()
    print(f"{label:32s} end tilt {tilt:5.1f} deg, z {p[2] * 1000:5.0f} mm, max tilt {max_tilt:5.1f}{extra}", flush=True)


reset()
_, p0 = state()
mt, _ = run("walk", 5, (0.2, 0, 0))
_, p1 = state()
report("walk 0.2 m/s 5 s", mt, f", moved {np.linalg.norm((p1 - p0)[:2]):.2f} m")
reset()
_, p0 = state()
mt, _ = run("sneak", 5, (0.1, 0, 0))
_, p1 = state()
report("sneak 0.1 m/s 5 s", mt, f", moved {np.linalg.norm((p1 - p0)[:2]):.2f} m")
reset()
mt, _ = run("sitstand", 5, (1.0, 0, 0))
report("sitstand: sit 5 s", mt)
mt, _ = run("sitstand", 5, (0.0, 0, 0))
report("sitstand: stand 5 s", mt)
reset()
mt, _ = run("dance", 8)
report("dance 8 s", mt)
reset()
mt, turn = run("roulade", 6)
report("roulade 6 s", mt, f", pitched {turn:.0f} deg")
reset()
mt, _ = run("ballkick", 4)
report("ballkick 4 s (no ball)", mt)
for label, quat in (("on its back", (0.7071, 0.0, -0.7071, 0.0)), ("on its belly", (0.7071, 0.0, 0.7071, 0.0)),
                    ("on its side", (0.7071, 0.7071, 0.0, 0.0))):
    reset()
    st = robot.data.root_link_pose_w.clone() if hasattr(robot.data, "root_link_pose_w") else None
    pose = torch.zeros(1, 7, device=u.device)
    pose[0, :3] = robot.data.root_link_pos_w[0]
    pose[0, 2] = 0.06
    pose[0, 3:] = torch.tensor(quat, device=u.device)
    robot.write_root_link_pose_to_sim(pose)
    for _ in range(50):  # let it drop and settle, motors holding the home pose
        neutral_commands(env)
        env.step(torch.zeros(1, 14, device=u.device))
    tilt0, _ = state()
    mt, _ = run("standup", 8)
    report(f"standup {label} (start tilt {tilt0:.0f})", mt)
