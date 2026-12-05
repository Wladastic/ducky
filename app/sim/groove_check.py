"""Walk + groove (19.11., xgoduck_rl tasks/xgoduck_groove.py) against the turning walk it was fine-tuned from.
64 ducks per case, 6 s each, flat floor:
  - plain walking (no music): falls, achieved speed (median of command)
  - grooving at 110 BPM (head x 0.8, body x 0.7 of the Dance moves, as the trunk firmware sends them) while standing,
    walking and turning: falls, achieved speed, and how well he follows the beat: correlation of the trunk height
    (minus its 1 s average) and the roll with the commanded body moves, head joint error.
Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/groove_check.py"""
import math
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(__file__))
from policies import LOGS, POLICIES, checkpoint, load_one, make_env, neutral_commands, stand_reset  # noqa: E402

sys.path.insert(0, os.path.expanduser("~/local_ai/xgoduck_rl/src"))
from mjlab_microduck.tasks.xgoduck_mf90_tricks import dance_pose  # noqa: E402

N, DEV = 64, "cuda:1"
POLS = {"turn3 walk (before)": ("Mjlab-Velocity-Flat-XgoDuck-MiuzeiMF90-M6-Turn3-NoFeedback",
                                 checkpoint("xgoduck_velocity_mf90_turn_nofeedback", "2026-11-17_15-34-58_mf90_turn3_nofeedback/model_8747.pt")),
        "groove walk (new)": ("Mjlab-Velocity-Flat-XgoDuck-MiuzeiMF90-M6-Groove-NoFeedback", checkpoint("xgoduck_velocity_mf90_groove_nofeedback"))}
CMDS = [(0.0, 0.0, 0.0), (0.2, 0.0, 0.0), (0.0, 0.0, 1.0), (0.2, 0.0, 0.6)]


def corr(a, b):
    a, b = a - a.mean(0), b - b.mean(0)
    return ((a * b).sum(0) / (a.norm(dim=0) * b.norm(dim=0) + 1e-9))


torch.inference_mode().__enter__()
env, _ = make_env(device=DEV, num_envs=N)
u = env.unwrapped
r = u.scene["robot"]
names = list(r.joint_names)
hj = [names.index(j) for j in ("neck_pitch", "head_pitch", "head_yaw", "head_roll")]
home = r.data.default_joint_pos[0, hj]
seed = torch.rand(N, device=DEV) * 100
for label, (task, ck) in POLS.items():
    pol = load_one(env, task, ck, device=DEV)
    print(f"--- {label}: {ck.relative_to(LOGS)}", flush=True)
    for groove in (False, True):
        for cmd in CMDS:
            stand_reset(env)
            down = torch.zeros(N, dtype=torch.bool, device=DEV)
            steps, warm = int(6 / u.step_dt), int(1.5 / u.step_dt)
            zs, rolls, bz, broll, herr, v = [], [], [], [], [], torch.zeros(N, 3, device=DEV)
            ema = None
            for k in range(steps):
                neutral_commands(env, cmd)
                t = torch.full((N,), k * u.step_dt, device=DEV)
                if groove:
                    head, body = dance_pose(seed, t * 110 / 100)  # dance_pose's own BPM range is 80-120: scale to 110
                    head, body = head * 0.8, body * 0.7
                    body[:, [0, 1, 5]] = 0
                    u.command_manager.get_term("head_pose")._command[:] = head
                    u.command_manager.get_term("body_pose")._command[:] = body
                env.step(pol(env.get_observations()))
                g = r.data.projected_gravity_b
                z = r.data.root_link_pos_w[:, 2]
                down |= (g[:, 2] > -0.766) | (z < 0.105)
                ema = z.clone() if ema is None else ema + (z - ema) * (u.step_dt / 1.0)
                if k >= warm:
                    v[:, :2] += r.data.root_link_lin_vel_b[:, :2]
                    v[:, 2] += r.data.root_link_ang_vel_b[:, 2]
                    if groove:
                        zs.append(z - ema); rolls.append(torch.atan2(g[:, 1], -g[:, 2]))
                        bz.append(body[:, 2]); broll.append(body[:, 3])
                        herr.append((r.data.joint_pos[:, hj] - home - head).abs().mean(1))
            v /= steps - warm
            ok = ~down
            line = f"{'groove' if groove else 'plain ':6s} cmd {str(cmd):17s} fell {down.float().mean():4.0%}"
            if any(cmd):
                ax = 0 if cmd[0] else 2
                line += f", speed {torch.median(v[ok, ax] / cmd[ax]).item() if ok.any() else float('nan'):.2f} of the command"
            if groove and ok.any():
                cz = corr(torch.stack(zs)[:, ok], torch.stack(bz)[:, ok]).median().item()
                cr = corr(torch.stack(rolls)[:, ok], torch.stack(broll)[:, ok]).median().item()
                he = math.degrees(torch.stack(herr)[:, ok].mean().item())
                line += f", bob follows the beat: height r={cz:.2f}, roll r={cr:.2f}, head error {he:.1f} deg"
            print("   " + line, flush=True)
