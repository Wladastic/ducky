"""Smoke test of the props StandUp env (22.11.): 32 ducks, HOME actions, 3 s. Per reset kind: props placed, how he ends
up (tilt, trunk height, touching a prop), and no NaN. Not a training.
Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/props_check.py [--device cuda:1]"""
import argparse
import math

import mujoco
import torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg

import mjlab_microduck.tasks  # noqa: F401
from mjlab_microduck.tasks import props as P

TASK = "Mjlab-StandUp-Props-XgoDuck-MiuzeiMF90-M6-Ducky-NoFeedback"

ap = argparse.ArgumentParser()
ap.add_argument("--device", default="cuda:1")
ap.add_argument("--n", type=int, default=32)
ap.add_argument("--fall", default="", help="only falls into these layouts, e.g. 0,1 (wall, corner)")
ap.add_argument("--starts", action="store_true", help="only saved starts (sim/standup_starts/)")
ap.add_argument("--on-sofa", action="store_true", help="put duck 0 standing on the sofa")
ap.add_argument("--train", action="store_true", help="the training config (pushes, curricula) instead of play")
a = ap.parse_args()
torch.inference_mode().__enter__()
cfg = load_env_cfg(TASK, play=not a.train)
cfg.scene.num_envs = a.n
if a.fall:
    cfg.events["props_reset"].params.update(near_prob=0.0, fall_prob=1.0, start_prob=0.0,
                                             layouts=tuple(int(x) for x in a.fall.split(",")))
if a.starts:
    cfg.events["props_reset"].params.update(near_prob=0.0, fall_prob=0.0, start_prob=1.0)
env = ManagerBasedRlEnv(cfg=cfg, device=a.device)
env.reset()
robot = env.scene["robot"]
m = env.sim.mj_model
prop_geoms = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"prop_{k}/{k}_geom") for k in P.PROPS}
assert -1 not in prop_geoms, [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) for i in range(m.ngeom)][-10:]
used = {k: (env.sim.data.mocap_pos[:, env.scene[f"prop_{k}"].indexing.mocap_id].reshape(a.n, 3)[:, 2] > -5).sum().item()
        for k in P.PROPS}
print("envs using each prop:", used)
if a.on_sofa:  # duck 0 stands on the sofa: his height must count from the sofa top (0.2 m)
    i0 = torch.tensor([0], device=a.device)
    P.write_poses(env, {"sofa": torch.tensor([[0.0, 0.0, 0.101, 1, 0, 0, 0]], device=a.device)
                        + torch.cat([env.scene.env_origins[:1, :2], torch.zeros(1, 5, device=a.device)], 1)}, i0)
    st = torch.zeros(1, 13, device=a.device)
    st[0, :2], st[0, 2], st[0, 3] = env.scene.env_origins[0, :2], 0.2 + 0.125, 1.0
    robot.write_root_state_to_sim(st, env_ids=i0)
    robot.write_joint_state_to_sim(robot.data.default_joint_pos[:1].clone(), torch.zeros_like(robot.data.default_joint_vel[:1]), env_ids=i0)
act = torch.zeros(a.n, env.action_manager.total_action_dim, device=a.device)
touch = torch.zeros(a.n, dtype=torch.bool, device=a.device)
steps = int(3.0 / env.step_dt)
for k in range(steps):
    env.step(act)
    if a.on_sofa and k % 25 == 0:
        print(f"  t {k * env.step_dt:.1f} s: duck 0 trunk {robot.data.root_link_pos_w[0, 2] * 1000:.0f} mm, surface {env.scene.env_origins[0, 2] * 1000:.0f} mm, sofa z {env.sim.data.mocap_pos[0, env.scene['prop_sofa'].indexing.mocap_id].reshape(3)[2]:.3f}")
    d = env.sim.data
    # contacts between a prop geom and the duck (MuJoCo-warp contact arrays)
    nc = int(d.nacon.item()) if hasattr(d, "nacon") else 0
    if nc:
        g = d.contact.geom[:nc]
        w = d.contact.worldid[:nc]
        isp = torch.zeros(m.ngeom, dtype=torch.bool, device=a.device)
        isp[list(prop_geoms)] = True
        hit = isp[g[:, 0]] ^ isp[g[:, 1]]
        touch[w[hit].long()] = True
g = robot.data.projected_gravity_b
tilt = torch.rad2deg(torch.acos((-g[:, 2]).clamp(-1, 1)))
z = robot.data.root_link_pos_w[:, 2]
print(f"after {steps * env.step_dt:.1f} s: NaN {torch.isnan(robot.data.root_link_pos_w).any().item()}, "
      f"touching a prop {touch.sum().item()}/{a.n}")
for i in range(a.n):
    near = [k for k in P.PROPS if env.sim.data.mocap_pos[i, env.scene[f'prop_{k}'].indexing.mocap_id].reshape(3)[2] > -5]
    print(f"  duck {i:2d}: tilt {tilt[i]:5.0f} deg, trunk {z[i] * 1000:4.0f} mm, surface {env.scene.env_origins[i, 2] * 1000:4.0f} mm, "
          f"touch {int(touch[i])}, props {near}")
