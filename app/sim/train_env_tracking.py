"""Tracking in the task's own training env (its own random commands, 256 ducks, 8 s): commanded vs actual vx and yaw rate.
  uv run python train_env_tracking.py TASK CKPT"""
import sys
from dataclasses import asdict
import torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls
import mjlab_microduck.tasks  # noqa: F401
sys.path.insert(0, __import__("os").path.dirname(__file__))
from policies import LOGS  # noqa: E402
torch.inference_mode().__enter__()
DEV = __import__("os").environ.get("EVAL_DEVICE", "cuda:1")
task, ckpt = sys.argv[1], LOGS / sys.argv[2]
cfg = load_env_cfg(task)
cfg.scene.num_envs = 256
cfg.commands["twist"].resampling_time_range = (1e6, 1e6)
rl = load_rl_cfg(task)
env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=DEV), clip_actions=rl.clip_actions)
if __import__("os").environ.get("FEET_COLLIDE"):  # feet bump into each other like on the real duck (as in the full sim)
    import mujoco
    mm = env.unwrapped.sim.mj_model
    feet = [g for g in range(mm.ngeom) if "foot_collision" in (mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_GEOM, g) or "")]
    wm = env.unwrapped.sim.model
    for g in feet:
        wm.geom_contype[g] = 5
        wm.geom_conaffinity[g] = 4
    print("feet collide with each other:", [mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_GEOM, g) for g in feet], flush=True)
runner = load_runner_cls(task)(env, asdict(rl), device=DEV)
runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=DEV)
pol = runner.get_inference_policy(device=DEV)
u = env.unwrapped
r, tw = u.scene["robot"], u.command_manager.get_term("twist")
env.reset()
cmd = tw.command.clone()
v = torch.zeros(256, 3, device=DEV)
n = 0
for k in range(400):
    env.step(pol(env.get_observations()))
    if k >= 100:
        v[:, :2] += r.data.root_link_lin_vel_b[:, :2]; v[:, 2] += r.data.root_link_ang_vel_b[:, 2]; n += 1
v /= n
cmd = tw.command
for name, sel in (("forward vx>0.2", (cmd[:, 0] > 0.2) & (cmd[:, 2].abs() < 0.3)), ("turn in place |wz|>0.6", (cmd[:, :2].norm(dim=1) < 0.05) & (cmd[:, 2].abs() > 0.6)),
                  ("walk and turn", (cmd[:, 0] > 0.1) & (cmd[:, 2].abs() > 0.5)),
                  ("sideways |vy|>0.1", (cmd[:, 1].abs() > 0.1) & (cmd[:, 0].abs() < 0.05) & (cmd[:, 2].abs() < 0.2)),
                  ("standing", cmd.norm(dim=1) < 0.01)):
    if sel.sum() == 0:
        print(name, "none"); continue
    print(f"{name:24s} n={int(sel.sum()):3d} cmd vx {cmd[sel, 0].mean():+.2f} wz {cmd[sel, 2].abs().mean():.2f} -> vx {v[sel, 0].mean():+.2f}, "
          f"|wz| in cmd direction {(v[sel, 2] * torch.sign(cmd[sel, 2])).mean():+.2f}, "
          f"vy in cmd direction {(v[sel, 1] * torch.sign(cmd[sel, 1])).mean():+.2f} (cmd |vy| {cmd[sel, 1].abs().mean():.2f})", flush=True)
    if name.startswith("turn"):
        ratio = (v[sel, 2] * torch.sign(cmd[sel, 2])) / cmd[sel, 2].abs()
        q = torch.quantile(ratio, torch.tensor([0.1, 0.25, 0.5, 0.75, 0.9], device=ratio.device))
        print(f"   turned / commanded per duck: 10/25/50/75/90 % = {[round(x, 2) for x in q.tolist()]}, "
              f"share below 0.2: {(ratio < 0.2).float().mean():.0%}", flush=True)
