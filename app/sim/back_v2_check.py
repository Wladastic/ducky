"""Does the deeper back (Ducky V2.7 electronics case, hardware/generators/back_v2.py) change getting up or
walking? The trunk gets the case's convex hull as collision (x -76.9..-35.2, y +-35.7, z -68.8..9.7 mm) and +60 g of
electronics at its middle (with_back_v2 in xgoduck_constants.py; a plain box first gave 56 %). Then:
  - StandUp in the walls terrain (as standup_walls_check.py): 512 ducks x 2 rounds, up after 8 s
  - the walk at 0.2 m/s, turning and backwards, 64 ducks x 4 s: falls
Old back vs new back. Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/back_v2_check.py"""
import os
import sys

import torch

sys.path.insert(0, os.path.dirname(__file__))
import policies  # noqa: E402
from policies import POLICIES, checkpoint, load_one, neutral_commands, stand_reset  # noqa: E402

DEV = "cuda:1"  # the 4080 trains


def with_case(spec):
    from mjlab_microduck.robot.xgoduck_constants import with_back_v2
    return with_back_v2(spec)


def patch(on):
    orig = policies.load_env_cfg

    def patched(task, play=False):
        cfg = orig(task, play=play)
        if on:
            robot = cfg.scene.entities["robot"]
            fn = robot.spec_fn
            robot.spec_fn = lambda: with_case(fn())
        return cfg
    return orig, patched


def standup(on):
    from mjlab.envs import ManagerBasedRlEnv
    from mjlab.rl import RslRlVecEnvWrapper
    from mjlab.tasks.registry import load_rl_cfg
    task = "Mjlab-StandUp-Walls-XgoDuck-MiuzeiMF90-M6-NoFeedback"
    orig, patched = patch(on)
    policies.load_env_cfg = patched
    import mjlab.tasks.registry as reg
    reg_orig = reg.load_env_cfg
    reg.load_env_cfg = patched
    try:
        cfg = patched(task, play=True)
    finally:
        policies.load_env_cfg, reg.load_env_cfg = orig, reg_orig
    cfg.scene.num_envs = 512
    cfg.terminations = {k: v for k, v in cfg.terminations.items() if k in ("time_out", "nan_state")}
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=DEV), clip_actions=load_rl_cfg(task).clip_actions)
    u = env.unwrapped
    r = u.scene["robot"]
    pol = load_one(env, task, checkpoint(*POLICIES["standup"][1:]), device=DEV)
    steps, up = int(cfg.episode_length_s / u.step_dt) - 2, 0
    for _ in range(2):
        env.reset()
        obs = env.get_observations()
        for _ in range(steps):
            obs = env.step(pol(obs))[0]
        g = r.data.projected_gravity_b
        up += ((g[:, 2] < -0.906) & (r.data.root_link_pos_w[:, 2] - u.scene.env_origins[:, 2] > 0.09)).sum().item()
    env.close()
    return up / 1024


def walk(on):
    orig, patched = patch(on)
    policies.load_env_cfg = patched
    try:
        env, _ = policies.make_env(device=DEV, num_envs=64)
    finally:
        policies.load_env_cfg = orig
    u = env.unwrapped
    r = u.scene["robot"]
    pol = load_one(env, POLICIES["walk"][0], checkpoint(*POLICIES["walk"][1:]), device=DEV)
    out = []
    for cmd in ((0.2, 0, 0), (0, 0, 1.0), (0.2, 0, 0.6), (-0.15, 0, 0)):
        stand_reset(env)
        down = torch.zeros(64, dtype=torch.bool, device=u.device)
        for _ in range(int(4 / u.step_dt)):
            neutral_commands(env, cmd)
            env.step(pol(env.get_observations()))
            g = r.data.projected_gravity_b
            down |= (g[:, 2] > -0.766) | (r.data.root_link_pos_w[:, 2] < 0.105)
        out.append(f"cmd {cmd}: fell {down.float().mean():.0%}")
    env.close()
    return out


torch.inference_mode().__enter__()
for on in ((True,) if os.environ.get("NEW_ONLY") else (False, True)):
    name = "new back (V2.7 case)" if on else "old back"
    print(f"--- {name}: StandUp beside walls up after 8 s: {standup(on):.1%}", flush=True)
    for line in walk(on):
        print("   walk", line, flush=True)
