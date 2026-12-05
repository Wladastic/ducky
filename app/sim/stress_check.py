"""Stress test of the trained policies (no training): Ducky V2.7/2.8 back plus 120 g extra at the middle of the
electronics case, then on top of that a longer servo delay, weaker servos, slower servos, and all three.
  - StandUp beside walls (as back_v2_check.py): 512 ducks x 2 rounds, up after 8 s
  - the walk (Duck Menu's current one) at 0.2 m/s, turning, turning while walking, backwards: 64 ducks x 4 s, falls
Knobs: delay = fixed command lag (trained: random 0-30 ms); weaker = servo torque x0.75 (same top speed);
slower = back-EMF x1.5 (top speed / 1.5, same stall torque).
Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/stress_check.py"""
import os
import sys

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(__file__))
import policies  # noqa: E402
from policies import POLICIES, checkpoint, load_one, neutral_commands, stand_reset  # noqa: E402

DEV = "cuda:1"
WEIGHED = os.environ.get("MODEL") == "weighed"  # 21.11.: the weighed Ducky V2.8 instead of the V2.7 back model
EXTRA = (0.120, (-0.058, 0.0, -0.030))  # kg, trunk_base frame: middle of the case (same point as BACK_V2_EXTRA)
CASES = [
    ("+120 g back", {}),
    ("+120 g, delay 40 ms", {"delay_ms": 40}),
    ("+120 g, servos 75 % torque", {"torque": 0.75}),
    ("+120 g, servos 67 % speed", {"slow": 1.5}),
    ("+120 g, all three", {"delay_ms": 40, "torque": 0.75, "slow": 1.5}),
]


def add_mass(spec, body_name, mass, at):
    body = spec.body(body_name)
    m0, c0 = body.mass, np.array(body.ipos)
    v = np.asarray(body.fullinertia)
    I0 = np.array([[v[0], v[3], v[4]], [v[3], v[1], v[5]], [v[4], v[5], v[2]]])
    c1 = np.array(at)
    m = m0 + mass
    c = (m0 * c0 + mass * c1) / m
    shift = lambda k, d: k * (d @ d * np.eye(3) - np.outer(d, d))  # noqa: E731
    I = I0 + shift(m0, c0 - c) + shift(mass, c1 - c) + np.eye(3) * 4e-6 * mass / 0.06  # ~4 cm block
    body.mass, body.ipos = m, c
    body.fullinertia = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]
    return spec


def patched_loader(knobs):
    orig = policies.load_env_cfg

    def patched(task, play=False):
        cfg = orig(task, play=play)
        robot = cfg.scene.entities["robot"]
        fn = robot.spec_fn
        from mjlab_microduck.robot.xgoduck_constants import with_back_v2, with_ducky_v28_mass
        robot.spec_fn = lambda: add_mass(with_ducky_v28_mass(with_back_v2(fn(), add_mass=False)) if WEIGHED
                                         else with_back_v2(fn()), "trunk_base", *EXTRA)
        if "delay_ms" in knobs:
            lag = round(knobs["delay_ms"] / 1000 / cfg.sim.mujoco.timestep)
            for act in robot.articulation.actuators:
                act.delay_min_lag = act.delay_max_lag = lag
        return cfg
    return orig, patched


def build(knobs, make):
    import mjlab.tasks.registry as reg
    orig, patched = patched_loader(knobs)
    reg_orig = reg.load_env_cfg
    policies.load_env_cfg, reg.load_env_cfg = patched, patched
    try:
        return make(patched)
    finally:
        policies.load_env_cfg, reg.load_env_cfg = orig, reg_orig


def servo_knobs(env, knobs):
    """Call after every reset: resets may restore the default gains."""
    for a in env.unwrapped.scene["robot"].actuators:
        if getattr(a, "kd_scale", None) is None:
            continue
        if "slow" in knobs:
            a.kd_scale.fill_(knobs["slow"])
            a.default_kd_scale.fill_(knobs["slow"])
        if "torque" in knobs and not hasattr(a, "_orig_compute"):
            a._orig_compute = a.compute
            a.compute = lambda cmd, a=a, f=knobs["torque"]: a._orig_compute(cmd) * f


def standup(knobs):
    from mjlab.envs import ManagerBasedRlEnv
    from mjlab.rl import RslRlVecEnvWrapper
    from mjlab.tasks.registry import load_rl_cfg
    task = "Mjlab-StandUp-Walls-XgoDuck-MiuzeiMF90-M6-NoFeedback"

    def make(patched):
        cfg = patched(task, play=True)
        cfg.scene.num_envs = 512
        cfg.terminations = {k: v for k, v in cfg.terminations.items() if k in ("time_out", "nan_state")}
        return cfg, RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=DEV), clip_actions=load_rl_cfg(task).clip_actions)
    cfg, env = build(knobs, make)
    u = env.unwrapped
    r = u.scene["robot"]
    pol = load_one(env, task, checkpoint(*POLICIES["standup"][1:]), device=DEV)
    steps, up = int(cfg.episode_length_s / u.step_dt) - 2, 0
    for _ in range(2):
        env.reset()
        servo_knobs(env, knobs)
        obs = env.get_observations()
        for _ in range(steps):
            obs = env.step(pol(obs))[0]
        g = r.data.projected_gravity_b
        up += ((g[:, 2] < -0.906) & (r.data.root_link_pos_w[:, 2] - u.scene.env_origins[:, 2] > 0.09)).sum().item()
    env.close()
    return up / 1024


def walk(knobs):
    env, _ = build(knobs, lambda patched: policies.make_env(device=DEV, num_envs=64))
    u = env.unwrapped
    r = u.scene["robot"]
    pol = load_one(env, POLICIES["walk"][0], checkpoint(*POLICIES["walk"][1:]), device=DEV)
    out = []
    for cmd in ((0.0, 0, 0), (0.2, 0, 0), (0, 0, 1.0), (0.2, 0, 0.6), (-0.15, 0, 0)):
        stand_reset(env)
        servo_knobs(env, knobs)
        x0 = r.data.root_link_pos_w[:, :2].clone()
        down = torch.zeros(64, dtype=torch.bool, device=u.device)
        for _ in range(int(4 / u.step_dt)):
            neutral_commands(env, cmd)
            env.step(pol(env.get_observations()))
            g = r.data.projected_gravity_b
            down |= (g[:, 2] > -0.766) | (r.data.root_link_pos_w[:, 2] < 0.105)
        dist = (r.data.root_link_pos_w[:, :2] - x0).norm(dim=1)[~down]
        moved = f", moved {dist.median():.2f} m (median, 4 s)" if len(dist) else ""
        out.append(f"cmd {str(cmd):16s} fell {down.float().mean():4.0%}{moved}")
    env.close()
    return out


if __name__ == "__main__":
    torch.inference_mode().__enter__()
    only = os.environ.get("ONLY")
    for name, knobs in CASES:
        if only and only not in name:
            continue
        up = "skipped" if os.environ.get("WALK_ONLY") else f"{standup(knobs):.1%}"
        print(f"--- {name}: StandUp beside walls up after 8 s: {up}", flush=True)
        for line in walk(knobs):
            print("   walk", line, flush=True)
