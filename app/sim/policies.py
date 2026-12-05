"""The MF90 no-feedback policies the full sim can switch between, and the shared interactive env.
All of them have the same actor obs (113), action offsets and net (checked by compat_check.py), so one env drives all;
the base is the full-collision StandUp model (walk/sneak were trained on the feet-only walk model)."""
import os
from dataclasses import asdict
from pathlib import Path

import torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls

import mjlab_microduck.tasks  # noqa: F401

MF90 = "XgoDuck-MiuzeiMF90-M6-NoFeedback"
LOGS = Path.home() / "local_ai/xgoduck_rl/logs/rsl_rl"
BASE_TASK = f"Mjlab-StandUp-Flat-{MF90}"
WALK_TASK = f"Mjlab-Velocity-Flat-{MF90}"
# id: (task, experiment, preferred run/checkpoint) - same choice as duck-menu's catalog.ts
POLICIES = {
    # 17.11.: turn v3 continued (no feedback, PPO), 64 ducks in this env: straight and sideways ~1.0 of the command,
    # turns while walking, on the spot 1.0 rad/s -> median 0.60 (left) / 0.44 (right), 2-8 % hardly; 0.6 rad/s -> nothing;
    # backwards works for most but 31 % stall
    # 19.11.: the groove walk (turn3 8747 fine-tuned with beat moves on the head/body commands) replaced it:
    # 64 ducks, 4 s: falls 0-2 % instead of 0-8 % (spin 0 vs 8 %), same speeds, head follows the beat (4-5 deg);
    # the body bob was not learned (groove_check.py). WALK=turn3 brings the old one back.
    # 20.11.: WALK=robust tries the robust groove fine-tune (loads, sudden loads, weaker servos, more delay, shoves).
    "walk": (("Mjlab-Velocity-Flat-XgoDuck-MiuzeiMF90-M6-Turn3-NoFeedback", "xgoduck_velocity_mf90_turn_nofeedback",
              "2026-11-17_15-34-58_mf90_turn3_nofeedback/model_8747.pt") if os.environ.get("WALK") == "turn3" else
             ("Mjlab-Velocity-Flat-XgoDuck-MiuzeiMF90-M6-Groove-Robust-NoFeedback",
              "xgoduck_velocity_mf90_groove_robust_nofeedback", None) if os.environ.get("WALK") == "robust" else
             ("Mjlab-Velocity-Flat-XgoDuck-MiuzeiMF90-M6-Groove-NoFeedback", "xgoduck_velocity_mf90_groove_nofeedback",
              "2026-11-19_01-46-31_mf90_groove_nofeedback/model_10246.pt")),
    # 19.11.: StandUp beside walls, retrained with the V2.7 back (deeper electronics case): up after 8 s 97.5 % with the
    # new back, 97.6 % with the old one (back_v2_check.py). STANDUP=<experiment>/<run>/<model> tries another one.
    "standup": (BASE_TASK, *(os.environ["STANDUP"].split("/", 1) if os.environ.get("STANDUP")
                             else ("xgoduck_standup_mf90_back_v2_nofeedback", None))),  # 19.11.: beside walls 99 % up vs 96 % (flat one)
    "sitstand": (f"Mjlab-SitStand-Flat-{MF90}", "xgoduck_sitstand_miuzei_mf90_m6_nofeedback", None),
    "sneak": (f"Mjlab-Sneak-Flat-{MF90}", "xgoduck_sneak_mf90_nofeedback", "2026-11-15_15-40-54_mf90_nofeedback/model_6496.pt"),
    "dance": (f"Mjlab-Dance-Flat-{MF90}", "xgoduck_dance_mf90_nofeedback", None),
    "roulade": (f"Mjlab-Roulade-Flat-{MF90}", "xgoduck_roulade_mf90_nofeedback", None),
    "ballkick": (f"Mjlab-BallKick-Flat-{MF90}", "xgoduck_ball_kick_right_mf90_nofeedback", None),
}


def load_one(env, task, ckpt, device="cuda:0"):
    """Inference policy from one checkpoint. A distilled student (student_state_dict) is loaded as a plain
    no-feedback walk actor: same obs (113), same net, no teacher obs needed in the shared env."""
    ckpt = Path(ckpt)
    data = torch.load(ckpt, map_location="cpu", weights_only=False)
    if "student_state_dict" in data:
        cache = Path.home() / ".cache" / "duck-menu"
        cache.mkdir(parents=True, exist_ok=True)
        conv = cache / f"student_{abs(hash(str(ckpt.resolve()))) % 10**12}_{ckpt.stat().st_mtime_ns}.pt"
        if not conv.exists():
            ref = torch.load(checkpoint(*POLICIES["walk"][1:]), map_location="cpu", weights_only=False)
            torch.save({"actor_state_dict": data["student_state_dict"], "critic_state_dict": ref["critic_state_dict"],
                        "optimizer_state_dict": ref["optimizer_state_dict"], "iter": data.get("iter", 0), "infos": data.get("infos")}, conv)
        task, ckpt = WALK_TASK, conv
    rl = load_rl_cfg(task)
    runner = load_runner_cls(task)(env, asdict(rl), device=device)
    runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=device)
    return runner.get_inference_policy(device=device)


def checkpoint(experiment, preferred=None):
    root = LOGS / experiment
    if preferred and (root / preferred).exists():
        return root / preferred
    run = sorted(p for p in root.iterdir() if p.is_dir() and not p.name.endswith("_init"))[-1]  # _init: warm start
    return max(run.glob("model_*.pt"), key=lambda p: int(p.stem.split("_")[1]))


def make_env(device="cuda:0", render_mode=None, viewer=None, base_task=BASE_TASK, solver=(10, 20), world="flat", num_envs=1,
             props=False, back=None):
    """solver: MuJoCo (iterations, ls_iterations); the walk policy was trained with 10/20, StandUp with 30/50.
    world: "flat" floor or "apartment" (the 70 m2 flat of xgoduck_rl's apartment_terrain.py, he starts in the hallway).
    props: the movable walls/furniture of xgoduck_rl's props.py (parked under the floor until placed).
    back: "v2" = the V2.7 electronics case the StandUp policy was trained with, "ducky" = the Ducky as built (weighed
    masses, V2.10 case), default: the original back."""
    cfg = load_env_cfg(base_task, play=True)
    if back == "v2":
        from mjlab_microduck.robot.xgoduck_constants import get_mf90_build_standup_back_v2_spec
        cfg.scene.entities["robot"].spec_fn = get_mf90_build_standup_back_v2_spec
    elif back == "ducky":
        from mjlab_microduck.robot.xgoduck_constants import get_mf90_build_standup_ducky_spec
        cfg.scene.entities["robot"].spec_fn = get_mf90_build_standup_ducky_spec
    if props:
        from mjlab_microduck.tasks.props import prop_entities
        cfg.scene.entities.update(prop_entities())
    if world == "apartment":
        from copy import deepcopy
        from mjlab_microduck.tasks.apartment_terrain import APARTMENT_TERRAINS_CFG
        gen = deepcopy(APARTMENT_TERRAINS_CFG)
        gen.num_rows = gen.num_cols = 1
        gen.curriculum = False
        cfg.scene.terrain.terrain_type = "generator"
        cfg.scene.terrain.terrain_generator = gen
    if solver:
        cfg.sim.mujoco.iterations, cfg.sim.mujoco.ls_iterations = solver
    cfg.scene.num_envs = num_envs
    cfg.episode_length_s = 1e7
    cfg.terminations = {k: v for k, v in cfg.terminations.items() if k == "nan_state"}
    cfg.actions["joint_pos"].freeze_s = 0.0  # StandUp freezes the actions 2 s after a reset (lets him drop): not here
    import os
    lag = os.environ.get("SIM_MIN_LAG")
    if lag is not None:  # servo delay floor: walk trained with 1 step, StandUp with 0
        for act in cfg.scene.entities["robot"].articulation.actuators:
            if hasattr(act, "delay_min_lag"):
                act.delay_min_lag = int(lag)
    for k, v in cfg.events.items():  # pushes stay registered (curricula refer to them) but never fire
        if "push" in k and getattr(v, "interval_range_s", None) is not None:
            v.interval_range_s = (1e7, 1e7)
    if "reset_base" in cfg.events:
        cfg.events["reset_base"].params["pose_range"] = {k: (0.0, 0.0) for k in ("x", "y", "z", "yaw")}
    for name in ("twist", "head_pose", "body_pose"):
        if name in cfg.commands:
            cfg.commands[name].resampling_time_range = (1e7, 1e7)
    twist = cfg.commands["twist"]  # the keys set the command directly: no heading control, no forced standing
    for attr, value in (("heading_command", False), ("rel_standing_envs", 0.0), ("rel_heading_envs", 0.0)):
        if hasattr(twist, attr):
            setattr(twist, attr, value)
    if getattr(twist.ranges, "heading", None) is not None:
        twist.ranges.heading = None
    # the walk task's speed ranges, read at runtime
    walk_ranges = load_env_cfg(WALK_TASK, play=True).commands["twist"].ranges
    if viewer is not None:
        cfg.viewer = viewer
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=device, render_mode=render_mode),
                             clip_actions=load_rl_cfg(base_task).clip_actions)
    return env, walk_ranges


def load_policies(env, device="cuda:0", only=None):
    out = {}
    for pid, (task, experiment, preferred) in POLICIES.items():
        if only and pid not in only:
            continue
        rl = load_rl_cfg(task)
        runner = load_runner_cls(task)(env, asdict(rl), device=device)
        ckpt = checkpoint(experiment, preferred)
        runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=device)
        out[pid] = runner.get_inference_policy(device=device)
        print(f"policy {pid}: {ckpt.relative_to(LOGS)}", flush=True)
    return out


def neutral_commands(env, twist=(0.0, 0.0, 0.0)):
    u = env.unwrapped
    t = u.command_manager.get_term("twist")
    t.vel_command_b[:] = torch.as_tensor(twist, device=u.device, dtype=t.vel_command_b.dtype)
    for flag in ("is_standing_env", "is_world_env", "is_heading_env", "is_forward_env"):  # these rewrite it every step
        if hasattr(t, flag):
            getattr(t, flag)[:] = False
    for name in ("head_pose", "body_pose"):
        if name in u.command_manager.active_terms:
            u.command_manager.get_term(name)._command.zero_()


def stand_reset(env, z=0.14):
    """Reset, then put the duck upright in the home pose (the StandUp env resets him lying down on purpose)."""
    env.reset()
    u = env.unwrapped
    robot = u.scene["robot"]
    n = robot.data.root_link_pos_w.shape[0]
    state = torch.zeros(n, 13, device=u.device)
    state[:, :2] = robot.data.root_link_pos_w[:, :2]
    state[:, 2] = z
    state[:, 3] = 1.0
    robot.write_root_state_to_sim(state)
    robot.write_joint_state_to_sim(robot.data.default_joint_pos.clone(), torch.zeros_like(robot.data.default_joint_vel))
    neutral_commands(env)
