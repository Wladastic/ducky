"""Can all MF90 no-feedback policies run in one sim? Per task: actor obs terms and dims, action scale/offset/clip,
robot XML, sim dt/decimation, actor net. Run from xgoduck_rl:
  uv run python ~/local_ai/ducky/app/sim/compat_check.py"""
import numpy as np
import torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg

import mjlab_microduck.tasks  # noqa: F401

torch.inference_mode().__enter__()
MF90 = "XgoDuck-MiuzeiMF90-M6-NoFeedback"
TASKS = {
    "walk": f"Mjlab-Velocity-Flat-{MF90}",
    "sitstand": f"Mjlab-SitStand-Flat-{MF90}",
    "standup": f"Mjlab-StandUp-Flat-{MF90}",
    "sneak": f"Mjlab-Sneak-Flat-{MF90}",
    "roulade": f"Mjlab-Roulade-Flat-{MF90}",
    "ballkick": f"Mjlab-BallKick-Flat-{MF90}",
    "dance": f"Mjlab-Dance-Flat-{MF90}",
}
ref = None
for name, task in TASKS.items():
    cfg = load_env_cfg(task, play=True)
    cfg.scene.num_envs = 1
    env = ManagerBasedRlEnv(cfg=cfg, device="cuda:0")
    om = env.observation_manager
    dims = om.group_obs_term_dim["actor"]
    terms = om.active_terms["actor"]
    term_cfgs = om._group_obs_term_cfgs["actor"]
    act = env.action_manager.get_term("joint_pos")
    robot = env.scene["robot"]
    info = {
        "obs": [(t, tuple(d), getattr(c, "scale", None), getattr(c, "clip", None)) for t, d, c in zip(terms, dims, term_cfgs)],
        "offset": np.round(act._offset[0].cpu().numpy(), 4),
        "scale": float(act._scale) if not torch.is_tensor(act._scale) else np.round(act._scale[0].cpu().numpy(), 3),
        "clip": getattr(cfg.actions["joint_pos"], "clip", None),
        "xml": getattr(cfg.scene.entities["robot"].spec_fn, "__name__", str(cfg.scene.entities["robot"].spec_fn)),
        "geoms": int(env.sim.mj_model.ngeom),
        "dt": (cfg.sim.mujoco.timestep, cfg.decimation),
        "joints": tuple(n for n in robot.joint_names if not n.startswith("passive")),
    }
    rl = load_rl_cfg(task)
    actor = next((getattr(getattr(rl, k, None), h, None) for k in ("actor", "policy") for h in ("hidden_dims", "actor_hidden_dims")
                  if getattr(getattr(rl, k, None), h, None) is not None), None)
    print(f"== {name}: obs total {sum(int(np.prod(d)) for _, d, _, _ in info['obs'])}, actor {actor}, xml {info['xml']}, "
          f"ngeom {info['geoms']}, dt {info['dt']}")
    if ref is None:
        ref = info
        for t, d, s, c in info["obs"]:
            print(f"   {t:16s} {d} scale {s} clip {c}")
        print("   offset", info["offset"].tolist(), "scale", info["scale"], "clip", "yes" if info["clip"] is not None else "no")
    else:
        same_obs = [(a[0], a[1]) for a in info["obs"]] == [(b[0], b[1]) for b in ref["obs"]]
        same_scales = [(a[2], a[3]) for a in info["obs"]] == [(b[2], b[3]) for b in ref["obs"]]
        doff = np.abs(info["offset"] - ref["offset"])
        print(f"   obs layout same: {same_obs}, obs scales/clips same: {same_scales}, joints same: {info['joints'] == ref['joints']}, "
              f"action scale {info['scale']}, offset max diff {doff.max():.3f} rad"
              + (f" at {[ref['joints'][i] for i in np.where(doff > 1e-3)[0]]}" if doff.max() > 1e-3 else ""))
        if not same_obs:
            for t, d, s, c in info["obs"]:
                print(f"   {t:16s} {d} scale {s} clip {c}")
    env.close()
