"""Why does he fall right after the standing reset? Tilt over 1 s, zero action vs walk policy, full-collision vs walk model."""
import sys
import torch
sys.path.insert(0, __import__("os").path.dirname(__file__))
from policies import BASE_TASK, WALK_TASK, load_policies, make_env, neutral_commands, stand_reset  # noqa: E402
torch.inference_mode().__enter__()
for base, solver in ((BASE_TASK, (30, 50)), (BASE_TASK, (10, 20)), (WALK_TASK, (10, 20))):
    env, _ = make_env(base_task=base, solver=solver)
    u = env.unwrapped
    robot = u.scene["robot"]
    pol = load_policies(env, only=("walk",))
    for mode in ("zero action", "walk policy"):
        stand_reset(env)
        tl = []
        for k in range(60):
            neutral_commands(env)
            a = torch.zeros(1, 14, device=u.device) if mode == "zero action" else pol["walk"](env.get_observations())
            env.step(a)
            if k % 10 == 9:
                g = robot.data.projected_gravity_b[0]
                tl.append(f"{float(torch.rad2deg(torch.acos(torch.clamp(-g[2], -1, 1)))):.0f}/{robot.data.root_link_pos_w[0, 2].item() * 1000:.0f}")
        print(f"{base.split('-Flat')[0][6:]:9s} {solver} {mode:12s} tilt deg / z mm every 0.2 s: {' '.join(tl)}", flush=True)
    env.close()
