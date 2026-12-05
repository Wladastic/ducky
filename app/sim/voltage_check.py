"""How does a walk cope with less servo voltage? Same 64-duck test as accept_walk_many.py, once per supply voltage
(UBEC jumper 6.0 / 5.2 V, 5.5 V when the battery runs low and the UBEC drops out). No training, only the trained policy.
Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/voltage_check.py [TASK CKPT]"""
import sys
import torch
sys.path.insert(0, __import__("os").path.dirname(__file__))
from policies import LOGS, POLICIES, checkpoint, load_one, make_env, neutral_commands, stand_reset  # noqa: E402

torch.inference_mode().__enter__()
N = 64
VOLTS = (6.0, 5.5, 5.2, 5.0)
CMDS = [(0.2, 0, 0), (0.35, 0, 0), (-0.15, 0, 0), (0, 0, 0.6), (0, 0, 1.0), (0, 0, -1.0), (0.2, 0, 0.6), (0, 0.2, 0), (0, -0.2, 0)]
task, ckpt = (sys.argv[1], LOGS / sys.argv[2]) if len(sys.argv) > 2 else (POLICIES["walk"][0], checkpoint(*POLICIES["walk"][1:]))
env, _ = make_env(device="cuda:1", num_envs=N)
u = env.unwrapped
r = u.scene["robot"]
pol = load_one(env, task, ckpt, device="cuda:1")
servos = [a for a in r.actuators if getattr(a, "vin_tensor", None) is not None]
assert servos, "no BAM actuator with a supply voltage found"


def fallen():
    g = r.data.projected_gravity_b
    return (g[:, 2] > -0.766) | (r.data.root_link_pos_w[:, 2] < 0.105)  # tilt > 40 deg or trunk low


print(f"{task} / {ckpt.relative_to(LOGS)}", flush=True)
for volts in VOLTS:
    for a in servos:
        a.vin_tensor.fill_(volts)
    print(f"--- servo supply {volts:.1f} V", flush=True)
    for cmd in CMDS:
        stand_reset(env)
        for _ in range(25):
            neutral_commands(env); env.step(pol(env.get_observations()))
        v = torch.zeros(N, 3, device=u.device)
        down = torch.zeros(N, dtype=torch.bool, device=u.device)
        n, warm = int(4 / u.step_dt), int(1 / u.step_dt)
        for k in range(n):
            neutral_commands(env, cmd); env.step(pol(env.get_observations()))
            down |= fallen()
            if k >= warm:
                v[:, :2] += r.data.root_link_lin_vel_b[:, :2]; v[:, 2] += r.data.root_link_ang_vel_b[:, 2]
        v /= n - warm
        axis = 0 if cmd[0] else (1 if cmd[1] else 2)
        ratio = v[:, axis] / cmd[axis]
        q = torch.quantile(ratio, torch.tensor([0.1, 0.5, 0.9], device=ratio.device)).tolist()
        print(f"cmd {str(cmd):16s} achieved/commanded 10/50/90 % = {q[0]:.2f} / {q[1]:.2f} / {q[2]:.2f}, "
              f"below 0.3: {(ratio < 0.3).float().mean():4.0%}, fell: {down.float().mean():4.0%}", flush=True)
