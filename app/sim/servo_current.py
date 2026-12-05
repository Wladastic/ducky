"""How much current do the 15 MF90 draw? From the simulated joint torques: current ~ idle + |torque| / stall torque * (stall - idle)
(a DC motor's current follows its torque). MF90 datasheet at 6 V: stall 2.0 kg*cm = 0.196 N*m at 0.86 A. 64 ducks per activity.
The beak has no joint in the sim (adds a little, it barely carries load). Run from xgoduck_rl:
  uv run python ~/local_ai/ducky/app/sim/servo_current.py"""
import sys
import torch
sys.path.insert(0, __import__("os").path.dirname(__file__))
from policies import load_policies, make_env, neutral_commands, stand_reset  # noqa: E402

torch.inference_mode().__enter__()
STALL_NM, STALL_A, IDLE_A = 0.196, 0.86, 0.01  # holding still costs ~10 mA per servo
N = 64
env, _ = make_env(device="cuda:1", num_envs=N)
u = env.unwrapped
r = u.scene["robot"]
pol = load_policies(env, device="cuda:1")
legs = [i for i, n in enumerate([n for n in r.joint_names if not n.startswith("passive")]) if "hip" in n or "knee" in n or "ankle" in n]


def amps():
    tau = r.data.actuator_force.abs()  # N*m per actuated joint
    return IDLE_A + torch.clamp(tau / STALL_NM, 0, 1) * (STALL_A - IDLE_A)


def run(label, steps, policy, cmd=(0.0, 0.0, 0.0), start="stand"):
    stand_reset(env)
    if start == "lying":
        pose = torch.zeros(N, 7, device=u.device)
        pose[:, :2] = r.data.root_link_pos_w[:, :2]
        pose[:, 2] = 0.06
        pose[:, 3:] = torch.tensor((0.7071, 0.0, -0.7071, 0.0), device=u.device)
        r.write_root_link_pose_to_sim(pose)
    for _ in range(25):
        neutral_commands(env)
        env.step(pol["walk"](env.get_observations()) if start == "stand" else torch.zeros(N, 14, device=u.device))
    total, leg_total = [], []
    for _ in range(steps):
        neutral_commands(env, cmd)
        env.step(pol[policy](env.get_observations()))
        a = amps()
        total.append(a.sum(1))
        leg_total.append(a[:, legs].sum(1))
    t = torch.stack(total)  # [time, ducks]
    lt = torch.stack(leg_total)
    per_servo_max = amps().max().item()
    print(f"{label:28s} all servos: mean {t.mean():.2f} A, 99 % {torch.quantile(t.flatten(), 0.99):.2f} A, max {t.max():.2f} A | "
          f"legs: mean {lt.mean():.2f} A, max {lt.max():.2f} A", flush=True)


run("standing", 150, "walk")
run("walking 0.2 m/s", 200, "walk", (0.2, 0, 0))
run("walking 0.35 m/s", 200, "walk", (0.35, 0, 0))
run("turning on the spot", 200, "walk", (0, 0, 1.2))
run("sitting down", 150, "sitstand", (1.0, 0, 0))
run("getting up from the back", 300, "standup", start="lying")
