"""Calibration view: the MF90 duck hangs in the air (base held), every joint goes where the sliders say.
Angles are joint angles in degrees with 0 = servo centre (1500 us, CAD zero), like `a CH DEG` of the servo test firmware.
stdin lines: {"joints": {"left_knee": 12.5, ...}} | {"preset": "home" | "centre"}

Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/calib_sim.py [--device cuda:1]"""
import argparse
import json
import math
import os
import sys
import threading

import torch
import viser
from mjlab.viewer import ViserPlayViewer

sys.path.insert(0, os.path.dirname(__file__))
from policies import make_env, neutral_commands, stand_reset  # noqa: E402

HANG_Z = 0.30


class Holder:
    """Policy stand-in: holds the base in the air and returns the slider angles as actions."""

    def __init__(self, env):
        self.env = env
        u = env.unwrapped
        self.robot = u.scene["robot"]
        self.term = u.action_manager.get_term("joint_pos")
        self.names = [n for n in self.robot.joint_names if not n.startswith("passive")]
        self.offset = self.term._offset[0].clone()  # HOME, rad
        self.target = self.offset.clone()
        self.lock = threading.Lock()
        p = self.robot.data.root_link_pos_w[0]
        self.anchor = (p[0].item(), p[1].item())

    def control(self, msg):
        with self.lock:
            if msg.get("preset") == "home":
                self.target = self.offset.clone()
            elif msg.get("preset") == "centre":
                self.target = torch.zeros_like(self.offset)
            for name, deg in (msg.get("joints") or {}).items():
                if name in self.names:
                    self.target[self.names.index(name)] = math.radians(float(deg))

    def __call__(self, obs):
        u = self.env.unwrapped
        state = torch.zeros(1, 13, device=u.device)
        state[0, 0], state[0, 1], state[0, 2], state[0, 3] = self.anchor[0], self.anchor[1], HANG_Z, 1.0
        self.robot.write_root_state_to_sim(state)
        neutral_commands(self.env)
        self.t = getattr(self, "t", 0.0) + u.step_dt
        if self.t >= 2.0:  # how well the joints follow (servo model: they lag and sag under gravity)
            self.t = 0.0
            ids = [i for i, n in enumerate(self.robot.joint_names) if not n.startswith("passive")]
            q = self.robot.data.joint_pos[0, ids]
            err = (q - self.target).abs()
            k = int(err.argmax())
            print(f"joints: worst {self.names[k]} {math.degrees(q[k]):+.1f} deg for {math.degrees(self.target[k]):+.1f}, "
                  f"mean error {math.degrees(err.mean()):.1f} deg", flush=True)
        with self.lock:
            return ((self.target - self.offset) / self.term._scale).unsqueeze(0)


def stdin_reader(holder):
    for line in sys.stdin:
        try:
            holder.control(json.loads(line))
        except (ValueError, AttributeError, TypeError):
            print(f"bad control line: {line.strip()[:80]}", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="cuda:1")
    a = ap.parse_args()
    torch.inference_mode().__enter__()
    env, _ = make_env(device=a.device)
    stand_reset(env)
    holder = Holder(env)
    threading.Thread(target=stdin_reader, args=(holder,), daemon=True).start()
    print("calibration view ready", flush=True)
    ViserPlayViewer(env, holder, viser_server=viser.ViserServer(port=8080, label="Ducky calibration")).run()
