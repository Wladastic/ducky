import argparse
import json
import math
import os
import sys
import threading

import numpy as np
import torch
import viser
from mjlab.viewer import ViserPlayViewer

sys.path.insert(0, os.path.dirname(__file__))
from nav import Sensors  # noqa: E402
from policies import make_env, neutral_commands, stand_reset  # noqa: E402

HANG_Z = 0.30


def tilt_from_gravity(g):
    n = math.sqrt(sum(c * c for c in g)) or 1.0
    gx, gy, gz = (c / n for c in g)
    ax, ay, az = -gy, gx, 0.0
    s = math.sqrt(ax * ax + ay * ay)
    c = max(-1.0, min(1.0, -gz))
    if s < 1e-6:
        return (1.0, 0.0, 0.0, 0.0) if c > 0 else (0.0, 1.0, 0.0, 0.0)
    half = math.acos(c) / 2
    k = math.sin(half) / s
    return (math.cos(half), ax * k, ay * k, az * k)


class Holder:

    def __init__(self, env):
        self.env = env
        u = env.unwrapped
        self.robot = u.scene["robot"]
        self.term = u.action_manager.get_term("joint_pos")
        self.names = [n for n in self.robot.joint_names if not n.startswith("passive")]
        self.offset = self.term._offset[0].clone()
        self.target = self.offset.clone()
        self.lock = threading.Lock()
        p = self.robot.data.root_link_pos_w[0]
        self.anchor = (p[0].item(), p[1].item())
        self.quat = (1.0, 0.0, 0.0, 0.0)
        self.tof_mm = None
        self.server = None
        self.viewer = None
        self.sensors = Sensors(u.sim.mj_model)
        self.sensors.setup(u.sim.data.qpos[0].cpu().numpy())
        self.face = next(t for t in self.sensors.tofs if t.name == "face")
        self.beam_t = 0.0

    def control(self, msg):
        with self.lock:
            m = msg.get("mirror")
            if m:
                self.quat = tilt_from_gravity(m["gravity"])
                self.tof_mm = m.get("tof")
                msg = {"joints": {k: v for k, v in (m.get("joints") or {}).items()}}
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
        state[0, 0], state[0, 1], state[0, 2] = self.anchor[0], self.anchor[1], HANG_Z
        state[0, 3:7] = torch.tensor(self.quat, device=u.device)
        self.robot.write_root_state_to_sim(state)
        neutral_commands(self.env)
        self.t = getattr(self, "t", 0.0) + u.step_dt
        if self.t >= 2.0:
            self.t = 0.0
            ids = [i for i, n in enumerate(self.robot.joint_names) if not n.startswith("passive")]
            q = self.robot.data.joint_pos[0, ids]
            err = (q - self.target).abs()
            k = int(err.argmax())
            print(f"joints: worst {self.names[k]} {math.degrees(q[k]):+.1f} deg for {math.degrees(self.target[k]):+.1f}, "
                  f"mean error {math.degrees(err.mean()):.1f} deg", flush=True)
        self.beam_t += u.step_dt
        if self.server is not None and self.tof_mm is not None and self.beam_t >= 0.1:
            self.beam_t = 0.0
            self.draw_beam(u.sim.data.qpos[0].cpu().numpy())
        with self.lock:
            return ((self.target - self.offset) / self.term._scale).unsqueeze(0)

    def draw_beam(self, qpos):
        s, t = self.sensors, self.face
        s.sync(qpos)
        R = s.d.xmat[t.body_id].reshape(3, 3)
        p = s.d.xpos[t.body_id] + R @ t.pos
        v = R @ t.dir
        hit = self.tof_mm is not None and self.tof_mm >= 0
        end = p + v * (self.tof_mm / 1000.0 if hit else t.max_range)
        off = getattr(getattr(self.viewer, "_scene", None), "_scene_offset", None)
        if off is not None:
            p, end = p + np.asarray(off), end + np.asarray(off)
        self.server.scene.add_line_segments("/tof/face", np.array([[p, end]], np.float32),
                                            colors=(255, 50, 50) if hit else (170, 170, 170), line_width=3.0)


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
    server = viser.ViserServer(port=8080, label="Ducky calibration")
    holder.server = server
    holder.viewer = ViserPlayViewer(env, holder, viser_server=server)
    holder.viewer.run()
