"""Pet mode for the full simulation (19.11.): Ducky lives on his own in the flat, like the trunk firmware's brain
(firmware/trunk/brain.h): idle tricks, exploring with the pet policy (claude-lab/xgoduck-explorer, ToF +
camera detections -> forward, turn, head yaw), playing with toys, greeting people, sleeping when tired.

Toys and a person stand in the flat as markers (no physics: he may nudge through them). The head camera is modelled
like the head board's detector: 66 deg wide, 10 Hz, toys (vivid colours) and person (skin), blocked by walls and
furniture (MuJoCo rays), misses and noise. What he finds goes onto his map: a toy he has seen is drawn at the place
he estimates from its apparent size (his memory, kept across restarts with the map)."""
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np
import torch

EXPLORER = Path.home() / "local_ai/claude-lab/xgoduck-explorer"
sys.path.insert(0, str(EXPLORER))
FOV, CAM_PERIOD = math.radians(33), 0.1
TOY_COLOURS = [(255, 60, 60), (60, 200, 80), (60, 120, 255), (255, 200, 40), (220, 80, 220), (255, 140, 30)]
MODES = ("idle", "explore", "play", "greet", "sleep")


def newest_pet_checkpoint():
    runs = sorted(EXPLORER.glob("runs/*_pet/pet_*.pt"), key=lambda p: (p.parent.name, int(p.stem.split("_")[1])))
    return runs[-1] if runs else None


class PetMind:
    def __init__(self, brain, device):
        from train_explorer import Agent
        self.b, self.dev = brain, device
        self.on = False
        ck = newest_pet_checkpoint()
        self.agent = None
        if ck is not None:
            sd = torch.load(ck, map_location="cpu")
            self.agent = Agent(sd["obs_dim"], sd["act_dim"])
            self.agent.load_state_dict(sd["agent"])
            self.agent.eval()
            print(f"pet policy: {ck.parent.name}/{ck.name}", flush=True)
        self.rng = np.random.default_rng()
        self.toys, self.person = [], None   # (x, y, r, colour index) / (x, y)
        self.memory = brain.memory.with_name(brain.memory.stem.replace("_map", "") + "_things.json")
        self.things = json.loads(self.memory.read_text()) if self.memory.exists() else []  # what he has found
        self.reset_state()

    def reset_state(self):
        self.mode, self.mode_t, self.mode_len = "idle", 0.0, 6.0
        self.energy, self.joy, self.bored = 1.0, 0.6, [0.0, 0.0]
        self.tof = np.zeros((12, 4), np.float32)
        self.tof[:, 0] = 1.2
        self.cam = np.zeros((2, 4), np.float32)
        self.cam[:, 3] = 3.0
        self.cam_t = 0.0
        self.cmd = np.zeros(3, np.float32)
        self.trick, self.trick_t = -1, 0.0
        self.head = np.zeros(4, np.float32)
        self.visited = set()
        self.say = ""

    # ── the world ──
    def place_things(self, sensors):
        """6 toys and one person on free floor near where he has been (rays from above must hit the floor)."""
        m, d = sensors.m, sensors.d
        p = self.b.robot.data.root_link_pos_w[0].cpu().numpy()
        geomid = np.zeros(1, np.int32)
        self.toys, tries = [], 0
        while len(self.toys) < 6 and tries < 400:
            tries += 1
            x, y = p[0] + self.rng.uniform(-4, 6), p[1] + self.rng.uniform(-4, 4)
            dist = mujoco.mj_ray(m, d, np.array([x, y, 1.5]), np.array([0, 0, -1.0]), None, 1, -1, geomid)
            if dist > 0 and 1.5 - dist < 0.01 and math.hypot(x - p[0], y - p[1]) > 0.6:
                if all(math.hypot(x - t[0], y - t[1]) > 0.5 for t in self.toys):
                    self.toys.append((x, y, float(self.rng.uniform(0.02, 0.05)), len(self.toys) % len(TOY_COLOURS)))
        for _ in range(200):
            x, y = p[0] + self.rng.uniform(-3, 5), p[1] + self.rng.uniform(-3, 3)
            dist = mujoco.mj_ray(m, d, np.array([x, y, 1.5]), np.array([0, 0, -1.0]), None, 1, -1, geomid)
            if dist > 0 and 1.5 - dist < 0.01 and math.hypot(x - p[0], y - p[1]) > 1.0:
                self.person = (x, y)
                break
        self.visited = set()

    def _blocked(self, sensors, a, b):
        m, d = sensors.m, sensors.d
        v = b - a
        L = float(np.linalg.norm(v))
        hit = sensors._cast(a, v / L, L)
        return hit is not None and hit < L - 0.06

    def camera(self, sensors, pos, yaw):
        """Detector frame: per class the biggest thing in view -> seen, bearing (rad, + = left), size (rad)."""
        out = [None, None]
        things = [(t[0], t[1], t[2], 0) for t in self.toys]
        if self.person:
            things.append((self.person[0], self.person[1], 0.08, 1))
        for x, y, r, k in things:
            rel = np.array([x - pos[0], y - pos[1]])
            dist = max(float(np.linalg.norm(rel)), 0.05)
            bearing = (math.atan2(rel[1], rel[0]) - yaw + math.pi) % (2 * math.pi) - math.pi
            size = 2 * r / dist
            if abs(bearing) > FOV or size < 0.08 or self.rng.random() < 0.1:
                continue
            if self._blocked(sensors, pos, np.array([x, y, r * 1.5])):
                continue
            b = bearing + self.rng.normal(0, 0.03)
            s = size * (1 + 0.1 * self.rng.normal())
            if out[k] is None or s > out[k][1]:
                out[k] = (b, s, (x, y))
        return out

    # ── one control step (called by the Brain at the policy rate) ──
    def step(self, dt, readings, sensors):
        """Returns (vx, vy, wz) and fills self.head (head command deltas)."""
        rb = self.b.robot
        p = rb.data.root_link_pos_w[0].cpu().numpy()
        q = rb.data.root_link_quat_w[0].cpu().numpy()
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        head_yaw = float(self.head[2])  # the commanded head yaw (the walk follows it closely)
        wz = rb.data.root_link_ang_vel_b[0, 2].item()
        # sensors at 10 Hz
        self.cam_t += dt
        self.tof[:, 2] += dt
        self.cam[:, 3] += dt
        for k in range(2):
            self.bored[k] = max(self.bored[k] - dt / 40.0, 0.0)
        if self.cam_t >= CAM_PERIOD:
            self.cam_t = 0.0
            face = readings.get("face")
            dist = face[2] if face is not None else None
            self.tof[1:] = self.tof[:-1].copy()
            self.tof[0] = (1.2 if dist is None else min(dist, 1.2), 0.0 if dist is None else 1.0, 0.0, head_yaw)
            cam_pos = face[0] if face is not None else p + np.array([0, 0, 0.15])
            for k, det in enumerate(self.camera(sensors, cam_pos, yaw + head_yaw)):
                if det is None:
                    continue
                b, s, true_xy = det
                self.cam[k] = (b, s, 1.0, 0.0)
                if k == 0:
                    self.remember(cam_pos, yaw + head_yaw + b, s, true_xy)
        self.energy = float(np.clip(self.energy + dt * (0.012 if self.mode == "sleep" else -0.0025 if self.mode in ("explore", "play") else -0.0006), 0, 1))
        self.mode_t += dt
        self.say = ""
        cmd = (0.0, 0.0, 0.0)
        self.head[:] = 0
        if self.mode == "idle":
            cmd = self.idle(dt)
            if self.mode_t > self.mode_len and self.trick < 0:
                self.enter("sleep" if self.energy < 0.2 else "explore", 120 if self.energy < 0.2 else self.rng.uniform(30, 90))
        elif self.mode == "explore":
            cmd = self.explore(head_yaw, wz)
            seen = lambda k: self.cam[k, 3] < 0.3  # noqa: E731
            # a toy or the person in view that he is not bored of: go there (simple steering on the camera bearing;
            # the learned pet policy explores but did not learn to approach, 19.11.)
            for k in (0, 1):
                if seen(k) and self.bored[k] < 0.3 and self.cam[k, 1] < (0.45 if k == 0 else 0.25):
                    cmd = self.approach(k, readings)
            if seen(0) and self.cam[0, 1] > 0.45 and abs(self.cam[0, 0]) < 0.4 and self.bored[0] < 0.3:
                self.bored[0] = 1.0
                self.joy = min(self.joy + 0.15, 1.0)
                self.enter("play", 3.5, "happy")
                self.mark_visited(p)
            elif seen(1) and self.cam[1, 1] > 0.25 and abs(self.cam[1, 0]) < 0.3 and self.bored[1] < 0.3:
                self.bored[1] = 1.0
                self.enter("greet", 3.0, "greet")
            elif self.mode_t > self.mode_len or self.energy < 0.15:
                self.enter("idle", self.rng.uniform(6, 15))
        elif self.mode == "play":
            pk = max(math.sin(self.mode_t * 7.0), 0.0)
            self.head[:] = (0.35 * pk, -0.3 * pk, 0, 0)
            cmd = (0.0, 0.0, 1.0 if 2.2 < self.mode_t < 3.0 else 0.0)
            if self.mode_t > self.mode_len:
                self.enter("explore", self.rng.uniform(20, 60))
        elif self.mode == "greet":
            nod = 0.15 * math.sin(self.mode_t * 8) if 1.2 < self.mode_t < 2.2 else 0.0
            self.head[:] = (-0.25, 0.35 + nod, 0, 0)
            if self.mode_t > self.mode_len:
                self.enter("explore", self.rng.uniform(20, 60))
        elif self.mode == "sleep":
            self.head[:] = (0.25, -0.2, 0, 0)
            if self.energy > 0.85 and self.mode_t > self.mode_len:
                self.enter("idle", 6.0, "greet")
        return cmd

    def enter(self, mode, length, say=""):
        self.mode, self.mode_t, self.mode_len, self.trick = mode, 0.0, float(length), -1
        if say:
            self.say = say
        print(f"pet: {mode} (energy {self.energy:.2f}, joy {self.joy:.2f}){' says ' + say if say else ''}", flush=True)

    def idle(self, dt):
        """Fooling around: look around, tilt the head, peck, wiggle, bob; a pause of 1.5-4 s between tricks."""
        if self.trick < 0:
            self.trick_t -= dt
            if self.trick_t <= 0:
                self.trick, self.trick_t = int(self.rng.integers(0, 5)), 0.0
            return (0.0, 0.0, 0.0)
        self.trick_t += dt
        t, cmd, ends = self.trick_t, (0.0, 0.0, 0.0), 0.0
        if self.trick == 0:  # look around
            self.head[:] = (0, 0.1, 0.7 * math.sin(t * 2.0), 0)
            ends = 3.2
        elif self.trick == 1:  # tilt the head
            self.head[:] = (0, 0.15, 0, 0.25 if t < 1.0 else -0.25 if t < 2.0 else 0)
            ends = 2.6
        elif self.trick == 2:  # peck at the floor
            pk = max(math.sin(t * 6.0), 0.0)
            self.head[:] = (0.35 * pk, -0.3 * pk, 0, 0)
            ends = 2.1
        elif self.trick == 3:  # wiggle
            cmd = (0.0, 0.0, 1.0 if t < 0.7 else -1.0 if t < 1.4 else 0.0)
            ends = 1.8
        else:  # hums a little bob
            self.head[:] = (0.1 * math.sin(t * 11.5), 0.0, 0.25 * math.sin(t * 5.75), 0.1 * math.sin(t * 5.75))
            ends = 4.0
        if t > ends:
            self.trick, self.trick_t = -1, float(self.rng.uniform(1.5, 4.0))
        return cmd

    def approach(self, k, readings):
        """Turn to the thing's bearing and walk to it; stop and back off a little when the ToF says too close."""
        b = float(self.cam[k, 0])
        face = readings.get("face")
        near = face is not None and face[3] is not None and float(np.linalg.norm(face[3] - face[0])) < 0.12
        self.head[2] = float(np.clip(b, -0.6, 0.6)) * 0.5  # keep looking at it
        if near and k == 1:
            return (0.0, 0.0, 0.0)
        wz = float(np.clip(2.5 * b, -1.2, 1.2))
        return (0.2 if abs(b) < 0.35 else 0.0, 0.0, wz if abs(b) > 0.08 else 0.0)

    def explore(self, head_yaw, wz):
        if self.agent is None:
            return (0.0, 0.0, 0.0)
        tof = self.tof
        feats = np.stack([tof[:, 0] / 1.2, tof[:, 1], np.minimum(tof[:, 2], 3.0) / 3.0, np.sin(tof[:, 3]), np.cos(tof[:, 3])], 1).ravel()
        extra = [self.cmd[0] / 0.25, self.cmd[1] / 1.2, self.cmd[2] / 0.6, head_yaw / 0.6, wz / 1.2]
        cam = []
        for k in range(2):
            seen = float(self.cam[k, 3] < 0.15)
            cam += [seen, self.cam[k, 0] / FOV, min(self.cam[k, 1], 1.5), min(self.cam[k, 3], 3.0) / 3.0, self.bored[k]]
        obs = torch.tensor(np.concatenate([feats, extra, cam]), dtype=torch.float32)[None]
        with torch.no_grad():
            a = self.agent.act(obs)[0].numpy()
        self.cmd[:] = (a[0] * 0.25 if a[0] > 0 else a[0] * 0.15, a[1] * 1.2, a[2] * 0.6)
        self.head[2] = self.cmd[2]
        return (float(self.cmd[0]), 0.0, float(self.cmd[1]))

    # ── memory ──
    def remember(self, cam_pos, bearing, size, true_xy, toy_r=0.035):
        """A toy seen: estimated place from its apparent size (he assumes toys are about 7 cm), merged with what he knows."""
        dist = 2 * toy_r / max(size, 1e-3)
        est = (float(cam_pos[0] + dist * math.cos(bearing)), float(cam_pos[1] + dist * math.sin(bearing)))
        for t in self.things:
            if math.hypot(t["x"] - est[0], t["y"] - est[1]) < 0.4:
                n = t["seen"] = t["seen"] + 1
                t["x"] += (est[0] - t["x"]) / n
                t["y"] += (est[1] - t["y"]) / n
                return
        self.things.append({"kind": "toy", "x": est[0], "y": est[1], "seen": 1, "played": False})
        print(f"pet: found a toy, about x {est[0]:+.2f} y {est[1]:+.2f}", flush=True)
        self.save()

    def mark_visited(self, p):
        for t in self.things:
            if math.hypot(t["x"] - p[0], t["y"] - p[1]) < 0.5:
                t["played"] = True
        self.save()

    def save(self):
        self.memory.write_text(json.dumps(self.things))
