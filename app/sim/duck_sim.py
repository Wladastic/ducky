"""Ducky full simulation: one duck, all MF90 policies, driven by keys and buttons.
Keys (sent by Duck Menu as JSON lines on stdin): W/S forward/back, A/D turn, Q/E sideways, Shift faster.
Actions: walk, sneak, sit, stand, dance, roll, kick, push, reset (stdin {"action": ...} or the Ducky buttons in viser).
After a fall (tilt > 40 deg, or trunk less than 60 mm above his feet, for 0.5 s) he gets up by himself (StandUp policy),
then walks again; still down after 20 s (lying on something): he wriggles 2.5 s and tries again.
Objects (viser panel): walls, a corner, furniture, a step, a shoe, a bottle next to him; "Save as training start" keeps
his pose and the objects for the Props StandUp training (xgoduck_rl tasks/props.py, files in sim/standup_starts/).

Run from xgoduck_rl:  uv run python ~/local_ai/ducky/app/sim/duck_sim.py [--device cuda:1]
stdin lines: {"keys": {"w": true, "shift": false, ...}} | {"action": "sit"}"""
import argparse
import atexit
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np
import torch
import viser
from mjlab.viewer import ViserPlayViewer

sys.path.insert(0, os.path.dirname(__file__))
from nav import Map, Navigator, Sensors  # noqa: E402
from pet import TOY_COLOURS, PetMind  # noqa: E402
from policies import load_one, load_policies, make_env, neutral_commands, stand_reset  # noqa: E402
from mjlab_microduck.tasks import props as P  # noqa: E402

ACTIONS = ("walk", "sneak", "sit", "stand", "dance", "roll", "kick", "push", "reset", "look", "clearmap", "stopnav",
           "pet", "toys", "clearprops", "savestart")
# objects for the panel: label -> props.py names (a corner is two walls)
OBJECTS = {"Wall": ("wall_a",), "Corner": ("wall_a", "wall_b"), "Sofa edge (20 cm)": ("sofa",), "Cabinet (40 cm)": ("cabinet",),
           "Step (6 cm)": ("step",), "Shoe": ("shoe",), "Bottle": ("bottle",)}
SIDES = {"front": 0.0, "left": math.pi / 2, "right": -math.pi / 2, "behind": math.pi}
POLICY_OF = {"walk": "walk", "sneak": "sneak", "sit": "sitstand", "stand": "sitstand", "dance": "dance",
             "roll": "roulade", "kick": "ballkick", "standup": "standup", "wriggle": "walk"}
TIMED = {"stand": 3.0, "roll": 4.0, "kick": 3.0, "wriggle": 2.5}  # then back to walking
STANDUP_TIMEOUT = 20.0  # s, as the firmware: then wriggle (walk backwards and turn) and try again
KEY_TIMEOUT = 0.5  # s without a key message: stop (lost focus, missed key-up)
TURN_IN_ARC = False  # turn v3 turns on the spot (slowly); v2 needed small arcs
HEAD_SWEEP, SWEEP_PERIOD = 0.5, 2.0  # rad, s: head yaw sweep while navigating


class Brain:
    """Called by the viewer every step with the observations; picks the policy and its command."""

    def __init__(self, env, policies, walk_ranges):
        self.env, self.pol, self.r = env, policies, walk_ranges
        self.robot = env.unwrapped.scene["robot"]
        self.dt = env.unwrapped.step_dt
        self.mode, self.mode_time = "walk", 0.0
        self.keys, self.keys_at = {}, 0.0
        self.fallen_for = self.upright_for = 0.0
        self.ankles = [i for i, n in enumerate(self.robot.body_names) if n.split("/")[-1] in ("ankle_left", "ankle_right")]
        assert len(self.ankles) == 2, f"ankle bodies not found in {self.robot.body_names}"
        self.pending = []
        self.lock = threading.Lock()
        u = env.unwrapped
        self.sensors = Sensors(u.sim.mj_model)
        self.sensors.setup(u.sim.data.qpos[0].cpu().numpy())
        p = self.robot.data.root_link_pos_w[0].cpu().numpy()
        self.map = Map(p[0] - 6.0, p[1] - 6.0, p[0] + 10.0, p[1] + 6.0)
        # his memory: the map survives restarts (stand-in for the ESP's flash), one file per world
        self.memory = Path(__file__).parent / "memory" / f"{getattr(env, 'world_name', 'flat')}_map.npz"
        self.memory.parent.mkdir(exist_ok=True)
        if self.map.load(self.memory):
            print(f"map memory loaded: {int(self.map.occupied().sum())} obstacle / {int(self.map.free().sum())} free cells", flush=True)
        self.save_t = 0.0
        atexit.register(lambda: self.map.save(self.memory))
        self.nav = Navigator(self.map)
        self.readings = {}
        self.sense_t = self.view_t = 0.0
        self.on_view = None  # set by the viewer: draws map, path, sensor beams
        self.pet = PetMind(self, env.unwrapped.device)  # pet mode: lives on his own (pet.py)
        self.starts_saved = len(P.load_starts("ducky_v210"))

    # ── input ──
    def control(self, msg):
        with self.lock:
            if isinstance(msg.get("keys"), dict):
                self.keys = {k.lower(): bool(v) for k, v in msg["keys"].items()}
                self.keys_at = time.monotonic()
            if msg.get("action") in ACTIONS:
                self.pending.append(msg["action"])
            goal = msg.get("goto")
            if isinstance(goal, (list, tuple)) and len(goal) == 2:
                self.pending.append(("goto", float(goal[0]), float(goal[1])))
            prop = msg.get("prop")
            if isinstance(prop, dict) and prop.get("object") in OBJECTS and prop.get("side") in SIDES:
                self.pending.append(("prop", prop["object"], prop["side"], float(prop.get("gap", 0.25))))
            pol = msg.get("policy")
            if isinstance(pol, dict) and pol.get("slot") in self.pol and pol.get("task") and pol.get("checkpoint"):
                self.pending.append(("policy", pol["slot"], pol["task"], pol["checkpoint"]))

    # ── objects ──
    def place_prop(self, label, side, gap):
        """Put an object `gap` m from his centre (to its near face) on one side, relative to where he faces now."""
        u = self.env.unwrapped
        p = self.robot.data.root_link_pos_w[0]
        q = self.robot.data.root_link_quat_w[0]
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]).item(), 1 - 2 * (q[2] ** 2 + q[3] ** 2).item())
        poses = {k: torch.tensor([v], device=u.device) for k, v in P.read_poses(u).items()}
        names = OBJECTS[label]
        if label == "Wall" and "wall_a" in poses:
            names = ("wall_b",)  # the second wall
        b = yaw + SIDES[side]
        for i, name in enumerate(names):
            bb = b + i * math.pi / 2  # corner: the second wall on his left of the first
            poses[name] = torch.tensor([P.face_pose(name, p[0].item(), p[1].item(), bb, gap)], device=u.device)
        P.write_poses(u, poses)
        self.props_changed()
        print(f"object: {label} {side}, {gap:.2f} m", flush=True)

    def props_changed(self):
        d = self.env.unwrapped.sim.data
        self.sensors.mocap = (d.mocap_pos[0].cpu().numpy(), d.mocap_quat[0].cpu().numpy())

    def set_mode(self, mode):
        if mode != self.mode:
            print(f"mode: {self.mode} -> {mode}", flush=True)
        self.mode, self.mode_time = mode, 0.0

    def go_to(self, x, y):
        with self.lock:
            self.pending.append(("goto", x, y))

    def twist(self, scale=1.0):
        k = self.keys if time.monotonic() - self.keys_at < KEY_TIMEOUT else {}
        if any(k.values()) and self.nav.state != "idle":
            self.nav.stop()  # the keys take over
        if self.nav.state != "idle" and not any(k.values()):
            p = self.robot.data.root_link_pos_w[0]
            q = self.robot.data.root_link_quat_w[0]
            yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]).item(), 1 - 2 * (q[2] ** 2 + q[3] ** 2).item())
            wz = self.robot.data.root_link_ang_vel_b[0, 2].item()
            _, _, _, obst = self.readings.get("face", (None, None, None, None))
            p0 = self.readings.get("face", (None,))[0]
            face = float(np.linalg.norm(obst - p0)) if obst is not None else None
            cmd = self.nav.twist(p[0].item(), p[1].item(), yaw, wz, self.dt, face)
            if cmd is not None:
                return cmd
        fast = k.get("shift", False)
        # the turning walk ignores small yaw and sideways commands and over-turns big ones (17.11.): these
        # values give a usable turn (about 1.5-2 rad/s) and sidestep; it does not walk backwards yet
        vx = (0.35 if fast else 0.2) * k.get("w", False) - 0.15 * k.get("s", False)
        vy = 0.2 * (k.get("q", False) - k.get("e", False))
        wz = (1.5 if fast else 1.1) * (k.get("a", False) - k.get("d", False))
        if wz and not vx and not vy and TURN_IN_ARC:
            vx = 0.12  # the walk cannot turn on the spot yet: turn in a small arc
        clamp = lambda v, lo_hi: max(lo_hi[0], min(lo_hi[1], v))  # noqa: E731
        return (clamp(vx * scale, self.r.lin_vel_x), clamp(vy * scale, self.r.lin_vel_y), clamp(wz * scale, self.r.ang_vel_z))

    # ── one step ──
    def __call__(self, obs):
        with self.lock:
            pending, self.pending = self.pending, []
        for a in pending:
            if isinstance(a, tuple) and a[0] == "goto":
                self.set_mode("walk")
                self.nav.go_to(a[1], a[2])
                print(f"go to x {a[1]:+.2f} y {a[2]:+.2f}", flush=True)
                continue
            if a == "look":
                self.set_mode("walk")
                self.nav.look_around()
                continue
            if a == "clearmap":
                self.map.L[:] = 0
                self.map.seen[:] = -1
                self.map.save(self.memory)
                continue
            if a == "stopnav":
                self.nav.stop()
                continue
            if a == "pet":
                self.pet.on = not self.pet.on
                if self.pet.on:
                    if not self.pet.toys:
                        self.pet.place_things(self.sensors)
                    self.nav.stop()
                    self.pet.reset_state()
                    self.set_mode("walk")
                print(f"pet mode {'on' if self.pet.on else 'off'}", flush=True)
                continue
            if a == "toys":
                self.sensors.sync(self.env.unwrapped.sim.data.qpos[0].cpu().numpy())
                self.pet.place_things(self.sensors)
                continue
            if isinstance(a, tuple) and a[0] == "prop":
                self.place_prop(*a[1:])
                continue
            if a == "clearprops":
                P.write_poses(self.env.unwrapped, {})
                self.props_changed()
                continue
            if a == "savestart":
                path = P.save_start(self.env.unwrapped, spec="ducky_v210")
                self.starts_saved = len(P.load_starts("ducky_v210"))
                print(f"training start saved: {path.name} ({self.starts_saved} in total)", flush=True)
                continue
            if isinstance(a, tuple):  # swap the network of one skill
                _, slot, task, ckpt = a
                try:
                    self.pol[slot] = load_one(self.env, task, ckpt, device=self.env.unwrapped.device)
                    print(f"policy {slot}: {ckpt}", flush=True)
                except Exception as e:  # keep the old one
                    print(f"policy {slot} not loaded: {type(e).__name__}: {e}", flush=True)
                continue
            if a == "reset":
                kept = P.read_poses(self.env.unwrapped)
                stand_reset(self.env)
                P.write_poses(self.env.unwrapped, {k: torch.tensor([v], device=self.env.unwrapped.device) for k, v in kept.items()})
                self.props_changed()
                self.set_mode("walk")
            elif a == "push":
                v = self.robot.data.root_link_vel_w.clone() if hasattr(self.robot.data, "root_link_vel_w") else None
                ang = torch.rand(1).item() * 2 * math.pi
                vel = torch.zeros(1, 6, device=self.env.unwrapped.device)
                if v is not None:
                    vel[:] = v
                vel[0, 0] += 0.9 * math.cos(ang)  # a proper shove: often enough to knock him over
                vel[0, 1] += 0.9 * math.sin(ang)
                self.robot.write_root_link_velocity_to_sim(vel)
            elif a == "stand":
                self.set_mode("stand" if self.mode == "sit" else "walk")
            elif self.mode != "standup":
                self.set_mode(a)
        g = self.robot.data.projected_gravity_b[0]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -g[2].item()))))
        z = self.robot.data.root_link_pos_w[0, 2].item()
        # trunk above his feet: about 0.10 m standing, near 0 lying. Not the height above the world floor: lying on a
        # shoe or a box he is high up but down all the same (19.11.: he lay on a shoe in the flat and never got up)
        lift = z - self.robot.data.body_link_pos_w[0, self.ankles, 2].min().item()
        self.mode_time += self.dt
        # get up after a fall (hysteresis), not during the roll (tips over on purpose) or sitting (low on purpose);
        # a shove can leave him half down (about 48 deg, 75 mm), so low counts as fallen too
        down = tilt > 40 or lift < 0.06
        self.fallen_for = self.fallen_for + self.dt if down else 0.0
        if self.mode not in ("standup", "roll", "sit", "stand", "wriggle") and self.fallen_for > 0.5:
            self.set_mode("standup")
        if self.mode == "standup":
            self.upright_for = self.upright_for + self.dt if (tilt < 12 and lift > 0.085) else 0.0
            if self.upright_for > 1.0:
                self.set_mode("walk")
            elif self.mode_time > STANDUP_TIMEOUT:
                print(f"standup: still down after {STANDUP_TIMEOUT:.0f} s (tilt {tilt:.0f} deg, trunk {lift * 1000:.0f} mm above "
                      f"the feet, {z * 1000:.0f} mm above the floor): wriggle, then try again", flush=True)
                self.set_mode("wriggle")
        if self.mode in TIMED and self.mode_time > TIMED[self.mode]:
            self.set_mode("walk")
        # distance sensors and map at 10 Hz, drawing at 2 Hz
        self.sense_t += self.dt
        if self.sense_t >= 0.1:
            self.sense_t = 0.0
            self.readings = self.sensors.read(self.env.unwrapped.sim.data.qpos[0].cpu().numpy())
            if self.mode not in ("roll", "standup"):  # a tumbling duck maps nonsense
                self.map.update(self.readings)
        self.map.now += self.dt
        self.save_t += self.dt
        if self.save_t >= 60.0:  # like the ESP: write now and then, not all the time
            self.save_t = 0.0
            self.map.save(self.memory)
        self.view_t += self.dt
        if self.view_t >= 0.5 and self.on_view is not None:
            self.view_t = 0.0
            self.on_view(self)
        cmd = {"walk": self.twist(), "sneak": self.twist(0.6), "sit": (1.0, 0.0, 0.0), "wriggle": (-0.15, 0.0, 1.2)}.get(self.mode, (0.0, 0.0, 0.0))
        pet_head = None
        keys = self.keys if time.monotonic() - self.keys_at < KEY_TIMEOUT else {}
        if self.pet.on and self.mode == "walk" and self.nav.state == "idle" and not any(keys.values()):
            cmd = self.pet.step(self.dt, self.readings, self.sensors)
            pet_head = self.pet.head.copy()
        self.log_t = getattr(self, "log_t", 0.0) + self.dt
        if self.log_t >= 2.0:
            self.log_t = 0.0
            p = self.robot.data.root_link_pos_w[0]
            print(f"state: {self.mode}, x {p[0].item():+.2f} y {p[1].item():+.2f} m, z {z * 1000:.0f} mm, tilt {tilt:.0f} deg, "
                  f"command {tuple(round(c, 2) for c in cmd)}, nav {self.nav.state} {self.nav.message}, map {int(self.map.occupied().sum())} occupied / "
                  f"{int(self.map.free().sum())} free cells, face obstacle {self.readings.get('face', (0, 0, None, None))[3] is not None}"
                  + (f", pet {self.pet.mode} energy {self.pet.energy:.2f}" if self.pet.on else ""), flush=True)
        neutral_commands(self.env, cmd)
        if pet_head is not None:
            u = self.env.unwrapped
            if "head_pose" in u.command_manager.active_terms:
                u.command_manager.get_term("head_pose")._command[:] = torch.as_tensor(pet_head, device=u.device)
        if self.mode == "walk" and self.nav.state == "go" and self.nav.reason == "walk":
            # sweep the head while going somewhere: the face sensor then maps the walls beside and ahead of him
            # (the walk was trained with head commands; +-0.5 rad costs it nothing, calibrate_walk.py 17.11.)
            u = self.env.unwrapped
            if "head_pose" in u.command_manager.active_terms:
                self.sweep_t = getattr(self, "sweep_t", 0.0) + self.dt
                u.command_manager.get_term("head_pose")._command[:, 2] = HEAD_SWEEP * math.sin(2 * math.pi * self.sweep_t / SWEEP_PERIOD)
        return self.pol[POLICY_OF[self.mode]](obs)


class DuckyViewer(ViserPlayViewer):
    def __init__(self, env, brain, **kw):
        super().__init__(env, brain, **kw)
        self.brain = brain

    def setup(self):
        super().setup()
        server = self._server
        if hasattr(self._scene, "camera_tracking_enabled"):
            self._scene.camera_tracking_enabled = False  # world coordinates, so map and clicks line up
        p = self.brain.robot.data.root_link_pos_w[0].cpu().numpy()

        @server.on_client_connect
        def _(client):
            client.camera.position = (float(p[0]) + 4.0, float(p[1]) - 6.0, 7.0)
            client.camera.look_at = (float(p[0]) + 4.0, float(p[1]), 0.0)

        @server.scene.on_click()
        def _(event):
            o, d = np.asarray(event.ray_origin), np.asarray(event.ray_direction)
            if d[2] < -1e-3:
                hit = o + d * (-o[2] / d[2])
                self.brain.go_to(float(hit[0]), float(hit[1]))

        self.brain.on_view = self.draw
        gui = server.gui
        with gui.add_folder("Map", order=-0.5):
            gui.add_markdown("Click on the floor: he walks there over his own map. Blue = what he thinks is a wall or "
                             "furniture, light = seen free.")
            group = gui.add_button_group("", options=["Look around", "Stop", "Clear map"])
            group.on_click(lambda e: self.brain.control({"action": {"Look around": "look", "Stop": "stopnav",
                                                                    "Clear map": "clearmap"}[e.target.value]}))
            for name, label, on in (("face", "Face sensor", True), ("chest", "Chest sensor, 35° down (later)", False),
                                    ("back", "Back sensor (later)", False)):
                box = gui.add_checkbox(label, initial_value=on)
                box.on_update(lambda e, n=name: self.brain.sensors.enabled.__setitem__(n, bool(e.target.value)))
            self.show_3d = gui.add_checkbox("Map overlay in 3D", initial_value=False)
            self.nav_status = gui.add_markdown("")
        with gui.add_folder("Pet mode", order=-0.75):
            gui.add_markdown("He lives on his own: fools around, explores (pet policy: ToF + camera), plays with toys, "
                             "greets the person, sleeps when tired. Coloured dots = toys, the tall one = a person. "
                             "Toys he has seen go onto his map (yellow, green once played with).")
            group = gui.add_button_group("", options=["Pet mode on/off", "New toys"])
            group.on_click(lambda e: self.brain.control({"action": "pet" if e.target.value.startswith("Pet") else "toys"}))
            self.pet_status = gui.add_markdown("")
            self.map_image = gui.add_image(np.zeros((300, 400, 3), np.uint8), label="His map (north up)", format="png")
        with gui.add_folder("Objects", order=-0.25):
            gui.add_markdown("Put walls, furniture or small things next to him (relative to where he faces), push him "
                             "into them, and when he lies somewhere awkward: **Save as training start**. The Props StandUp "
                             "training then also starts from there (only the objects placed here are saved, not the flat's walls).")
            obj = gui.add_dropdown("Object", options=list(OBJECTS), initial_value="Wall")
            side = gui.add_dropdown("Side", options=list(SIDES), initial_value="front")
            gap = gui.add_slider("Gap (m)", min=0.05, max=0.8, step=0.01, initial_value=0.25)
            group = gui.add_button_group("", options=["Place", "Remove all"])
            group.on_click(lambda e: self.brain.control(
                {"prop": {"object": obj.value, "side": side.value, "gap": gap.value}} if e.target.value == "Place"
                else {"action": "clearprops"}))
            save = gui.add_button("Save as training start")
            save.on_click(lambda e: self.brain.control({"action": "savestart"}))
            self.starts_status = gui.add_markdown("")
        with gui.add_folder("Ducky", order=-1):
            gui.add_markdown("**W/S** forward/back · **A/D** turn · **Q/E** sideways · **Shift** faster  \n"
                             "(keys from the Duck Menu window)")
            for row in (("walk", "sneak", "dance"), ("sit", "stand", "roll"), ("kick", "push", "reset")):
                group = gui.add_button_group("", options=[r.capitalize() for r in row])
                group.on_click(lambda e: self.brain.control({"action": e.target.value.lower()}))


    def map_picture(self, brain):
        """Top view of his map: grey unknown, light free, blue obstacles, green path, orange goal, red duck + heading."""
        m = brain.map
        img = np.full((m.nx, m.ny, 3), (55, 58, 66), np.uint8)
        img[m.free()] = (205, 220, 250)
        img[m.occupied()] = (30, 90, 255)
        def px(x, y):
            return int((x - m.x0) / 0.05), int((y - m.y0) / 0.05)
        def dot(i, j, r, col):
            img[max(0, i - r):i + r + 1, max(0, j - r):j + r + 1] = col
        for x, y in (brain.nav.path or []):
            i, j = px(x, y)
            if m.inside(i, j):
                img[i, j] = (40, 200, 80)
        if brain.nav.goal:
            i, j = px(*brain.nav.goal)
            if m.inside(i, j):
                dot(i, j, 2, (255, 140, 0))
        p = brain.robot.data.root_link_pos_w[0].cpu().numpy()
        q = brain.robot.data.root_link_quat_w[0].cpu().numpy()
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        i, j = px(p[0], p[1])
        for k in range(1, 9):  # heading
            a, b = px(p[0] + 0.05 * k * math.cos(yaw), p[1] + 0.05 * k * math.sin(yaw))
            if m.inside(a, b):
                img[a, b] = (230, 40, 40)
        if m.inside(i, j):
            dot(i, j, 1, (230, 40, 40))
        for t in brain.pet.things:  # what he found
            ti, tj = px(t["x"], t["y"])
            if m.inside(ti, tj):
                dot(ti, tj, 2, (60, 200, 80) if t["played"] else (250, 210, 40))
        # crop to what he knows (plus the duck and the goal), 4:3, then scale to 400 x 300
        known = m.free() | m.occupied()
        ii, jj = np.nonzero(known)
        xs = list(ii) + [i]
        ys = list(jj) + [j]
        if brain.nav.goal:
            gi, gj = px(*brain.nav.goal)
            xs.append(gi)
            ys.append(gj)
        pad = 10  # 0.5 m
        i0, i1 = max(0, min(xs) - pad), min(m.nx, max(xs) + pad + 1)
        j0, j1 = max(0, min(ys) - pad), min(m.ny, max(ys) + pad + 1)
        w, h = max(i1 - i0, 60), max(j1 - j0, 45)  # at least 3 x 2.25 m
        if w * 3 < h * 4:
            w = h * 4 // 3
        else:
            h = w * 3 // 4
        ci, cj = (i0 + i1) // 2, (j0 + j1) // 2
        i0, j0 = max(0, min(m.nx - w, ci - w // 2)), max(0, min(m.ny - h, cj - h // 2))
        crop = img[i0:i0 + w, j0:j0 + h]
        crop = np.transpose(crop, (1, 0, 2))[::-1]  # x right, y up
        rows = (np.arange(300) * crop.shape[0] / 300).astype(int)
        cols = (np.arange(400) * crop.shape[1] / 400).astype(int)
        return np.ascontiguousarray(crop[rows][:, cols])

    def draw(self, brain):
        scene = self._server.scene
        self.map_image.image = self.map_picture(brain)
        if self.show_3d.value:
            occ = brain.map.points(brain.map.occupied(), 0.03)
            free = brain.map.points(brain.map.free(), 0.005)
            if len(occ):
                scene.add_point_cloud("/map/occupied", occ, colors=(30, 90, 255), point_size=0.05, point_shape="square")
            if len(free):
                scene.add_point_cloud("/map/free", free, colors=(200, 220, 255), point_size=0.035, point_shape="square")
        else:
            for name in ("/map/occupied", "/map/free"):
                scene.add_point_cloud(name, np.zeros((0, 3), np.float32), colors=(0, 0, 0))
        nav = brain.nav
        if nav.path:
            pts = np.array([(x, y, 0.04) for x, y in nav.path], np.float32)
            if len(pts) >= 2:
                scene.add_line_segments("/map/path", np.stack([pts[:-1], pts[1:]], 1), colors=(40, 200, 80), line_width=3.0)
        else:
            scene.add_line_segments("/map/path", np.zeros((0, 2, 3), np.float32), colors=(40, 200, 80))
        if nav.goal:
            scene.add_point_cloud("/map/goal", np.array([[nav.goal[0], nav.goal[1], 0.05]], np.float32), colors=(255, 120, 0),
                                  point_size=0.12)
        beams = []
        for name, (p0, v, dist, _) in brain.readings.items():
            if p0 is not None:
                beams.append([p0, p0 + v * (dist if dist is not None else 1.2)])
        if beams:
            scene.add_line_segments("/map/beams", np.asarray(beams, np.float32), colors=(255, 60, 60), line_width=2.0)
        self.nav_status.content = f"**{nav.state}** {nav.message}"
        pet = brain.pet
        if pet.toys:
            scene.add_point_cloud("/pet/toys", np.array([(x, y, r) for x, y, r, _ in pet.toys], np.float32),
                                  colors=np.array([TOY_COLOURS[c] for *_, c in pet.toys], np.uint8), point_size=0.07)
        if pet.person:
            scene.add_point_cloud("/pet/person", np.array([(pet.person[0], pet.person[1], z) for z in np.linspace(0.02, 0.9, 12)],
                                                          np.float32), colors=(230, 180, 140), point_size=0.12)
        if pet.things:
            scene.add_point_cloud("/pet/memory", np.array([(t["x"], t["y"], 0.12) for t in pet.things], np.float32),
                                  colors=np.array([(60, 200, 80) if t["played"] else (250, 210, 40) for t in pet.things], np.uint8),
                                  point_size=0.05, point_shape="diamond")
        self.starts_status.content = f"{brain.starts_saved} training starts saved"
        self.pet_status.content = (f"**{pet.mode}** · energy {pet.energy:.2f} · joy {pet.joy:.2f} · found {len(pet.things)} toys"
                                   if pet.on else "off")


def stdin_reader(brain):
    for line in sys.stdin:
        try:
            brain.control(json.loads(line))
        except (ValueError, AttributeError):
            print(f"bad control line: {line.strip()[:80]}", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="cuda:1")
    ap.add_argument("--world", default="flat", choices=("flat", "apartment"))
    a = ap.parse_args()
    torch.inference_mode().__enter__()
    # the Ducky as built (weighed, V2.10 case), like the saved starts; objects parked until placed
    env, walk_ranges = make_env(device=a.device, world=a.world, props=True, back="ducky")
    env.world_name = a.world
    policies = load_policies(env, device=a.device)
    stand_reset(env)
    brain = Brain(env, policies, walk_ranges)
    threading.Thread(target=stdin_reader, args=(brain,), daemon=True).start()
    print("ducky sim ready", flush=True)
    DuckyViewer(env, brain, viser_server=viser.ViserServer(port=8080, label="Ducky")).run()
