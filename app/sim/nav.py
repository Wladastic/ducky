import math

import mujoco
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

RES = 0.05
L_FREE, L_OCC, L_MIN, L_MAX = -0.4, 0.85, -2.0, 3.5
HARD = 0.08
CLEAR = 0.35
WALL_COST = 6.0
FLOOR_Z = 0.04
TURN = 1.2
ARC_VX = 0.15
WALK_VX = 0.2
SPIN_START, SPIN_STOP = 1.2, 0.5


class ToF:
    def __init__(self, name, body_id, pos, direction, max_range=1.2, fov_deg=25.0, noise=0.004):
        self.name, self.body_id = name, body_id
        self.pos, self.dir = np.asarray(pos, float), np.asarray(direction, float) / np.linalg.norm(direction)
        self.max_range, self.noise = max_range, noise
        a = math.radians(fov_deg / 2)
        up = np.array([0.0, 0.0, 1.0]) if abs(self.dir[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        s = np.cross(self.dir, up)
        s /= np.linalg.norm(s)
        u = np.cross(s, self.dir)
        self.rays = [self.dir] + [math.cos(a) * self.dir + math.sin(a) * v for v in (s, -s, u, -u)]
        self.last = (None, None, None)


class Sensors:
    def __init__(self, model: mujoco.MjModel):
        self.m = model
        self.d = mujoco.MjData(model)
        body = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n)  # noqa: E731
        trunk = body("robot/trunk_base")
        self.robot_root = model.body_rootid[trunk]
        self.trunk = trunk
        self.head = body("robot/jaw_soft")
        self.rng = np.random.default_rng(0)
        self.tofs = []
        self.enabled = {"face": True, "chest": False, "back": False}

    def setup(self, qpos):
        self.sync(qpos)
        tof_site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, "robot/tof")
        Rh = self.d.xmat[self.head].reshape(3, 3)
        Rt = self.d.xmat[self.trunk].reshape(3, 3)
        fwd_world = Rt[:, 0]
        face_dir = Rh.T @ fwd_world
        face_pos = self.m.site_pos[tof_site] if tof_site >= 0 else np.zeros(3)
        self.tofs = [
            ToF("face", self.head, face_pos, face_dir),
            ToF("chest", self.trunk, (0.036, 0.0, -0.03), (math.cos(math.radians(35)), 0.0, -math.sin(math.radians(35)))),
            ToF("back", self.trunk, (-0.066, 0.0, -0.02), (-1.0, 0.0, 0.0)),
        ]

    def sync(self, qpos):
        self.d.qpos[:] = qpos
        if getattr(self, "mocap", None) is not None:
            self.d.mocap_pos[:], self.d.mocap_quat[:] = self.mocap
        mujoco.mj_kinematics(self.m, self.d)

    def _cast(self, p, v, max_range):
        geomid = np.zeros(1, np.int32)
        start, travelled = p.copy(), 0.0
        for _ in range(4):
            dist = mujoco.mj_ray(self.m, self.d, start, v, None, 1, -1, geomid)
            if dist < 0 or travelled + dist > max_range:
                return None
            g = geomid[0]
            if self.m.body_rootid[self.m.geom_bodyid[g]] != self.robot_root:
                return travelled + dist
            travelled += dist + 1e-3
            start = start + v * (dist + 1e-3)
        return None

    def read(self, qpos):
        self.sync(qpos)
        out = {}
        for t in self.tofs:
            if not self.enabled.get(t.name, False):
                continue
            R = self.d.xmat[t.body_id].reshape(3, 3)
            p = self.d.xpos[t.body_id] + R @ t.pos
            best, obstacle = None, None
            for r in t.rays:
                v = R @ r
                dist = self._cast(p, v, t.max_range)
                if dist is None:
                    continue
                dist = max(0.0, dist + self.rng.normal(0, t.noise))
                end = p + v * dist
                floor = p[2] / -v[2] if v[2] < -0.05 else None
                is_obstacle = end[2] > FLOOR_Z if floor is None else (dist < floor - 0.015 and end[2] > 0.004)
                if best is None or dist < best:
                    best = dist
                if is_obstacle and (obstacle is None or dist < np.linalg.norm(obstacle - p)):
                    obstacle = end
            t.last = (p, R @ t.dir, best, obstacle)
            out[t.name] = t.last
        return out


class Map:
    def __init__(self, x0, y0, x1, y1):
        self.x0, self.y0 = x0, y0
        self.nx, self.ny = int((x1 - x0) / RES), int((y1 - y0) / RES)
        self.L = np.zeros((self.nx, self.ny), np.float32)
        self.seen = np.full((self.nx, self.ny), -1.0, np.float32)
        self.now = 0.0

    def save(self, path):
        np.savez_compressed(path, L=self.L, seen=self.seen, origin=np.array([self.x0, self.y0]), now=self.now)

    def load(self, path):
        try:
            d = np.load(path)
        except (OSError, ValueError):
            return False
        if d["L"].shape != self.L.shape or not np.allclose(d["origin"], [self.x0, self.y0], atol=1e-3):
            return False
        self.L[:], self.seen[:] = d["L"], d["seen"]
        self.now = float(d["now"])
        return True

    def cell(self, x, y):
        return int((x - self.x0) / RES), int((y - self.y0) / RES)

    def inside(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny

    def _ray(self, a, b, hit):
        n = int(np.hypot(b[0] - a[0], b[1] - a[1]) / (RES * 0.5)) + 1
        last = None
        for k in range(n):
            f = k / n
            c = self.cell(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
            if c != last and self.inside(*c):
                self.L[c] = max(L_MIN, self.L[c] + L_FREE)
                self.seen[c] = self.now
            last = c
        if hit:
            c = self.cell(*b[:2])
            if self.inside(*c):
                self.L[c] = min(L_MAX, self.L[c] + L_OCC - L_FREE)
                self.seen[c] = self.now

    def update(self, readings):
        for name, (p, v, dist, obstacle) in readings.items():
            if obstacle is not None:
                self._ray(p, obstacle, True)
            elif v[2] < -0.05:
                self._ray(p, p + v * min(p[2] / -v[2], 1.2), False)
            else:
                self._ray(p, p + v * (dist if dist is not None else 1.2), False)

    def occupied(self):
        return self.L > 0.9

    def mark_ahead(self, x, y, yaw, dist=(0.12, 0.22), half_width=0.08):
        for f in np.arange(dist[0], dist[1] + 1e-6, RES / 2):
            for s in np.arange(-half_width, half_width + 1e-6, RES / 2):
                c = self.cell(x + f * math.cos(yaw) - s * math.sin(yaw), y + f * math.sin(yaw) + s * math.cos(yaw))
                if self.inside(*c):
                    self.L[c] = L_MAX
                    self.seen[c] = self.now

    def known_around(self, x, y, r):
        i, j = self.cell(x, y)
        k = int(r / RES)
        L = self.L[max(0, i - k):i + k + 1, max(0, j - k):j + k + 1]
        return float(((L > 0.9) | (L < -0.5)).mean()) if L.size else 0.0

    def free(self):
        return self.L < -0.5

    def points(self, mask, z):
        i, j = np.nonzero(mask)
        return np.stack([self.x0 + (i + 0.5) * RES, self.y0 + (j + 0.5) * RES, np.full(len(i), z)], 1).astype(np.float32)

    def plan(self, start, goal):
        dist = distance_transform_edt(~self.occupied()) * RES
        blocked = dist < HARD
        near = 1.0 + WALL_COST * np.clip((CLEAR - dist) / (CLEAR - HARD), 0.0, 1.0) ** 2
        unknown = ~(self.free() | self.occupied())
        s, g = self.cell(*start), self.cell(*goal)
        if not (self.inside(*s) and self.inside(*g)):
            return None
        blocked[max(0, s[0] - 2):s[0] + 3, max(0, s[1] - 2):s[1] + 3] = False
        if blocked[g]:
            return None
        nx, ny = blocked.shape
        idx = np.arange(nx * ny).reshape(nx, ny)
        step_cost = (np.where(unknown, np.where(dist < 0.3, 8.0, 2.0), 1.0) * near).astype(np.float64)
        rows, cols, vals = [], [], []
        for di, dj, w in ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                          (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)):
            a = (slice(max(0, -di), nx - max(0, di)), slice(max(0, -dj), ny - max(0, dj)))
            b = (slice(max(0, di), nx - max(0, -di)), slice(max(0, dj), ny - max(0, -dj)))
            ok = ~blocked[a] & ~blocked[b]
            rows.append(idx[a][ok]); cols.append(idx[b][ok]); vals.append(w * step_cost[b][ok])
        graph = csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(nx * ny, nx * ny))
        _, pred = dijkstra(graph, directed=True, indices=int(idx[s]), return_predecessors=True)
        k = int(idx[g])
        if pred[k] < 0 and k != idx[s]:
            return None
        path = []
        while k >= 0:
            i, j = divmod(k, ny)
            path.append((self.x0 + (i + 0.5) * RES, self.y0 + (j + 0.5) * RES))
            k = int(pred[k])
        return path[::-1]


class Navigator:

    def __init__(self, world_map: Map):
        self.map = world_map
        self.state, self.goal, self.path = "idle", None, None
        self.turned, self.since_plan = 0.0, 0.0
        self.message = ""
        self.turning = False
        self.turn_time = self.stuck_turn = 0.0
        self.reason = ""
        self.face_stops, self.since_face = 0, 0.0
        self.trail = []
        self.clock = 0.0

    def look_around(self):
        self.state, self.turned = "scan", 0.0

    def go_to(self, x, y):
        self.goal, self.path, self.state, self.since_plan = (x, y), None, "go", 1e9
        self.face_stops, self.first_look = 0, True

    def stop(self):
        self.state, self.path, self.reason = "idle", None, ""

    def twist(self, x, y, yaw, wz, dt, face_dist):
        if self.state == "scan":
            self.turned += abs(wz) * dt
            self.reason = "look around"
            if self.turned > 2 * math.pi:
                self.state = "go" if self.goal else "idle"
                self.since_plan = 1e9
                return (0.0, 0.0, 0.0)
            return (0.0, 0.0, TURN)
        if self.state != "go":
            return None
        gx, gy = self.goal
        if math.hypot(gx - x, gy - y) < 0.15:
            self.message = "arrived"
            self.stop()
            return (0.0, 0.0, 0.0)
        self.since_plan += dt
        self.since_face += dt
        self.clock += dt
        if self.reason == "walk":
            self.trail.append((self.clock, x, y))
            self.trail = [q for q in self.trail if self.clock - q[0] <= 2.0]
            if self.trail[-1][0] - self.trail[0][0] > 1.9 and math.hypot(x - self.trail[0][1], y - self.trail[0][2]) < 0.03:
                self.map.mark_ahead(x, y, yaw)
                self.trail, self.path = [], None
                self.message = "bumped into something low"
        else:
            self.trail = []
        if self.since_face > 10.0:
            self.face_stops = 0
        if getattr(self, "first_look", False):
            self.first_look = False
            if self.map.known_around(x, y, 1.0) < 0.5:
                self.message = "looking around first"
                self.look_around()
                return (0.0, 0.0, 0.0)
        if self.path is None or self.since_plan > 1.5:
            self.path = self.map.plan((x, y), self.goal)
            self.since_plan = 0.0
            if self.path is None:
                self.reason = "no path"
                self.message = "no way found, looking around"
                self.look_around()
                return (0.0, 0.0, 0.0)
        pts = np.asarray(self.path)
        d = np.hypot(pts[:, 0] - x, pts[:, 1] - y)
        k = int(d.argmin())
        ahead = k
        while ahead < len(pts) - 1 and np.hypot(pts[ahead, 0] - x, pts[ahead, 1] - y) < 0.3:
            ahead += 1
        tx, ty = pts[ahead]
        err = math.atan2(ty - y, tx - x) - yaw
        err = (err + math.pi) % (2 * math.pi) - math.pi
        if face_dist is not None and face_dist < 0.12 and abs(err) < 0.5:
            self.path = None
            self.reason = "face stop"
            self.face_stops += 1
            self.since_face = 0.0
            if self.face_stops >= 3:
                self.face_stops = 0
                self.message = "wall ahead, looking around"
                self.look_around()
            return (0.0, 0.0, 0.0)
        if abs(err) > (SPIN_STOP if self.turning else SPIN_START):
            self.turn_time = self.turn_time + dt if self.turning else 0.0
            self.turning = True
            self.stuck_turn = (self.stuck_turn + dt) if abs(wz) < 0.12 else 0.0
            vx = ARC_VX if self.stuck_turn > 1.5 else 0.0
            self.reason = "arc" if vx else "turn on the spot"
            return (vx, 0.0, TURN if err > 0 else -TURN)
        self.turning = False
        self.stuck_turn = 0.0
        self.reason = "walk"
        return (WALK_VX, 0.0, max(-1.0, min(1.0, 1.5 * err)))
