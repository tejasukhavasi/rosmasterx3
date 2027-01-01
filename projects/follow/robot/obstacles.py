#!/usr/bin/env python3
# coding=utf-8
"""
What is around the robot, and how fast it may go because of it. No hardware in here:
safety.py feeds it on the robot, tools/safety_sim.py feeds it on the Mac.

Two sensors, each covering what the other misses:
- The lidar sees all round, but only one flat slice at its own height.
- The depth camera sees low things too, but only ahead and not closer than about 0.6 m.
  So low things are remembered while the robot drives up to them.

Positions are metres, x ahead and y left, measured from the lidar (the middle of the robot).
Turning is in radians, positive = left. Times are seconds on one steady clock.
"""
import math

import numpy as np

# The robot's shape, from the lidar. ESTIMATES: measure with a ruler and correct.
HALF_LEN, HALF_WID = 0.15, 0.14

# Depth camera, worked out from the bottom edges of walls in recordings (2026-12-31).
CAM_X, CAM_H, CAM_TILT = 0.03, 0.10, math.radians(5.7)      # m ahead of the lidar, m above the floor, upwards
CAM_F, CAM_HALF_FOV = 600.0, math.radians(26)
CAM_NEAR, CAM_FAR = 0.65, 2.5       # m. Trust it to see things between these distances
LOW, HIGH = 0.03, 0.35              # m above the floor: only things between these can be bumped into
TALL_FROM, TALL_TO = 0.12, 0.26     # a thing reaching across these heights is certain to be in the lidar's slice
CELL = 0.04                         # m, how finely depth is remembered
CELL_PIXELS = 4                     # looked-at pixels needed in a cell; fewer is noise
BLIND_SHARE = 0.15                  # less of the picture than this has a reading: something covers the camera

# How long things are remembered after they were last seen.
LIDAR_KEEP_S = 0.40                 # two turns of the lidar
DEPTH_KEEP_S = 0.40                 # where the depth camera is looking: it would have seen it again
TALL_KEEP_S = 0.80                  # out of its view, but the lidar would see it
LOW_KEEP_S = 60.0                   # out of its view and too low for the lidar: only memory helps
LOW_FAR_S = 10.0                    # the same, when it is over a metre away
UNSEEN_SPEED = 0.25                 # m/s over floor the depth camera never saw, e.g. right after turning round

# How it stops. Measured 2026-12-31: 10 cm from 0.7 m/s, slowing begins after 0.05 s.
REACT_S = 0.25                      # lidar turn, this program and the motor board together
BRAKE = 1.5                         # m/s2, gentler than measured
TURN_BRAKE = 8.0                    # rad/s2
SIDE_GAP = 0.04                     # m kept free all round
END_GAP = 0.20                      # m more in the direction it drives
TOUCH_GAP = 0.02                    # m. Never squeeze past something ahead closer than this

STEPS = np.array([1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1])


def depth_points(depth, step=4):
    """Things that could be bumped into, from a depth picture in millimetres.

    Returns (points, blind): points is N x 3 (x, y, height above the floor). blind is True when
    the picture is nearly empty, which means the camera is covered, not that the way is clear.
    The wooden floor gives no reading at all; heights below LOW are dropped in case another does.
    """
    h, w = depth.shape
    z = depth[step // 2::step, step // 2::step].astype(np.float32) / 1000.0
    up = z[:int(z.shape[0] * 0.62)]
    blind = float((up > 0).mean()) < BLIND_SHARE
    v, u = np.nonzero((z > 0.3) & (z < CAM_FAR + 0.3))
    z = z[v, u]
    right = (u * step + step / 2.0 - w / 2.0) / CAM_F * z
    down = (v * step + step / 2.0 - h / 2.0) / CAM_F * z
    ahead = z * math.cos(CAM_TILT) + down * math.sin(CAM_TILT)
    high = CAM_H + z * math.sin(CAM_TILT) - down * math.cos(CAM_TILT)
    keep = (high > LOW + 0.015 * ahead) & (high < HIGH) & (ahead < CAM_FAR)
    return np.column_stack([ahead[keep] + CAM_X, -right[keep], high[keep]]), blind


def depth_cells(points):
    """Shrink depth points to one row per CELL: x, y, tall (1 = the lidar can see it too).

    Small enough to pass between programs many times a second.
    """
    if len(points) == 0:
        return np.zeros((0, 3), np.float32)
    ij = np.floor(points[:, :2] / CELL).astype(np.int64)
    _, idx, n = np.unique(ij[:, 0] * 4096 + ij[:, 1], return_inverse=True, return_counts=True)
    x = np.bincount(idx, points[:, 0]) / n
    y = np.bincount(idx, points[:, 1]) / n
    under = np.bincount(idx, points[:, 2] < TALL_FROM) > 0
    over = np.bincount(idx, points[:, 2] > TALL_TO) > 0
    mid = np.bincount(idx, (points[:, 2] >= TALL_FROM) & (points[:, 2] <= TALL_TO)) > 0
    keep = n >= CELL_PIXELS
    x, y, tall = x[keep], y[keep], (over & (mid | under))[keep]
    if tall.any() and not tall.all():
        # A foot belongs to its leg: when the lidar sees the leg go, the foot went too.
        d2 = (x[:, None] - x[tall][None]) ** 2 + (y[:, None] - y[tall][None]) ** 2
        tall = tall | (d2.min(axis=1) < 0.25 ** 2)
    return np.column_stack([x, y, tall]).astype(np.float32)


class ObstacleMap(object):
    """Remembers what was seen where, while the robot moves underneath it."""

    def __init__(self):
        self.x = self.y = self.a = 0.0          # where the robot is, by its wheels and gyro
        self.trail = []                         # (t, x, y, a) for the last second or two
        self.views = []                         # (t, x, y, a) where the depth camera looked from, last 60 s
        self.l_xy = np.zeros((360, 2))          # last echo in each lidar direction, in room coordinates
        self.l_t = np.full(360, -1e9)
        self.l_stamp = np.full(360, -1e9)
        self.cells = {}                         # (i, j) -> [t, tall, x, y], room coordinates

    # ---- the robot moved ----
    def moved(self, t, vx, vy, turn, dt):
        a = self.a + turn * dt / 2.0
        self.x += (vx * math.cos(a) - vy * math.sin(a)) * dt
        self.y += (vx * math.sin(a) + vy * math.cos(a)) * dt
        self.a += turn * dt
        self.trail.append((t, self.x, self.y, self.a))
        if len(self.trail) > 80:
            del self.trail[:20]

    def pose_at(self, t):
        """Where the robot was at time t (arrays welcome)."""
        if not self.trail:
            o = np.ones_like(t, dtype=float)
            return self.x * o, self.y * o, self.a * o
        p = np.array(self.trail)
        return np.interp(t, p[:, 0], p[:, 1]), np.interp(t, p[:, 0], p[:, 2]), np.interp(t, p[:, 0], p[:, 3])

    def _to_room(self, x, y, t):
        px, py, pa = self.pose_at(t)
        c, s = np.cos(pa), np.sin(pa)
        return px + c * x - s * y, py + s * x + c * y

    # ---- sensors ----
    def add_lidar(self, dist, stamp, front_deg=0.0, nearest=0.15):
        """dist, stamp: 360 distances (0 = no echo) and when each direction was measured.

        No echo doesn't clear a direction (dark cloth swallows the beam); the last echo there
        just runs out after LIDAR_KEEP_S.
        """
        dist, stamp = np.asarray(dist, float), np.asarray(stamp, float)
        k = np.nonzero((stamp > self.l_stamp) & (dist >= nearest))[0]
        self.l_stamp = np.maximum(self.l_stamp, stamp)
        if len(k) == 0:
            return
        a = np.radians(front_deg - k)                       # lidar degrees run clockwise
        x, y = self._to_room(dist[k] * np.cos(a), dist[k] * np.sin(a), stamp[k])
        self.l_xy[k, 0], self.l_xy[k, 1], self.l_t[k] = x, y, stamp[k]

    def add_depth(self, cells, t):
        """cells: from depth_cells(), taken at time t."""
        px, py, pa = (float(v) for v in self.pose_at(np.float64(t)))
        old = self.views[-1] if self.views else (-1e9, 0, 0, 0)
        if t - old[0] > 5 or math.hypot(px - old[1], py - old[2]) > 0.05 or abs(pa - old[3]) > 0.05:
            self.views = [v for v in self.views[-400:] if t - v[0] < LOW_KEEP_S] + [(t, px, py, pa)]
        if len(cells):
            x, y = self._to_room(cells[:, 0], cells[:, 1], np.full(len(cells), t))
            for i, j, X, Y, tall in zip(np.floor(x / CELL).astype(int).tolist(), np.floor(y / CELL).astype(int).tolist(),
                                        x.tolist(), y.tolist(), cells[:, 2].tolist()):
                self.cells[(i, j)] = [t, tall > 0, X, Y]
        if len(self.cells) > 400:
            self._forget(t)

    def _cells(self, now):
        """Remembered depth cells that still count, as (keys, x, y) seen from the robot now."""
        if not self.cells:
            return [], np.zeros((0, 2))
        keys = list(self.cells)
        v = np.array([self.cells[k] for k in keys], float)
        dx, dy = v[:, 2] - self.x, v[:, 3] - self.y
        c, s = math.cos(self.a), math.sin(self.a)
        x, y = c * dx + s * dy, -s * dx + c * dy
        cx = x - CAM_X
        r = np.hypot(cx, y)
        in_view = (cx > CAM_NEAR) & (r < CAM_FAR) & (np.abs(np.arctan2(y, cx)) < CAM_HALF_FOV - 0.05)
        keep_s = np.where(in_view, DEPTH_KEEP_S, np.where(v[:, 1] > 0, TALL_KEEP_S, np.where(r < 1.0, LOW_KEEP_S, LOW_FAR_S)))
        # Under the robot: it drove over it or it was never there.
        under = (np.abs(x) < HALF_LEN - 0.02) & (np.abs(y) < HALF_WID - 0.02)
        ok = (now - v[:, 0] < keep_s) & (r < 3.0) & ~under
        return [k for k, o in zip(keys, ok) if o], np.column_stack([x, y])[ok]

    def _forget(self, now):
        keep, _ = self._cells(now)
        self.cells = {k: self.cells[k] for k in keep}

    def floor_seen(self):
        """Has the depth camera looked at the floor just ahead, from wherever the robot was then?"""
        if not self.views:
            return False
        v = np.array(self.views)
        fx, fy = np.array([0.25, 0.25, 0.40, 0.40]), np.array([-0.12, 0.12, -0.12, 0.12])
        c, s = math.cos(self.a), math.sin(self.a)
        X, Y = self.x + c * fx - s * fy, self.y + s * fx + c * fy
        dx, dy = X[None] - v[:, 1:2], Y[None] - v[:, 2:3]
        c, s = np.cos(v[:, 3:4]), np.sin(v[:, 3:4])
        x, y = c * dx + s * dy - CAM_X, -s * dx + c * dy
        seen = (x > CAM_NEAR) & (np.hypot(x, y) < CAM_FAR) & (np.abs(np.arctan2(y, x)) < CAM_HALF_FOV)
        return bool(seen.any(axis=0).all())

    def around(self, now, reach=1.2):
        """Everything that counts right now within `reach`, N x 2, seen from the robot."""
        k = now - self.l_t < LIDAR_KEEP_S
        dx, dy = self.l_xy[k, 0] - self.x, self.l_xy[k, 1] - self.y
        c, s = math.cos(self.a), math.sin(self.a)
        p = np.vstack([np.column_stack([c * dx + s * dy, -s * dx + c * dy]), self._cells(now)[1]])
        return p[np.hypot(p[:, 0], p[:, 1]) < reach]


def _bumps(p, vx, vz):
    """Would driving like this for as long as it takes to stop come too close to any point?

    Moving away from something that is already too close is always allowed.
    """
    if len(p) == 0 or (vx == 0 and vz == 0):
        return False
    t = REACT_S + max(abs(vx) / (2 * BRAKE), abs(vz) / (2 * TURN_BRAKE))
    t = np.linspace(t / 8, t, 8)[:, None]
    a = vz * t
    if abs(vz) < 1e-3:
        X, Y = vx * t, 0.0 * t
    else:
        X, Y = vx / vz * np.sin(a), vx / vz * (1 - np.cos(a))
    dx, dy = p[None, :, 0] - X, p[None, :, 1] - Y
    lx, ly = np.cos(a) * dx + np.sin(a) * dy, -np.sin(a) * dx + np.cos(a) * dy
    ahead, behind = (END_GAP if vx > 0 else 0.0), (END_GAP if vx < 0 else 0.0)

    def outside(x, y, front, back):     # distance outside the robot's outline, stretched the way it drives
        return np.maximum(np.maximum(x - HALF_LEN - front, -x - HALF_LEN - back), np.abs(y) - HALF_WID)
    near = outside(lx, ly, ahead, behind) < SIDE_GAP
    now, then = outside(p[:, 0], p[:, 1], 0.0, 0.0), outside(lx, ly, 0.0, 0.0)
    closer = then < now[None] - 0.005
    in_front = p[:, 0] > HALF_LEN if vx > 0 else p[:, 0] < -HALF_LEN if vx < 0 else np.zeros(len(p), bool)
    return bool((near & (closer | ((then < TOUCH_GAP) & in_front[None]))).any())


def safe_speed(points, vx, vz):
    """The fastest version of (vx, vz) that can still stop in time. Returns (vx, vz, note)."""
    note = ""
    if vz:
        s = next((s for s in STEPS if not _bumps(points, 0.0, vz * s)), 0.0)
        if s < 1:
            note, vz = "no room to turn", vz * s
    if vx:
        s = next((s for s in STEPS if not _bumps(points, vx * s, vz)), 0.0)
        if s < 1:
            note = ("slowing for something " if s else "blocked ") + ("ahead" if vx > 0 else "behind")
            vx = vx * s
    return float(vx), float(vz), note


class Gate(object):
    """Turns what someone wants into what is safe. Everything unknown counts as not safe."""

    MAX_FWD, MAX_BACK, MAX_TURN = 0.7, 0.15, 2.0    # m/s, m/s, rad/s
    WISH_S = 0.30           # an older wish no longer counts
    LIDAR_S = 0.30          # the lidar sent nothing for this long: stand still
    DEPTH_S = 0.40          # the depth camera sent nothing for this long: don't drive forward
    BOARD_S = 0.50          # the motor board reported nothing for this long: stand still

    def __init__(self, world):
        self.map = world
        self.wish, self.wish_t = (0.0, 0.0), -1e9
        self.lidar_t = self.depth_t = self.board_t = -1e9
        self.depth_blind = False

    def ask(self, vx, vz, now):
        ok = all(isinstance(v, (int, float)) and math.isfinite(v) for v in (vx, vz))
        self.wish = (float(vx), float(vz)) if ok else (0.0, 0.0)
        self.wish_t = now

    def decide(self, now):
        """Returns (vx, vz, note). Call it many times a second."""
        vx, vz = self.wish
        if now - self.wish_t > self.WISH_S:
            return 0.0, 0.0, "no orders"
        if vx == 0 and vz == 0:
            return 0.0, 0.0, ""
        if now - self.lidar_t > self.LIDAR_S:
            return 0.0, 0.0, "no lidar"
        if now - self.board_t > self.BOARD_S:
            return 0.0, 0.0, "motor board silent"
        vx = min(self.MAX_FWD, max(-self.MAX_BACK, vx))
        vz = min(self.MAX_TURN, max(-self.MAX_TURN, vz))
        blind = ""
        if vx > 0 and (now - self.depth_t > self.DEPTH_S or self.depth_blind):
            vx, blind = 0.0, "depth camera covered" if self.depth_blind else "no depth"
        if vx > UNSEEN_SPEED and not self.map.floor_seen():
            vx, blind = UNSEEN_SPEED, "slow: haven't seen this bit of floor"
        vx, vz, note = safe_speed(self.map.around(now), vx, vz)
        return vx, vz, note or blind
