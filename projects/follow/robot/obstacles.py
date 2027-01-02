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

# The robot's shape, from the lidar, in metres. About 20 x 20 cm by the ruler (2027-01-01). A photo from above
# shows the lidar nearer the front and the body a little longer than wide, so: a bit more at each end.
NOSE, TAIL, HALF_WID = 0.11, 0.18, 0.12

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
UNSEEN_SIDE = 0.05                  # m/s sideways over floor the camera never looked at

# Where the floor ends (BUGS.md S1). An extra only: it needs something beyond the edge to give a reading, and the
# wooden floor gives none, so "no drop seen" never means "there is floor". Checked with tools/drop_check.py.
DROP = 2                            # third column of a depth cell: the floor is missing here
LOW_THING, TALL_THING, LIDAR_SEES = 0, 1, 3      # what else a point can be
DROP_BELOW, DROP_TILT = 0.08, 0.06  # m below the floor to count, and as much more per metre, for when the robot rocks
DROP_FAR, DROP_POINTS = 1.6, 10     # m ahead at most, and how many points in one picture
DROP_EARLY = 0.13                   # m: the first line of sight that falls deep enough passes this far beyond the edge
DROP_CELL = 0.12                    # m: coarse, because a moving robot never sees an edge in quite the same place
DROP_SEEN, DROP_KEEP_S = 3, 600.0   # in this many pictures before it counts; then remembered this long (s)
# What certainly is floor: where the robot's own wheels have been.
WHEEL_X, WHEEL_Y = 0.10, 0.09       # m from the middle to the wheels
BEEN_STEP, BEEN_MOST = 0.05, 600    # a mark every 5 cm, and how many are kept

# How it stops. Measured 2026-12-31: 10 cm from 0.7 m/s, slowing begins after 0.05 s.
REACT_S = 0.25                      # lidar turn, this program and the motor board together
BRAKE = 1.5                         # m/s2, gentler than measured
TURN_BRAKE = 8.0                    # rad/s2
SIDE_GAP = 0.04                     # m kept free all round
END_GAP = 0.20                      # m more in the direction it drives
SIDE_END_GAP = 0.10                 # m more on the side it slides towards; also ahead, when it mostly slides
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


def depth_drops(depth, step=4):
    """Where the floor is missing, N x 2 (ahead, left) in metres from the lidar. depth in mm, 640 or 320 wide.

    A line of sight that should have met the floor nearby but carried on well below it."""
    k = 640 // depth.shape[1]
    n = max(1, step // k)
    z = depth[n // 2::n, n // 2::n].astype(np.float32) / 1000
    v, u = np.nonzero((z > 0.3) & (z < 6.0))
    z = z[v, u]
    down, right = ((v * n + n / 2) * k - 240) / CAM_F, ((u * n + n / 2) * k - 320) / CAM_F
    falls = down * math.cos(CAM_TILT) - math.sin(CAM_TILT)
    ahead = math.cos(CAM_TILT) + down * math.sin(CAM_TILT)
    floor = CAM_H / np.maximum(falls, 1e-3)             # where this line of sight meets the floor
    m = (falls > 0) & (floor * ahead < DROP_FAR) & (CAM_H - z * falls < -(DROP_BELOW + DROP_TILT * z * ahead))
    return np.column_stack([(floor * ahead)[m] + CAM_X, -(right * floor)[m]])


def drop_cells(points):
    """Drops as rows for depth_cells(): one per CELL, third column DROP. Too few points are noise."""
    if len(points) < DROP_POINTS:
        return np.zeros((0, 3), np.float32)
    ij = np.unique(np.floor((points - [DROP_EARLY, 0]) / CELL).astype(np.int64), axis=0)
    return np.column_stack([(ij + 0.5) * CELL, np.full(len(ij), DROP)]).astype(np.float32)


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
        self.edges = {}                         # (i, j) -> [t, pictures, x, y]: no floor here
        self.been = [(0.0, 0.0, 0.0)]           # (x, y, a) where the robot has stood, so there is floor

    # ---- the robot moved ----
    def moved(self, t, vx, vy, turn, dt):
        a = self.a + turn * dt / 2.0
        self.x += (vx * math.cos(a) - vy * math.sin(a)) * dt
        self.y += (vx * math.sin(a) + vy * math.cos(a)) * dt
        self.a += turn * dt
        self.trail.append((t, self.x, self.y, self.a))
        b = self.been[-1]
        if math.hypot(self.x - b[0], self.y - b[1]) > BEEN_STEP or abs(self.a - b[2]) > 0.15:
            self.been = self.been[1 - BEEN_MOST:] + [(self.x, self.y, self.a)]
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

    def echoes(self, now, newer=0.2):
        """Room coordinates of what the lidar hit in the last turn, for the planner's map."""
        return self.l_xy[now - self.l_t < newer]

    def add_depth(self, cells, t):
        """cells: from depth_cells(), taken at time t."""
        px, py, pa = (float(v) for v in self.pose_at(np.float64(t)))
        old = self.views[-1] if self.views else (-1e9, 0, 0, 0)
        if t - old[0] > 5 or math.hypot(px - old[1], py - old[2]) > 0.05 or abs(pa - old[3]) > 0.05:
            self.views = [v for v in self.views[-400:] if t - v[0] < LOW_KEEP_S] + [(t, px, py, pa)]
        cells = np.asarray(cells, float).reshape(-1, 3)
        gone, cells = cells[cells[:, 2] == DROP], cells[cells[:, 2] != DROP]
        if len(gone):
            x, y = self._to_room(gone[:, 0], gone[:, 1], np.full(len(gone), t))
            spots = {}                                  # per square its nearest point, so a picture counts once
            for X, Y in zip(x.tolist(), y.tolist()):
                k = (math.floor(X / DROP_CELL), math.floor(Y / DROP_CELL))
                spots[k] = min(spots.get(k, (X, Y)), (X, Y), key=lambda q: math.hypot(q[0] - px, q[1] - py))
            for k, (X, Y) in spots.items():
                old = self.edges.get(k)
                self.edges[k] = [t, old[1] + 1 if old and t - old[0] < DROP_KEEP_S else 1, X, Y]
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
        under = (x < NOSE - 0.02) & (x > 0.02 - TAIL) & (np.abs(y) < HALF_WID - 0.02)
        ok = (now - v[:, 0] < keep_s) & (r < 3.0) & ~under
        return [k for k, o in zip(keys, ok) if o], np.column_stack([x, y])[ok]

    def drops(self, now):
        """Where the floor is known to end, N x 2 seen from the robot now."""
        v = np.array([e[2:] for e in self.edges.values() if e[1] >= DROP_SEEN and now - e[0] < DROP_KEEP_S], float).reshape(-1, 2)
        dx, dy = v[:, 0] - self.x, v[:, 1] - self.y
        c, s = math.cos(self.a), math.sin(self.a)
        x, y = c * dx + s * dy, -s * dx + c * dy
        under = (np.abs(x) < WHEEL_X) & (np.abs(y) < WHEEL_Y)           # the robot stands on it: there is floor
        return np.column_stack([x, y])[~under]

    def floor_behind(self, back):
        """Would both back wheels still be where wheels have been, `back` metres further back? Nothing on the
        robot sees the floor behind it, so its own track is the only floor it can be sure of."""
        b = np.array(self.been)
        c, s = math.cos(self.a), math.sin(self.a)
        fx, fy = np.array([-WHEEL_X - back] * 2), np.array([-WHEEL_Y, WHEEL_Y])
        dx, dy = (self.x + c * fx - s * fy)[:, None] - b[:, 0], (self.y + s * fx + c * fy)[:, None] - b[:, 1]
        c, s = np.cos(b[:, 2]), np.sin(b[:, 2])
        x, y = c * dx + s * dy, -s * dx + c * dy
        return bool(((np.abs(x) < WHEEL_X + 0.02) & (np.abs(y) < WHEEL_Y + 0.02)).any(axis=1).all())

    def _forget(self, now):
        keep, _ = self._cells(now)
        self.cells = {k: self.cells[k] for k in keep}

    def floor_seen(self, side=0):
        """Has the depth camera looked at the floor just ahead (side 0), or just to the left (1) or
        right (-1) of the robot, from wherever the robot was then?"""
        if not self.views:
            return False
        v = np.array(self.views)
        fx, fy = np.array([0.25, 0.25, 0.40, 0.40]), np.array([-0.12, 0.12, -0.12, 0.12])
        if side:
            fx, fy = np.array([-0.15, -0.15, 0.0, 0.0, 0.10, 0.10]), side * np.array([0.20, 0.30] * 3)
        c, s = math.cos(self.a), math.sin(self.a)
        X, Y = self.x + c * fx - s * fy, self.y + s * fx + c * fy
        dx, dy = X[None] - v[:, 1:2], Y[None] - v[:, 2:3]
        c, s = np.cos(v[:, 3:4]), np.sin(v[:, 3:4])
        x, y = c * dx + s * dy - CAM_X, -s * dx + c * dy
        seen = (x > CAM_NEAR) & (np.hypot(x, y) < CAM_FAR) & (np.abs(np.arctan2(y, x)) < CAM_HALF_FOV)
        return bool(seen.any(axis=0).all())

    def around(self, now, reach=1.2):
        """Everything that counts right now within `reach`, N x 2, seen from the robot."""
        return self.known(now, reach)[0]

    def known(self, now, reach):
        """The same, and for each point what it is (LIDAR_SEES, LOW_THING, TALL_THING or DROP) and how many seconds ago it was seen."""
        k = now - self.l_t < LIDAR_KEEP_S
        dx, dy = self.l_xy[k, 0] - self.x, self.l_xy[k, 1] - self.y
        c, s = math.cos(self.a), math.sin(self.a)
        keys, cells = self._cells(now)
        drops = self.drops(now)
        p = np.vstack([np.column_stack([c * dx + s * dy, -s * dx + c * dy]), cells, drops])
        kind = np.concatenate([np.full(int(k.sum()), LIDAR_SEES), [TALL_THING if self.cells[q][1] else LOW_THING for q in keys], np.full(len(drops), DROP)])
        age = np.concatenate([now - self.l_t[k], [now - self.cells[q][0] for q in keys], np.zeros(len(drops))])
        ok = np.hypot(p[:, 0], p[:, 1]) < reach
        return p[ok], kind[ok].astype(int), age[ok]


def _bumps(p, vx, vz, vy=0.0):
    """Would driving like this for as long as it takes to stop come too close to any point?

    Moving away from something that is already too close is always allowed.
    """
    return bool(_hits(p, vx, vz, vy).any())


def _hits(p, vx, vz, vy=0.0):
    """Which points those are, one True or False each."""
    if len(p) == 0 or (vx == 0 and vz == 0 and vy == 0):
        return np.zeros(len(p), bool)
    t = REACT_S + max(math.hypot(vx, vy) / (2 * BRAKE), abs(vz) / (2 * TURN_BRAKE))
    t = np.linspace(t / 8, t, 8)[:, None]
    a = vz * t
    if abs(vz) < 1e-3:
        X, Y = vx * t, vy * t
    else:
        X, Y = (vx * np.sin(a) - vy * (1 - np.cos(a))) / vz, (vx * (1 - np.cos(a)) + vy * np.sin(a)) / vz
    dx, dy = p[None, :, 0] - X, p[None, :, 1] - Y
    lx, ly = np.cos(a) * dx + np.sin(a) * dy, -np.sin(a) * dx + np.cos(a) * dy
    end = END_GAP if abs(vx) >= abs(vy) else SIDE_END_GAP
    ahead, behind = (end if vx > 0 else 0.0), (end if vx < 0 else 0.0)
    left, right = (SIDE_END_GAP if vy > 0 else 0.0), (SIDE_END_GAP if vy < 0 else 0.0)

    def outside(x, y, front=0.0, back=0.0, left=0.0, right=0.0):    # distance outside the robot's outline, stretched the way it drives
        return np.maximum(np.maximum(x - NOSE - front, -x - TAIL - back), np.maximum(y - HALF_WID - left, -y - HALF_WID - right))
    near = outside(lx, ly, ahead, behind, left, right) < SIDE_GAP
    now, then = outside(p[:, 0], p[:, 1]), outside(lx, ly)
    closer = then < now[None] - 0.005
    in_front = ((p[:, 0] > NOSE) & (vx > 0)) | ((p[:, 0] < -TAIL) & (vx < 0)) | ((p[:, 1] > HALF_WID) & (vy > 0)) | ((p[:, 1] < -HALF_WID) & (vy < 0))
    return (near & (closer | ((then < TOUCH_GAP) & in_front[None]))).any(axis=0)


# The motor board is slow: a turn builds up over 0.5-0.75 s, driving over 0.6-1 s (measured 2027-01-01).
PUSH_TURN, PUSH_TURN_MOST = 1.5, 1.2        # asked for this much more per rad/s still missing, and the most extra (rad/s)
PUSH_DRIVE, PUSH_DRIVE_MOST = 1.0, 0.25     # the same for driving, m/s


def push(want, real, gain, most):
    """The order that gets the robot to `want` sooner, given how fast it really goes.
    Never an order the other way, and a wish to stand still stays exactly that."""
    if want == 0:
        return 0.0
    order = want + max(-most, min(most, gain * (want - real)))
    return order if order * want > 0 else 0.0


SLIDE_SWING = 3.5           # rad/s the robot swings round by itself for every m/s it slides, left when sliding left
SLIDE_HOLD, SLIDE_MOST = 3.0, 2.0


def hold(want, real, vy):
    """The turning order while sliding sideways. One end grips better than the other, so without this
    the robot swung round by 35-45 degrees in a slide of one second (measured 2027-01-01)."""
    if vy == 0:
        return push(want, real, PUSH_TURN, PUSH_TURN_MOST)
    return want + max(-SLIDE_MOST, min(SLIDE_MOST, SLIDE_HOLD * (want - real) - SLIDE_SWING * vy))


def safe_speed(points, vx, vz, vy=0.0):
    """The fastest version of (vx, vz, vy) that can still stop in time. Returns (vx, vz, vy, note)."""
    note = ""
    if vz:
        s = next((s for s in STEPS if not _bumps(points, 0.0, vz * s)), 0.0)
        if s < 1:
            note, vz = "no room to turn", vz * s
    if vx or vy:
        fast = lambda x, y: next((s for s in STEPS if not _bumps(points, x * s, vz, y * s)), 0.0)
        s = fast(vx, vy)
        if s < 1:
            way = ("ahead" if vx > 0 else "behind") if abs(vx) >= abs(vy) else "beside"
            best = (s * math.hypot(vx, vy), vx * s, vy * s)
            if s < 0.5 and vx and vy:               # blocked slantwise: slide along it
                best = max(best, (fast(vx, 0.0) * abs(vx), vx * fast(vx, 0.0), 0.0), (fast(0.0, vy) * abs(vy), 0.0, vy * fast(0.0, vy)))
            note = ("slowing for something " if best[0] else "blocked ") + way
            vx, vy = best[1:]
    return float(vx), float(vz), float(vy), note


class Gate(object):
    """Turns what someone wants into what is safe. Everything unknown counts as not safe."""

    MAX_FWD, MAX_BACK, MAX_TURN = 0.7, 0.15, 2.0    # m/s, m/s, rad/s
    MAX_SIDE = 0.20         # m/s. Nothing low can be seen beside the robot, only remembered
    WISH_S = 0.30           # an older wish no longer counts
    LIDAR_S = 0.30          # the lidar sent nothing for this long: stand still
    DEPTH_S = 0.40          # the depth camera sent nothing for this long: don't drive forward
    BOARD_S = 0.50          # the motor board reported nothing for this long: stand still
    BACK_KNOWN = True       # back up only over floor its own wheels have been on

    def __init__(self, world):
        self.map = world
        self.wish, self.wish_t = (0.0, 0.0, 0.0), -1e9      # ahead, turning left, sideways to the left
        self.lidar_t = self.depth_t = self.board_t = -1e9
        self.depth_blind = False
        self.flat = ""              # why the battery won't do, from safety.py

    def ask(self, vx, vz, now, vy=0.0):
        ok = all(isinstance(v, (int, float)) and math.isfinite(v) for v in (vx, vz, vy))
        self.wish = (float(vx), float(vz), float(vy)) if ok else (0.0, 0.0, 0.0)
        self.wish_t = now

    def decide(self, now):
        """Returns (vx, vz, vy, note). Call it many times a second."""
        vx, vz, vy = self.wish
        if now - self.wish_t > self.WISH_S:
            return 0.0, 0.0, 0.0, "no orders"
        if vx == 0 and vz == 0 and vy == 0:
            return 0.0, 0.0, 0.0, ""
        if self.flat:
            return 0.0, 0.0, 0.0, self.flat
        if now - self.lidar_t > self.LIDAR_S:
            return 0.0, 0.0, 0.0, "no lidar"
        if now - self.board_t > self.BOARD_S:
            return 0.0, 0.0, 0.0, "motor board silent"
        vx = min(self.MAX_FWD, max(-self.MAX_BACK, vx))
        vz = min(self.MAX_TURN, max(-self.MAX_TURN, vz))
        vy = min(self.MAX_SIDE, max(-self.MAX_SIDE, vy))
        blind = ""
        if (vx > 0 or vy) and (now - self.depth_t > self.DEPTH_S or self.depth_blind):
            vx, vy, blind = min(vx, 0.0), 0.0, "depth camera covered" if self.depth_blind else "no depth"
        if vx > UNSEEN_SPEED and not self.map.floor_seen():
            vx, blind = UNSEEN_SPEED, "slow: haven't seen this bit of floor"
        if abs(vy) > UNSEEN_SIDE and not self.map.floor_seen(1 if vy > 0 else -1):
            vy, blind = math.copysign(UNSEEN_SIDE, vy), "slow: haven't seen the floor beside"
        if vx < 0 and self.BACK_KNOWN and not self.map.floor_behind(-vx * (REACT_S + -vx / (2 * BRAKE))):
            vx, blind = 0.0, "won't back up: don't know the floor there"
        vx, vz, vy, note = safe_speed(self.map.around(now), vx, vz, vy)
        return vx, vz, vy, note or blind

    def culprit(self, now):
        """What holds back the movement asked for: the nearest thing in its way, for people to look at.
        {"at": [ahead, left], "what", "ago": seconds}, or None."""
        p, kind, age = self.map.known(now, 1.2)
        vx, vz, vy = self.wish
        vx, vz = min(self.MAX_FWD, max(-self.MAX_BACK, vx)), min(self.MAX_TURN, max(-self.MAX_TURN, vz))
        hit = _hits(p, 0.0, vz) if vz and _bumps(p, 0.0, vz) else _hits(p, vx, vz, vy)      # as in safe_speed()
        if not hit.any():
            return None
        k = np.nonzero(hit)[0]
        k = k[np.argmin(np.hypot(p[k, 0], p[k, 1]))]
        return {"at": [round(float(v), 2) for v in p[k]], "what": int(kind[k]), "ago": round(float(age[k]), 1)}

    def missing(self, now):
        """What is not in order yet, in words for the page. Empty: GO may be pressed."""
        out = [self.flat] if self.flat else []
        if now - self.board_t > self.BOARD_S:
            out.append("the motor board is silent")
        if now - self.depth_t > self.DEPTH_S:
            out.append("no depth camera")
        elif self.depth_blind:
            out.append("the depth camera is covered")
        if now - self.lidar_t > self.LIDAR_S:
            return out + ["no lidar"]
        p = self.map.around(now)                # all the way round, so the furthest corner counts
        near = float(np.hypot(p[:, 0], p[:, 1]).min(initial=9.0))
        if near < math.hypot(TAIL, HALF_WID) + SIDE_GAP:
            out.append("no room to turn: something %.0f cm from its middle" % (100 * near))
        return out
