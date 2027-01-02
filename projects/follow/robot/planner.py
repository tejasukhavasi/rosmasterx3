#!/usr/bin/env python3
# coding=utf-8
"""
How to get to the person: a small map, the way they walked, and a route. No hardware in here.
follow.py decides what to do (follow, go after them, look round); this finds the way.
safety.py still has the last word on every movement.

- Map: what the lidar and the depth camera saw in the last minutes, in room coordinates. Free where a
  lidar ray passed through. Drift of the wheels' idea of the position washes out, as it is seen again.
- Trail: where the person walked. They got through there, so the robot prefers it.
- Route: the cheapest way over the map. Close to things is expensive, so it swings wide round corners.
  The robot faces the person while it moves along the route, sideways if need be (mecanum wheels).
- Hunt: where they can be by now, once out of sight. 300 guesses walk on from where they vanished, not
  through walls; those the camera looks at without finding anyone fade. So it looks behind the corner first.

Positions in metres in the room, angles in radians, left positive, times time.monotonic().
"""
import math

import cv2 as cv
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from obstacles import DROP, DROP_FAR, DROP_SEEN

CELL, HALF = 0.08, 45           # m per cell; the map looked at is 2 * HALF cells wide: 7.2 m, the robot in the middle
SIZE = 500                      # cells of the whole map, 40 m; the robot starts in the middle
TIGHT, ROOMY = 0.17, 0.50       # m from the middle of the robot to something: it only just fits / no reason to keep further off
LOW_KEEP_S = 60.0               # a low thing that isn't looked at is remembered this long
PERSON = 0.45                   # m round the person: their legs are not furniture
AHEAD = 0.45                    # m along the route to aim at
STARE_S = 1.0                   # s of facing a place from the same spot before it counts as looked at
KEEP_TO = 2.0                   # how much better another place to look must be before it changes its mind
TRAIL_STEP, TRAIL_LEN = 0.12, 60


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _edges(n):
    """The 8 neighbours of every cell of an n x n map: (from, to, length)."""
    k = np.arange(n * n).reshape(n, n)
    a, b, w = [], [], []
    for di, dj in ((0, 1), (1, 0), (1, 1), (1, -1)):
        p = k[:n - di, max(0, -dj):n - max(0, dj)]
        q = k[di:, max(0, dj):n + min(0, dj)]
        for u, v in ((p, q), (q, p)):
            a.append(u.ravel()); b.append(v.ravel()); w.append(np.full(p.size, CELL * math.hypot(di, dj)))
    return np.concatenate(a), np.concatenate(b), np.concatenate(w)


class Planner(object):
    def __init__(self):
        self.wall = np.zeros((SIZE, SIZE), np.float32)      # > 1: the lidar keeps seeing something here. < 0: seen through
        self.low = np.full((SIZE, SIZE), -1e9, np.float32)  # when the depth camera last saw something here
        self.trail = []                                     # (t, x, y)
        self.person = None                                  # (t, x, y)
        self.zero = None
        self.looked = np.full((SIZE, SIZE), -1e9, np.float32)   # when the depth camera last had this in view; only for show
        self.gone = np.zeros((SIZE, SIZE), np.uint8)        # in how many pictures the floor was missing here
        self.edges = _edges(2 * HALF)
        self.route, self.length, self.cost = [], None, None

    def _ij(self, x, y):
        return (np.floor(np.asarray(x) / CELL).astype(int) + SIZE // 2).clip(0, SIZE - 1), \
               (np.floor(np.asarray(y) / CELL).astype(int) + SIZE // 2).clip(0, SIZE - 1)

    # ---- what was seen ----
    def see_lidar(self, echoes, pose, t):
        """echoes: N x 2 in the room, each where the robot was when it was measured (ObstacleMap.echoes)."""
        e = np.asarray(echoes, float).reshape(-1, 2)
        x, y = pose[:2]
        d = np.hypot(e[:, 0] - x, e[:, 1] - y)
        e, d = e[d > 0.1], d[d > 0.1]
        if len(d) == 0:
            return
        cx, cy = (e[:, 0] - x) / d, (e[:, 1] - y) / d
        # free along the ray, up to one cell before the echo
        r = np.arange(CELL / 2, 4.5, CELL * 0.8)
        R, K = np.meshgrid(r, np.arange(len(d)))
        ok = R < (d - 1.5 * CELL)[:, None]
        i, j = self._ij(x + R[ok] * cx[K[ok]], y + R[ok] * cy[K[ok]])
        seen = np.zeros((SIZE, SIZE), bool)
        seen[i, j] = True
        ok = d < 4.5
        ex, ey = x + d[ok] * cx[ok], y + d[ok] * cy[ok]
        if self.person and t - self.person[0] < 1.0:
            far = np.hypot(ex - self.person[1], ey - self.person[2]) > PERSON
            ex, ey = ex[far], ey[far]
        i, j = self._ij(ex, ey)
        hit = np.zeros((SIZE, SIZE), bool)
        hit[i, j] = True
        self.wall[seen & ~hit] -= 0.4
        self.wall[hit] += 0.7
        np.clip(self.wall, -2.0, 4.0, out=self.wall)

    def see_depth(self, cells, pose, t, view=(0.03, 0.70, 2.3, 0.42)):
        """cells: N x 3 from obstacles.depth_cells(), seen from the robot at pose. view: camera ahead of the lidar (m),
        nearest and furthest it can be trusted (m), and to how far aside (rad). In view and not seen: gone."""
        x, y, a = pose
        if self.zero is None:
            self.zero = t
        i0, j0 = self._ij(x, y)
        n = int(view[2] / CELL) + 2
        I, J = np.meshgrid(np.arange(max(0, i0 - n), min(SIZE, i0 + n)), np.arange(max(0, j0 - n), min(SIZE, j0 + n)), indexing="ij")
        dx, dy = (I - SIZE // 2 + 0.5) * CELL - x, (J - SIZE // 2 + 0.5) * CELL - y
        c, s = math.cos(a), math.sin(a)
        fx, fy = c * dx + s * dy - view[0], -s * dx + c * dy
        r = np.hypot(fx, fy)
        m = (fx > 0) & (r > view[1]) & (r < view[2]) & (np.abs(np.arctan2(fy, fx)) < view[3])
        self.low[I[m], J[m]] = -1e9
        c_ = np.asarray(cells, float).reshape(-1, 3)
        d = c_[c_[:, 2] == DROP]                            # never forgotten: the floor doesn't come back
        m = m & (r < DROP_FAR - view[0])                    # further away it wouldn't notice an edge
        for b in np.unique(np.round(np.arctan2(d[:, 1], d[:, 0] - view[0]) / 0.05)):        # no floor seen behind an edge
            k = np.round(np.arctan2(d[:, 1], d[:, 0] - view[0]) / 0.05) == b
            behind = (np.abs(np.arctan2(fy, fx) - b * 0.05) <= 0.05) & (r > np.hypot(d[k, 0] - view[0], d[k, 1]).min() - CELL)
            m &= ~behind
            self.looked[I[behind], J[behind]] = -1e9
        self.looked[I[m], J[m]] = t - self.zero
        if len(d):
            ij = np.unique(np.column_stack(self._ij(x + c * d[:, 0] - s * d[:, 1], y + s * d[:, 0] + c * d[:, 1])), axis=0)
            self.gone[ij[:, 0], ij[:, 1]] = np.minimum(self.gone[ij[:, 0], ij[:, 1]], 249) + 1
        c_ = c_[c_[:, 2] != DROP]
        if len(c_):
            X, Y = x + c * c_[:, 0] - s * c_[:, 1], y + s * c_[:, 0] + c * c_[:, 1]
            if self.person and t - self.person[0] < 1.0:
                far = np.hypot(X - self.person[1], Y - self.person[2]) > PERSON
                X, Y = X[far], Y[far]
            i, j = self._ij(X, Y)
            self.low[i, j] = t - self.zero

    def local(self, t, pose, reach=3.4):
        """The map round the robot for people to look at: (x and y of its corner in the room, N x N array of bits:
        1 seen to be free, 2 a wall, 4 the camera looked at the floor here within a minute). First index x, second y."""
        i, j = (int(v) for v in self._ij(*pose[:2]))
        n = int(reach / CELL)
        i, j = max(0, min(SIZE - 2 * n, i - n)), max(0, min(SIZE - 2 * n, j - n))
        w, k = self.wall[i:i + 2 * n, j:j + 2 * n], self.looked[i:i + 2 * n, j:j + 2 * n]
        new = (t - (self.zero or t)) - k < LOW_KEEP_S
        return ((i - SIZE // 2) * CELL, (j - SIZE // 2) * CELL), ((w < 0) * 1 | (w > 1.0) * 2 | new * 4).astype(np.uint8)

    def see_person(self, t, x, y):
        """Where they are, when sure of it."""
        self.person = (t, x, y)
        if not self.trail or math.hypot(x - self.trail[-1][1], y - self.trail[-1][2]) > TRAIL_STEP:
            self.trail = self.trail[-TRAIL_LEN:] + [(t, x, y)]

    def forget_person(self):
        self.person, self.trail = None, []

    # ---- the way there ----
    def plan(self, t, pose, goal):
        """Finds self.route, a list of (x, y) from the robot to goal, and self.length (m), or None when there is no way."""
        x, y = pose[:2]
        i0, j0 = (int(v) for v in self._ij(x, y))
        li, lj = min(max(0, i0 - HALF), SIZE - 2 * HALF), min(max(0, j0 - HALF), SIZE - 2 * HALF)
        n = 2 * HALF
        wall = self.wall[li:li + n, lj:lj + n]
        full = wall > 1.0
        if self.zero is not None:
            full = full | (self.low[li:li + n, lj:lj + n] > t - self.zero - LOW_KEEP_S)
        full = full | (self.gone[li:li + n, lj:lj + n] >= DROP_SEEN)
        room = cv.distanceTransform((~full).astype(np.uint8), cv.DIST_L2, 5) * CELL         # m to the nearest thing
        near = np.clip((ROOMY - room) / (ROOMY - TIGHT), 0, 1)
        cost = 1.0 + 5.0 * near ** 2 + 0.5 * (wall > -0.3)                                  # never seen through: a little dearer
        cost[room < TIGHT] = 40.0                                                           # only to get out of a tight spot
        for _, px, py in self.trail[-TRAIL_LEN:]:
            i, j = int(px / CELL + SIZE // 2) - li, int(py / CELL + SIZE // 2) - lj
            if 1 <= i < n - 1 and 1 <= j < n - 1:
                c = cost[i - 1:i + 2, j - 1:j + 2]
                c[c < 40] = np.maximum(0.7, c[c < 40] * 0.6)                                # they walked here
        cost[room < 0.06] = 1e4
        # the goal, or the edge of the map on the way to it
        gx, gy = goal
        far = math.hypot(gx - x, gy - y)
        lim = (HALF - 3) * CELL
        if far > lim:
            gx, gy = x + (gx - x) * lim / far, y + (gy - y) * lim / far
        gi, gj = (int(v) for v in self._ij(gx, gy))
        gi, gj = min(max(0, gi - li), n - 1), min(max(0, gj - lj), n - 1)
        a, b, w = self.edges
        f = cost.ravel()
        g = csr_matrix((w * 0.5 * (f[a] + f[b]), (a, b)), shape=(n * n, n * n))
        start, end = (i0 - li) * n + j0 - lj, gi * n + gj
        dist, before = dijkstra(g, directed=True, indices=end, return_predecessors=True)    # from the goal back to the robot
        if not np.isfinite(dist[start]) or dist[start] > 1e3:
            self.route, self.length = [], None
            return False
        k, way = start, [(x, y)]
        while k != end:
            k = before[k]
            if k < 0:
                self.route, self.length = [], None
                return False
            way.append(((k // n + li - SIZE // 2 + 0.5) * CELL, (k % n + lj - SIZE // 2 + 0.5) * CELL))
        p = np.array(way)
        if len(p) > 4:                                                                      # take the steps out of it
            q = p.copy()
            q[2:-2] = (p[:-4] + p[1:-3] + p[2:-2] + p[3:-1] + p[4:]) / 5.0
            p = q
        self.route = p
        self.length = float(np.hypot(*np.diff(p, axis=0).T).sum())
        return True

    def toward(self, pose, ahead=AHEAD):
        """(direction as seen from the robot, metres left of the route) from where it is now, or None."""
        if len(self.route) < 2:
            return None
        p = self.route
        k = int(np.argmin(np.hypot(p[:, 0] - pose[0], p[:, 1] - pose[1])))
        step = np.hypot(*np.diff(p[k:], axis=0).T) if k < len(p) - 1 else np.zeros(0)
        left = float(step.sum())
        s = np.concatenate([[0], np.cumsum(step)])
        m = k + int(np.searchsorted(s, min(ahead, left)))
        q = p[min(m, len(p) - 1)]
        dx, dy = q[0] - pose[0], q[1] - pose[1]
        if math.hypot(dx, dy) < 0.03:
            return 0.0, left
        return wrap(math.atan2(dy, dx) - pose[2]), left

    def sees(self, x, y, X, Y):
        """For each (X, Y): is the straight line to it from (x, y) free of anything the lidar saw?"""
        f = np.linspace(0.04, 0.96, 40)[None]
        i, j = self._ij(x + f * (X[:, None] - x), y + f * (Y[:, None] - y))
        return ~(self.wall[i, j] > 1.0).any(axis=1)

    def straight(self, t, a, b, beside=0.22):
        """Can the robot simply drive straight from a towards the person at b?"""
        dx, dy = b[0] - a[0], b[1] - a[1]
        d = math.hypot(dx, dy)
        if d < 0.5:
            return True
        f = np.arange(0.0, d - PERSON, CELL / 2)[:, None]
        g = np.arange(-beside, beside + 0.01, CELL / 2)[None]
        i, j = self._ij((a[0] + (f * dx - g * dy) / d).ravel(), (a[1] + (f * dy + g * dx) / d).ravel())
        low = self.zero is not None and (self.low[i, j] > t - self.zero - LOW_KEEP_S).any()
        return not low and not (self.wall[i, j] > 1.0).any()


class Hunt(object):
    """Where someone out of sight can be by now."""
    N, EVERY = 300, 0.2
    SEES, FAR = 0.44, 4.0           # rad to the side and m the camera finds people in
    FADE = 0.55                     # what is left of a guess each time the camera looks there and finds nobody

    def __init__(self, plan, t, x, y, vx, vy):
        self.plan, self.t, self.rng = plan, t, np.random.default_rng(1)
        r, v = self.rng, math.hypot(vx, vy)
        self.x, self.y = x + r.normal(0, 0.08, self.N), y + r.normal(0, 0.08, self.N)
        self.h = math.atan2(vy, vx) + r.normal(0, 0.35, self.N) if v > 0.25 else r.uniform(-math.pi, math.pi, self.N)
        self.v = np.clip(r.normal(max(v, 0.6), 0.25, self.N), 0.2, 1.5)
        self.w = np.ones(self.N)
        self.goal = None
        self.stared, self.stood = 0.0, (x, y)

    def step(self, t, pose, seeing=True):
        """Call often. seeing False: no fresh pictures, so nothing can be ruled out."""
        while t - self.t >= self.EVERY:
            self.t += self.EVERY
            self._walk(self.EVERY)
            if seeing:
                dx, dy = self.x - pose[0], self.y - pose[1]
                look = np.abs(wrap(np.arctan2(dy, dx) - pose[2])) < self.SEES
                look &= np.hypot(dx, dy) < self.FAR
                k = np.nonzero(look)[0]
                if len(k):
                    k = k[self.plan.sees(pose[0], pose[1], self.x[k], self.y[k])]
                    self.w[k] *= self.FADE
            # A place it has faced for a while without being able to see it clearly (the edge of a cupboard,
            # a gap it can't look into) would never be ruled out otherwise, and it would stare at it for ever.
            if self.goal is not None and abs(wrap(math.atan2(self.goal[1] - pose[1], self.goal[0] - pose[0]) - pose[2])) < 0.25 \
                    and math.hypot(pose[0] - self.stood[0], pose[1] - self.stood[1]) < 0.10 and seeing:
                self.stared += self.EVERY
                if self.stared > STARE_S:
                    self.w[np.hypot(self.x - self.goal[0], self.y - self.goal[1]) < 0.6] *= self.FADE
            else:
                self.stared, self.stood = 0.0, pose[:2]
        good = self.w > 0.05
        if good.sum() < 20:
            self._anywhere(pose)
        elif good.sum() < self.N * 0.7:       # let the ruled-out ones join those that are left
            k = self.rng.choice(np.nonzero(good)[0], (~good).sum(), p=self.w[good] / self.w[good].sum())
            for a in (self.x, self.y, self.v, self.w):
                a[~good] = a[k]
            self.h[~good] = self.h[k] + self.rng.normal(0, 0.5, len(k))

    def _anywhere(self, pose):
        """Nobody where they could have been: somewhere else in the free space that isn't in view, then."""
        r, plan = self.rng, self.plan
        i0, j0 = (int(v) for v in plan._ij(*pose[:2]))
        n = int(5.0 / CELL)
        i, j = np.nonzero(plan.wall[max(0, i0 - n):i0 + n, max(0, j0 - n):j0 + n] < -0.3)
        if len(i) < 50:
            return
        k = r.integers(0, len(i), self.N)
        self.x = (i[k] + max(0, i0 - n) - SIZE // 2 + 0.5) * CELL
        self.y = (j[k] + max(0, j0 - n) - SIZE // 2 + 0.5) * CELL
        self.h, self.w = r.uniform(-math.pi, math.pi, self.N), np.ones(self.N)
        self.goal = None

    def _walk(self, dt):
        r, plan = self.rng, self.plan
        # Walls seen at a slant have gaps in the map: thicken them, or the guesses leak out of the room.
        solid = cv.dilate((plan.wall > 1.0).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        turn = r.random(self.N) < 0.25 * dt
        self.h = self.h + r.normal(0, 0.5 * math.sqrt(dt), self.N) + turn * r.uniform(-1.8, 1.8, self.N)
        ahead = lambda h, m: solid[plan._ij(self.x + m * np.cos(h), self.y + m * np.sin(h))]
        hit = ahead(self.h, 0.35) | ahead(self.h, 0.2) | ahead(self.h, 0.1)
        side = np.where(r.random(self.N) < 0.5, 1.0, -1.0)
        for more in (0.5, -0.5, 1.0, -1.0, 1.6, -1.6, 2.4):     # along the wall, or back
            if not hit.any():
                break
            h = self.h + side * more
            ok = hit & ~(ahead(h, 0.35) | ahead(h, 0.2) | ahead(h, 0.1))
            self.h[ok], hit[ok] = h[ok], False
        v = np.where(hit, 0.0, self.v)
        self.x += v * np.cos(self.h) * dt
        self.y += v * np.sin(self.h) * dt
        i = plan._ij(self.x, self.y)
        # Nobody is inside a cupboard: closed in all round, or deep in what was never seen to be free.
        known = plan.wall < -0.3
        deep = cv.distanceTransform((~known).astype(np.uint8), cv.DIST_L2, 3) * CELL > 0.45
        part = cv.connectedComponents((~solid).astype(np.uint8), connectivity=4)[1]
        home = np.bincount(part[known & ~solid]).argmax() if (known & ~solid).any() else 1
        self.w *= np.where(solid[i], 0.5, 1.0) * np.where(deep[i], 0.75, 1.0) * np.where((part[i] != home) & ~solid[i], 0.3, 1.0)

    def where(self, pose):
        """(x, y, share of the guesses) of the place most worth looking at, or None when everything was looked at."""
        good = self.w > 0.05
        if good.sum() < 20:
            return None
        X, Y, W = self.x[good], self.y[good], self.w[good]
        i, j = np.floor(X / 0.6).astype(int), np.floor(Y / 0.6).astype(int)
        _, k = np.unique(i * 1000 + j, return_inverse=True)
        m = np.bincount(k, W)
        cx, cy = np.bincount(k, X * W) / m, np.bincount(k, Y * W) / m
        d = np.hypot(cx - pose[0], cy - pose[1])
        turn = np.abs(wrap(np.arctan2(cy - pose[1], cx - pose[0]) - pose[2]))
        score = m / (1.0 + 0.5 * d + 0.3 * turn)
        if self.goal is not None:
            score = score * np.where(np.hypot(cx - self.goal[0], cy - self.goal[1]) < 0.7, KEEP_TO, 1.0)     # don't dither
        b = int(np.argmax(score))
        self.goal = float(cx[b]), float(cy[b])
        return self.goal + (float(m[b] / m.sum()),)
