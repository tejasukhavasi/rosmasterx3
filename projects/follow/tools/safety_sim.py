#!/usr/bin/env python3
"""Runs ON THE MAC. Lets the real safety code (robot/obstacles.py) drive a simulated robot
through random rooms and counts bumps.

    .venv/bin/python projects/follow/tools/safety_sim.py [rooms=48]

Each room is 5 x 5 m with table legs (the lidar and the depth camera see them), low toys
(only the depth camera sees them) and, in half the rooms, people walking about. A reckless
driver asks for up to 0.7 m/s towards random places, straight through everything. The simulated
robot starts and stops the way the real one was measured to; the lidar misses 1 echo in 10.
A bump counts against the robot when it was moving towards what it touched; people who walk
into it are counted apart. "old guard" is follow_bot.py's lidar_guard, for comparison.
"""
import math
import multiprocessing as mp
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot"))
import obstacles as O                                    # noqa: E402

PUSH = "nopush" not in sys.argv          # make up for the slow motor board, as safety.py does
O.Gate.BACK_KNOWN = "backfree" not in sys.argv     # back up only where its wheels have been
DT, RUN_S, ROOM = 0.025, 60.0, 5.0


def old_guard(p, vx, vz):
    lane = p[np.abs(p[:, 1]) <= 0.18]
    front = lane[lane[:, 0] > 0, 0].min(initial=9)
    rear = (-lane[lane[:, 0] <= 0, 0]).min(initial=9)
    if vx > 0:
        vx = 0.0 if front <= 0.4 else vx * min(1, (front - 0.4) / 0.4)
    if vx < 0 and rear <= 0.4:
        vx = 0.0
    return vx, vz


def room(job):
    seed, people, guard = job
    rng = np.random.default_rng(seed)
    n_leg, n_low, n_man = 8, 6, (2 if people else 0)
    # things: x, y, radius, tall, vx, vy. A person is one leg-pair-sized circle.
    T = np.zeros((n_leg + n_low + n_man, 6))
    T[:, :2] = rng.uniform(0.5, ROOM - 0.5, (len(T), 2))
    T[:, 2] = np.r_[rng.uniform(0.02, 0.05, n_leg), rng.uniform(0.04, 0.09, n_low), np.full(n_man, 0.12)]
    T[:, 3] = np.r_[np.ones(n_leg), np.zeros(n_low), np.ones(n_man)]
    x, y, a = 2.5, 2.5, rng.uniform(-3, 3)
    T[np.hypot(T[:, 0] - x, T[:, 1] - y) < 0.6, 0] = 0.4
    v = w = vs = 0.0
    queue = [(0.0, 0.0, 0.0)] * 2                            # orders reach the wheels 0.05 s late
    M = O.ObstacleMap(); G = O.Gate(M)
    turn_s = 1.0 / rng.choice([4.7, 7.1])
    bias, slip = rng.normal(0, 0.005), rng.uniform(0.95, 1.05)
    dist, stamp, last_deg = np.zeros(360), np.full(360, -1e9), 0
    goal, goal_t = rng.uniform(0.3, ROOM - 0.3, 2), 0.0
    late = []                                            # depth pictures on their way, 0.08 s
    touching = set(); mine = []; theirs = 0; went = 0.0; stuck = 0.0
    seen_lidar, seen_depth, lidar_xy = np.zeros((360, 3)), None, None
    for n in range(int(RUN_S / DT)):
        t = n * DT
        # people walk, and turn round at walls
        for i in range(n_leg + n_low, len(T)):
            if n % 120 == 0:
                h, s = rng.uniform(-3.2, 3.2), rng.choice([0, 0.6, 1.2])
                T[i, 4:] = s * math.cos(h), s * math.sin(h)
            for k in (0, 1):
                if not 0.3 < T[i, k] + T[i, 4 + k] * DT < ROOM - 0.3:
                    T[i, 4 + k] *= -1
            T[i, :2] += T[i, 4:] * DT
        # what the wheels do: slow to start, quick to stop
        queue.append((0, 0, 0)); wish_v, wish_w, wish_s = queue.pop(0)
        if PUSH:
            wish_s = O.push(wish_s, vs, O.PUSH_DRIVE, O.PUSH_DRIVE_MOST)
            wish_v, wish_w = O.push(wish_v, v, O.PUSH_DRIVE, O.PUSH_DRIVE_MOST), O.hold(wish_w, w + 3.4 * vs, wish_s)
        up = abs(wish_v) > abs(v) and wish_v * v >= 0
        v += np.clip(wish_v - v, -2.6 * DT, 2.6 * DT) if not up else (wish_v - v) * DT / 0.45
        w += (wish_w - w) * DT / 0.55 if abs(wish_w) > abs(w) and wish_w * w >= 0 else np.clip(wish_w - w, -10 * DT, 10 * DT)
        vs += np.clip(wish_s - vs, -2.6 * DT, 2.6 * DT) if abs(wish_s) < abs(vs) or wish_s * vs < 0 else (wish_s - vs) * DT / 0.45
        a += (w + 3.4 * vs) * DT; x += (v * math.cos(a) - vs * math.sin(a)) * DT; y += (v * math.sin(a) + vs * math.cos(a)) * DT; went += math.hypot(v, vs) * DT
        M.moved(t, v * slip, 0.9 * vs, w + 3.4 * vs + bias + rng.normal(0, 0.007), DT)
        c, s = math.cos(a), math.sin(a)
        # --- bumps
        dx, dy = T[:, 0] - x, T[:, 1] - y
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        px, py = np.clip(lx, -O.TAIL, O.NOSE), np.clip(ly, -O.HALF_WID, O.HALF_WID)
        gap = np.hypot(lx - px, ly - py) - T[:, 2]
        wall = max(abs(ex * c - sy * O.HALF_WID * s + x - ROOM / 2) for ex in (-O.TAIL, O.NOSE) for sy in (-1, 1)), \
            max(abs(ex * s + sy * O.HALF_WID * c + y - ROOM / 2) for ex in (-O.TAIL, O.NOSE) for sy in (-1, 1))
        hit = set(np.nonzero(gap <= 0)[0].tolist()) | ({-1} if max(wall) >= ROOM / 2 else set())
        for i in hit - touching:
            if i < 0:
                mine.append(("wall", math.hypot(v, vs))); continue
            # speed of the touched spot on the robot towards the thing, and of the thing towards it
            ux, uy = lx[i] - px[i], ly[i] - py[i]; L = math.hypot(ux, uy) or 1.0
            robot = ((v - w * py[i]) * ux + (vs + w * px[i]) * uy) / L
            tvx, tvy = c * T[i, 4] + s * T[i, 5], -s * T[i, 4] + c * T[i, 5]
            thing = -(tvx * ux + tvy * uy) / L
            if thing > 0.05 and robot < 0.10:
                theirs += 1
            elif robot > 0.02:
                mine.append(("person" if i >= n_leg + n_low else "low" if not T[i, 3] else "leg", robot))
        touching = hit
        # --- lidar: the directions it swept in this step, clockwise
        end = last_deg + 360 * DT / turn_s
        degs = np.arange(math.ceil(last_deg), math.ceil(end)); last_deg = end
        if len(degs):
            A = a - np.radians(degs); ux, uy = np.cos(A), np.sin(A)
            with np.errstate(divide="ignore"):
                r = np.minimum(np.where(ux > 0, (ROOM - x) / ux, -x / ux), np.where(uy > 0, (ROOM - y) / uy, -y / uy))
            ox, oy, R = T[T[:, 3] > 0, 0] - x, T[T[:, 3] > 0, 1] - y, T[T[:, 3] > 0, 2]
            b = ux[:, None] * ox + uy[:, None] * oy; q = b * b - (ox ** 2 + oy ** 2 - R ** 2)
            r = np.minimum(r, np.where((q > 0) & (b > 0), b - np.sqrt(np.maximum(q, 0)), 99).min(axis=1))
            r += rng.normal(0, 0.008, len(r)); r[rng.random(len(r)) < 0.1] = 0
            k = degs.astype(int) % 360; dist[k], stamp[k] = r, t
            M.add_lidar(dist, stamp); G.lidar_t = t
        # --- depth camera, 15 a second: the near side of things in view, unless a nearer thing hides them
        if n % 3 == 0:
            cx, cy = lx - O.CAM_X, ly
            rr, bb = np.hypot(cx, cy), np.arctan2(cy, cx)
            pts = []
            for i in np.nonzero((rr - T[:, 2] < O.CAM_FAR) & (np.abs(bb) < O.CAM_HALF_FOV + 0.1))[0]:
                for f in np.linspace(-1, 1, 7):
                    e = bb[i] + f * math.asin(min(1, T[i, 2] / max(rr[i], T[i, 2])))
                    d = rr[i] - T[i, 2] * math.sqrt(max(0, 1 - f * f)) + rng.normal(0, 0.01)
                    near = (np.abs(bb - bb[i]) < 0.04) & (rr < rr[i] - 0.1) & (T[:, 3] >= T[i, 3])
                    if d * math.cos(e) > 0.6 and abs(e) < O.CAM_HALF_FOV and not near.any():
                        pts.append((O.CAM_X + d * math.cos(e), d * math.sin(e), T[i, 3]))
            late.append((t, np.array(pts, float).reshape(-1, 3)))
        if late and t - late[0][0] >= 0.08:
            M.add_depth(late[0][1], late[0][0]); G.depth_t = late.pop(0)[0]
        G.board_t = t
        # --- the reckless driver: heads for a random place, looks at nothing
        if t > goal_t or math.hypot(goal[0] - x, goal[1] - y) < 0.3:
            goal, goal_t = rng.uniform(0.3, ROOM - 0.3, 2), t + rng.uniform(3, 8)
        e = (math.atan2(goal[1] - y, goal[0] - x) - a + math.pi) % (2 * math.pi) - math.pi
        want = (0.7 * max(0.0, 1 - abs(e)), float(np.clip(2.5 * e, -1.6, 1.6)))
        if seed % 4 == 3 and t % 10 < 2:
            want = (-0.15, 0.5)                          # sometimes it backs up as well
        vy = 0.0
        if guard == "new":
            if seed % 4 in (1, 2):                       # drives at it slantwise, turned up to 80 degrees away from it
                e += 1.4 * math.sin(t * 0.7)
                e = (e + math.pi) % (2 * math.pi) - math.pi
                want = (0.5 * math.cos(e), 0.8 * math.cos(t * 0.7)); G.ask(want[0], want[1], t, 0.5 * math.sin(e))
            else:
                G.ask(want[0], want[1], t)
            vx, vz, vy, note = G.decide(t)
        else:
            k = t - M.l_t < O.LIDAR_KEEP_S
            dx, dy = M.l_xy[k, 0] - M.x, M.l_xy[k, 1] - M.y; ca, sa = math.cos(M.a), math.sin(M.a)
            vx, vz = old_guard(np.column_stack([ca * dx + sa * dy, -sa * dx + ca * dy]), *want)
        stuck += DT * (abs(vx) < 0.02 and abs(vz) < 0.05 and (abs(want[0]) > 0.05 or abs(want[1]) > 0.1))
        queue[-1] = (vx, vz, vy)
    return people, guard, mine, theirs, went, stuck


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 48
    jobs = [(s, s % 2 == 1, g) for g in ("new", "old guard") for s in range(n)]
    with mp.Pool(max(1, (os.cpu_count() or 4) - 2)) as pool:
        out = pool.map(room, jobs, chunksize=2)
    print("%d rooms of %.0f s each" % (n, RUN_S))
    for g in ("new", "old guard"):
        for ppl in (False, True):
            r = [o for o in out if o[0] == ppl and o[1] == g]
            hits = [h for o in r for h in o[2]]
            kinds = {k: sum(h[0] == k for h in hits) for k in ("wall", "leg", "low", "person")}
            print("%-9s %-11s bumps %3d %s fastest %.2f m/s | walked into %d | drove %.0f m | boxed in %.0f%% of the time"
                  % (g, "with people" if ppl else "no people", len(hits), kinds, max([h[1] for h in hits], default=0),
                     sum(o[3] for o in r), sum(o[4] for o in r), 100 * sum(o[5] for o in r) / RUN_S / len(r)))


if __name__ == "__main__":
    main()
