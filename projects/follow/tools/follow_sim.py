#!/usr/bin/env python3
"""Runs ON THE MAC. Lets the real tracker, motion control and safety code follow a simulated person.

    .venv/bin/python projects/follow/tools/follow_sim.py [rooms=24] [top=0.3] [keep=1.2] [slow] [walk] [cross] [toddler] [plain]

The person walks about a 6 x 6 m room with chair legs and toys, stopping now and then; in every
second room somebody else walks about too. The robot sees what the real one would: people only
within 56 degrees and not behind each other, boxes that miss 1 time in 8, pictures that reach the
control 0.1-0.6 s late ("slow": 6 a second, 0.3-0.6 s late, as measured on bad Wi-Fi), a lidar at 7 turns a second. Real code: mac/tracker.py, robot/link.py
(Target), follow.py, obstacles.py. "walk": in a 9 m room the person walks off at a normal pace
(1.1-1.4 m/s), turns a corner, stops, and does it again. "cross": every few
seconds the person walks past close in front of the robot. "corner": a block like a fridge or a kitchen
counter stands in the room; the person walks round it at an easy pace (0.7-1.1 m/s), resting now and then,
and is hidden behind it; 4 s after it lost them they wait for it. "direct": without the planner, straight at them. "toddler": the target is 85 cm
tall, keeps changing its mind, sits down suddenly and walks straight at the robot. "plain": without matching their speed or
going to where they were last seen. Simulated: Vision's boxes and looks, and Qwen (right 85% of the time).
"""
import math
import multiprocessing as mp
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "robot"), os.path.join(HERE, "..", "mac")]
import obstacles as O                                    # noqa: E402
from follow import Follower                              # noqa: E402
from link import Target                                  # noqa: E402
from tracker import Tracker                              # noqa: E402

PUSH = "nopush" not in sys.argv          # make up for the slow motor board, as safety.py does
O.Gate.BACK_KNOWN = "backfree" not in sys.argv     # back up only where its wheels have been
DT, RUN_S = 0.025, 60.0
TILT = math.radians(5.7)
wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi


def block(B, px, py, ux, uy):
    """Distance from (px, py) along directions (ux, uy) to the box B = (x1, y1, x2, y2), 99 if missed."""
    if B is None:
        return np.full(np.shape(ux), 99.0)
    ux, uy = np.where(np.abs(ux) < 1e-9, 1e-9, ux), np.where(np.abs(uy) < 1e-9, 1e-9, uy)
    p, q, r, s = (B[0] - px) / ux, (B[2] - px) / ux, (B[1] - py) / uy, (B[3] - py) / uy
    n, f = np.maximum(np.minimum(p, q), np.minimum(r, s)), np.minimum(np.maximum(p, q), np.maximum(r, s))
    return np.where((n < f) & (n > 0), n, 99.0)


def person_box(dx, dy, h=1.7, wide=0.42):
    """Box in the picture of a person at (dx, dy) from the camera, or None."""
    if dx < 0.35:
        return None
    u, w = 320 - 600 * dy / dx, 600 * wide / dx
    top = 240 - 600 * math.tan(min(1.4, math.atan2(h - 0.1, dx) - TILT))
    low = 240 + 600 * math.tan(math.atan2(0.1, dx) + TILT)
    b = (max(0, u - w / 2), max(0, top), min(640, u + w / 2), min(480, low))
    return b if b[2] - b[0] > 25 and b[3] - b[1] > 40 else None


def room(job):
    seed, top, keep, slow, walk, cross, plain, small, corner, direct = job
    ROOM = 9.0 if walk else 6.0
    rng = np.random.default_rng(1000 + seed)
    n_leg, n_low, n_man = 6, 4, 2 if seed % 2 else 1
    T = np.zeros((n_leg + n_low + n_man, 6))            # x, y, radius, tall, vx, vy
    T[:, :2] = rng.uniform(0.5, ROOM - 0.5, (len(T), 2))
    T[:, 2] = np.r_[rng.uniform(0.02, 0.05, n_leg), rng.uniform(0.04, 0.09, n_low), np.full(n_man, 0.12)]
    T[:, 3] = np.r_[np.ones(n_leg), np.zeros(n_low), np.ones(n_man)]
    x, y, a = 1.5, 3.0, 0.0
    T[np.hypot(T[:, 0] - x, T[:, 1] - y) < 0.7, 0] = 5.3
    men = list(range(n_leg + n_low, len(T)))
    T[men[0], :2] = 3.4, 3.1
    if n_man > 1:
        T[men[1], :2] = 3.6, 4.1
    B, ring, at_, way_ = None, None, 0, 1
    if corner:
        bw, bh = rng.uniform(0.7, 1.9, 2)                # a block in the middle, and the way round it
        B = (3.0 - bw / 2, 3.0 - bh / 2, 3.0 + bw / 2, 3.0 + bh / 2)
        g_ = rng.uniform(0.55, 0.85)
        ring = [(B[0] - g_, B[1] - g_), (B[2] + g_, B[1] - g_), (B[2] + g_, B[3] + g_), (B[0] - g_, B[3] + g_)]
        way_ = rng.choice([-1, 1])
        x, y, a = ring[0][0], ring[0][1], 0.0 if way_ > 0 else math.pi / 2
        T[men[0], :2] = np.array(ring[0]) + (np.array(ring[way_]) - ring[0]) * 0.6
        if n_man > 1:
            T[men[1], :2] = ring[2]
        for i in range(n_leg + n_low):                   # furniture stands along the walls, not where people walk
            T[i, rng.integers(2)] = rng.choice([0.15, ROOM - 0.15])
            if i % 4 == 0:                               # some of it a little in the way
                T[i, :2] = np.clip(T[i, :2], 0.45, ROOM - 0.45)
    look = [v / np.linalg.norm(v) for v in rng.normal(size=(n_man, 64))]
    view = rng.normal(size=64); view /= np.linalg.norm(view)
    legs_, mind = 0, 4.0
    goals, wait_t = [None] * n_man, [4.0] * n_man
    M = O.ObstacleMap(); G = O.Gate(M); F = Follower(planner=not direct); tgt = Target(); tr = Tracker(0)
    F.hear({"go": False, "keep": keep, "top": top}, 0.0)
    v = w = vs = 0.0; queue = [(0.0, 0.0, 0.0)] * 2
    dist, stamp, last_deg = np.zeros(360), np.full(360, -1e9), 0
    bias = rng.normal(0, 0.003); drift, swing = -math.radians(3), 3.4   # swing: rad per metre slid sideways, measured 2027-01-01
    # rad per metre: the real one drifts right
    depth_late, mail, qwen = [], [], None
    touching, mine, theirs = set(), [], 0
    n_all = inview = near = wrong = driving = 0; went = 0.0
    lost_since, lost = None, []
    for n in range(int(RUN_S / DT)):
        t = n * DT
        for j, i in enumerate(men):                      # people walk to places, pause, and walk round the robot
            if goals[j] is None and t > wait_t[j]:
                goals[j] = rng.uniform(0.6, ROOM - 0.6, 2), rng.uniform(0.4, 1.1)
                if walk and j == 0:                      # 3-5 m away from the robot, then 2 m sideways, then a rest
                    legs_ = 1 - legs_
                    h = math.atan2(T[i, 1] - y, T[i, 0] - x) + (rng.uniform(-0.4, 0.4) if legs_ else rng.choice([-1.4, 1.4]))
                    far = rng.uniform(3, 5) if legs_ else 2.0
                    goals[j] = np.clip(T[i, :2] + far * np.array([math.cos(h), math.sin(h)]), 0.7, ROOM - 0.7), rng.uniform(1.1, 1.4)
                if corner:
                    k_ = int(np.argmin([math.hypot(q[0] - T[i, 0], q[1] - T[i, 1]) for q in ring])) if j else at_
                    k_ = (k_ + (way_ if j == 0 else -way_)) % 4
                    goals[j] = np.array(ring[k_]) + rng.uniform(-0.1, 0.1, 2), rng.uniform(0.7, 1.1)
                    if j == 0:
                        at_ = k_
                if cross and j == 0:                     # past the robot, 0.85 m in front, and on to its other side
                    legs_ = 1 - legs_
                    if legs_:
                        side_ = 1.0 if -math.sin(a) * (T[i, 0] - x) + math.cos(a) * (T[i, 1] - y) >= 0 else -1.0
                    fx, fy = (0.85, 0.0) if legs_ else (0.1, -1.8 * side_)
                    goals[j] = (np.clip(np.array([x + math.cos(a) * fx - math.sin(a) * fy, y + math.sin(a) * fx + math.cos(a) * fy]),
                                        0.4, ROOM - 0.4), rng.uniform(0.9, 1.4))
            if small and j == 0 and t > mind:
                mind = t + 0.4 + rng.exponential(1.5); what = rng.random()
                T[i, 2], T[i, 4:] = 0.09, 0
                if what < 0.3:                           # sits down, or just stops
                    goals[j], wait_t[j] = None, 1e9
                    T[i, 2] = 0.16 if what < 0.15 else 0.09
                else:
                    to = (x, y) if what < 0.6 else rng.uniform(0.6, ROOM - 0.6, 2)
                    goals[j] = np.array(to, float), rng.uniform(0.3, 1.1)
            if corner and j == 0 and lost_since is not None and t - lost_since > 4:
                T[i, 4:] = 0                             # "where is it?": waits until it is found
            elif goals[j] is not None:
                (gx, gy), s = goals[j]
                h = math.atan2(gy - T[i, 1], gx - T[i, 0]); rx, ry = x - T[i, 0], y - T[i, 1]
                if not (small and j == 0) and math.hypot(rx, ry) < 0.75 and abs(wrap(math.atan2(ry, rx) - h)) < 1.2:
                    h = math.atan2(ry, rx) + (1.6 if wrap(h - math.atan2(ry, rx)) >= 0 else -1.6)
                T[i, 4:] = s * math.cos(h), s * math.sin(h)
                if math.hypot(gx - T[i, 0], gy - T[i, 1]) < 0.15:
                    goals[j], wait_t[j] = None, t + (rng.choice([0, 0, 3, 7]) if corner else 0 if (walk or cross) and legs_ and j == 0 else 8 if walk else rng.uniform(0.5, 5))
                    T[i, 4:] = 0
            T[i, :2] = np.clip(T[i, :2] + T[i, 4:] * DT, 0.3, ROOM - 0.3)
        queue.append((0, 0, 0)); wish_v, wish_w, wish_s = queue.pop(0)
        if PUSH:
            wish_s = O.push(wish_s, vs, O.PUSH_DRIVE, O.PUSH_DRIVE_MOST)
            wish_v, wish_w = O.push(wish_v, v, O.PUSH_DRIVE, O.PUSH_DRIVE_MOST), O.hold(wish_w, w + swing * vs, wish_s)
        up = abs(wish_v) > abs(v) and wish_v * v >= 0
        v += np.clip(wish_v - v, -2.6 * DT, 2.6 * DT) if not up else (wish_v - v) * DT / 0.45
        vs += np.clip(wish_s - vs, -2.6 * DT, 2.6 * DT) if abs(wish_s) < abs(vs) or wish_s * vs < 0 else (wish_s - vs) * DT / 0.45
        w += (wish_w - w) * DT / 0.55 if abs(wish_w) > abs(w) and wish_w * w >= 0 else np.clip(wish_w - w, -10 * DT, 10 * DT)
        a += (w + drift * v + swing * vs) * DT; x += (v * math.cos(a) - vs * math.sin(a)) * DT; y += (v * math.sin(a) + vs * math.cos(a)) * DT; went += math.hypot(v, vs) * DT
        M.moved(t, v, 0.93 * vs, w + drift * v + swing * vs + bias + rng.normal(0, 0.007), DT)
        tgt.moved(t, [M.x, M.y, M.a])
        c, s = math.cos(a), math.sin(a)
        dx, dy = T[:, 0] - x, T[:, 1] - y
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        px, py = np.clip(lx, -O.TAIL, O.NOSE), np.clip(ly, -O.HALF_WID, O.HALF_WID)
        hit = set(np.nonzero(np.hypot(lx - px, ly - py) - T[:, 2] <= 0)[0].tolist())
        if max(abs(x - ROOM / 2), abs(y - ROOM / 2)) > ROOM / 2 - 0.17:
            hit.add(-1)
        if B and math.hypot(x - min(max(x, B[0]), B[2]), y - min(max(y, B[1]), B[3])) < 0.12:
            hit.add(-2)
        for i in hit - touching:
            if i < 0:
                mine.append(("wall" if i == -1 else "block", math.hypot(v, vs))); continue
            ux, uy = lx[i] - px[i], ly[i] - py[i]; L = math.hypot(ux, uy) or 1.0
            robot = ((v - w * py[i]) * ux + (vs + w * px[i]) * uy) / L
            thing = -((c * T[i, 4] + s * T[i, 5]) * ux + (-s * T[i, 4] + c * T[i, 5]) * uy) / L
            if thing > 0.05 and robot < 0.10:
                theirs += 1
            elif robot > 0.02:
                mine.append(("person" if i in men else "leg" if T[i, 3] else "low", robot))
        touching = hit
        end = last_deg + 360 * DT * 7.1
        degs = np.arange(math.ceil(last_deg), math.ceil(end)); last_deg = end
        A = a - np.radians(degs); ux, uy = np.cos(A), np.sin(A)
        with np.errstate(divide="ignore"):
            r = np.minimum(np.where(ux > 0, (ROOM - x) / ux, -x / ux), np.where(uy > 0, (ROOM - y) / uy, -y / uy))
        ox, oy, R = dx[T[:, 3] > 0], dy[T[:, 3] > 0], T[T[:, 3] > 0, 2]
        b = ux[:, None] * ox + uy[:, None] * oy; q = b * b - (ox ** 2 + oy ** 2 - R ** 2)
        r = np.minimum(r, np.where((q > 0) & (b > 0), b - np.sqrt(np.maximum(q, 0)), 99).min(axis=1))
        r = np.minimum(r, block(B, x, y, ux, uy)) + rng.normal(0, 0.008, len(r))
        r[rng.random(len(r)) < 0.1] = 0
        k = degs.astype(int) % 360; dist[k], stamp[k] = r, t
        M.add_lidar(dist, stamp); G.lidar_t = G.board_t = t
        cx, cy = lx - O.CAM_X, ly
        L_ = np.hypot(cx, cy)
        sees = block(B, x + O.CAM_X * c, y + O.CAM_X * s, (c * cx - s * cy) / L_, (s * cx + c * cy) / L_) > L_    # not behind the block
        if F.plan and n % 4 == 0:
            F.plan.see_lidar(M.echoes(t), (M.x, M.y, M.a), t)
        if n % 2 == 0:                                   # depth to the obstacle map
            pts = []
            for i in np.nonzero((np.hypot(cx, cy) < O.CAM_FAR) & (cx > 0.6))[0]:
                for f in np.linspace(-1, 1, 5):
                    if abs(math.atan2(cy[i] + f * T[i, 2], cx[i])) < O.CAM_HALF_FOV and sees[i]:
                        pts.append((O.CAM_X + cx[i] - T[i, 2], cy[i] + f * T[i, 2], T[i, 3]))
            if B:
                f = np.linspace(-1, 1, 25) * (O.CAM_HALF_FOV - 0.01)
                r = block(B, x + O.CAM_X * c, y + O.CAM_X * s, np.cos(a + f), np.sin(a + f))
                ok = (r < O.CAM_FAR) & (r > 0.6)
                pts += list(zip(O.CAM_X + r[ok] * np.cos(f[ok]), r[ok] * np.sin(f[ok]), np.ones(ok.sum())))
            depth_late.append((t, np.array(pts, float).reshape(-1, 3)))
        while depth_late and t - depth_late[0][0] >= 0.08:
            M.add_depth(depth_late[0][1], depth_late[0][0])
            if F.plan:
                F.plan.see_depth(depth_late[0][1], tgt.pose_at(depth_late[0][0]), t)
            G.depth_t = depth_late.pop(0)[0]
        if n % (7 if slow else 3) == 0:                  # a picture for the Mac
            found, depth = [], np.zeros((480, 640), np.uint16)
            for j in sorted(range(n_man), key=lambda j: -cx[men[j]]):
                i = men[j]; bx = person_box(cx[i], cy[i], *((0.55 if T[i, 2] > 0.12 else 0.85, 0.28) if small and j == 0 else ()))
                if bx is None or not sees[i]:
                    continue
                X1, Y1, X2, Y2 = [int(q) for q in bx]
                depth[Y1:Y2, X1:X2] = int(cx[i] * 1000) if cx[i] > 0.6 else 0
                found = [p for p in found if min(p["box"][2], X2) - max(p["box"][0], X1) < 0.6 * (p["box"][2] - p["box"][0])]
                legs = Y1 <= 3
                # As alike as in rec-130221 (closest of the last 8 looks): same person 0.3, now and then 0.45; other person 0.5
                e = look[j] + 0.9 * (look[0] + look[-1]) + (1.2 * view if legs else 0) + rng.normal(size=64) * 0.065 * rng.lognormal(0, 0.25)
                if rng.random() > 0.12:
                    found.append(dict(box=[X1, Y1, X2, Y2], conf=0.9, outline=0.5, print=e / np.linalg.norm(e), ref=j, who=j))
            scan = {int(i): float(dist[i]) for i in range(360) if t - stamp[i] < 0.2 and dist[i] > 0.15}
            took = rng.uniform(0.3, 0.6) if slow else 0.10 + rng.exponential(0.02) + (rng.uniform(0.2, 0.5) if rng.random() < 0.02 else 0)
            out = tr.update(t, found, depth, scan, tgt.pose_at(t)[2], tgt.pose_at(t)[:2])
            if not tr.chosen and t > 1.0:
                me = [p for p in found if p["who"] == 0]
                if me and tr.choose(me[0]["box"]):
                    out = tr.report(t, tgt.pose_at(t)[2])
            if tr.chosen and not tr.knows_others and out["state"] in ("search", "check"):
                here = [k for k in tr.tracks if k.seen_t == t and k.hits >= 6]     # you click, 1.5 s later
                if here and here[0].ref == 0 and t - (lost_since or t) > 1.5:
                    tr.choose(here[0].box); out = tr.report(t, tgt.pose_at(t)[2])
            if qwen and t > qwen[0]:
                tr.answer(qwen[1], qwen[2]); qwen = None
            if qwen is None:
                q_ = tr.question(t)
                if q_:
                    good = (q_.ref == 0) == (rng.random() < 0.85)
                    qwen = (t + 0.3, q_.id, (1.2 if good else -1.2) + rng.normal(0, 0.4))
            who = out["track"].ref if out["track"] else None
            mail.append((max(t + took, mail[-1][0] if mail else 0), {"t": t, "state": out["state"], "bearing": out["bearing"], "dist": out["dist"], "alone": tr.alone(t)}))
            if tr.chosen:
                true_b = abs(math.atan2(cy[men[0]], cx[men[0]]))
                n_all += 1; inview += true_b < 0.45 and bool(sees[men[0]])      # and not hidden by the block
                d_ = math.hypot(lx[men[0]], ly[men[0]]); near += d_ < keep + 0.6
                wrong += out["state"] == "follow" and who != 0
                driving += out["state"] == "follow"
                if out["state"] == "follow" and who == 0:
                    if lost_since is not None:
                        lost.append(t - lost_since)
                    lost_since = None
                elif lost_since is None:
                    lost_since = t
        while mail and t >= mail[0][0]:
            tgt.hear(mail.pop(0)[1], t)
            F.hear({"go": t > 1.5, "keep": keep, "top": top}, t)
        seen_ = tgt.now(t)
        if plain and seen_:
            seen_.update(away=0.0, spot=None)
        wish = F.step(t, seen_, (M.x, M.y, M.a))
        if wish:
            G.ask(wish[0], wish[1], t, wish[2])
        vx, vz, vy, _ = G.decide(t)
        queue[-1] = (vx, vz, vy)
    if lost_since is not None:
        lost.append(RUN_S - lost_since)
    return dict(two=n_man > 1, mine=mine, theirs=theirs, went=went, inview=inview / n_all, near=near / n_all,
                follow=driving / n_all, wrong=wrong / n_all, lost=lost, seed=seed)


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 24
    top = float(sys.argv[2]) if len(sys.argv) > 2 else 0.3
    keep = float(sys.argv[3]) if len(sys.argv) > 3 else 1.2
    slow, walk, cross, plain = [k in sys.argv for k in ("slow", "walk", "cross", "plain")]
    small, corner, direct = [k in sys.argv for k in ("toddler", "corner", "direct")]
    with mp.Pool(4) as pool:
        out = pool.map(room, [(s, top, keep, slow, walk, cross, plain, small, corner, direct) for s in range(n)], chunksize=1)
    print("%d rooms of %.0f s, up to %.1f m/s, keeping %.1f m" % (n, RUN_S, top, keep))
    for two in (False, True):
        r = [o for o in out if o["two"] == two]
        lost = sorted(q for o in r for q in o["lost"] if q > 0.3)
        mean = lambda k: 100 * float(np.mean([o[k] for o in r]))
        print("%s: target in view %.0f%%, within %.1f m %.0f%%, sure of them %.0f%%, WRONG %.1f%% | lost %d times, back after %.1f s (median), %.1f s (9 in 10) | drove %.0f m, bumps %s, walked into %d"
              % ("two people" if two else "one person", mean("inview"), keep + 0.6, mean("near"), mean("follow"), mean("wrong"), len(lost),
                 lost[len(lost) // 2] if lost else 0, lost[int(len(lost) * 0.9)] if lost else 0, sum(o["went"] for o in r),
                 [("%s %.2f" % h) for o in r for h in o["mine"]], sum(o["theirs"] for o in r)))


if __name__ == "__main__":
    main()
