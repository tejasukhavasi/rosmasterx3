#!/usr/bin/env python3
"""Runs on the Mac, nothing moves: the rules before and during GO. BUGS.md S1, S3, S7.

    .venv/bin/python projects/follow/tools/go_check.py
"""
import glob
import math
import os
import sys

import cv2 as cv
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "robot"))
import obstacles as O                                    # noqa: E402
from follow import Follower                              # noqa: E402
from link import Target                                  # noqa: E402
from planner import Planner                              # noqa: E402
from safety import Battery                               # noqa: E402

bad = 0


def check(name, ok, more=""):
    global bad
    bad += not ok
    print("%-4s %s%s" % ("ok" if ok else "BAD", name, "   " + str(more) if more != "" else ""))


def battery(readings, moving=False, b=None, t=0.0):
    b = b or Battery()
    for v in readings:
        why = b.read(v, t, moving)
        t += 0.5
    return b, why, t


def ready(clear=3.0, t=1.0):
    """A gate with every sensor fresh, in the middle of a round room."""
    g = O.Gate(O.ObstacleMap())
    g.map.add_lidar([clear] * 360, [t] * 360)
    g.lidar_t = g.depth_t = g.board_t = t
    return g


# --- battery
check("one reading isn't enough", battery([12.0])[1] != "")
check("12.0 V will do", battery([12.0] * 3)[1] == "")
check("10.3 V, as on walk 2, won't", "10.3" in battery([10.3] * 5)[1])
check("no reading won't", battery([0.0] * 5)[1] != "" and battery([None] * 5)[1] != "")
b, _, t = battery([11.5] * 5)
b, why, t = battery([10.9, 9.8, 10.9, 10.5, 9.9, 10.5], True, b, t)
check("single dips while the motors pull hard don't stop it", why == "", why)
b, why, t = battery([10.1] * 3, True, b, t)
check("10.1 V for 1.5 s on the way stops it", why != "", why)
b, why, t = battery([10.6] * 30, False, b, t)
check("and it stays stopped when the voltage recovers to 10.6 V", why != "")
b, _, t = battery([11.5] * 5)
b, why, t = battery([10.5] * 30, False, b, t)
check("parked until 10.5 V: won't set off again", why != "")
g = ready(); g.flat = "battery"; g.ask(0.3, 0, 1.0)
check("the gate drives nowhere on a flat battery", g.decide(1.0)[:3] == (0, 0, 0))

# --- before GO
check("everything in order: nothing missing", ready().missing(1.0) == [], ready().missing(1.0))
g = ready(); g.lidar_t = g.depth_t = g.board_t = -9.0
check("no sensors: all named", len(g.missing(1.0)) == 3, g.missing(1.0))
g = ready(0.20)
check("walls 30 cm all round: room enough", ready(0.30).missing(1.0) == [])
check("walls 20 cm all round: no room to turn", any("turn" in m for m in g.missing(1.0)), g.missing(1.0))
k = Target(); k.moved(0.0, (0, 0, 0))
for i in range(30):
    k.hear({"t": i / 15.0 - 0.1, "state": "idle"}, i / 15.0)
check("15 pictures a second, 0.1 s late: link fine", k.slow(2.0) == "", k.slow(2.0))
check("then nothing for 1.5 s: slow", "slow" in k.slow(3.5), k.slow(3.5))
k = Target(); k.moved(0.0, (0, 0, 0))
for i in range(30):
    k.hear({"t": i / 15.0 - 0.7, "state": "idle"}, i / 15.0)
check("0.7 s late: slow", "late" in k.slow(2.0), k.slow(2.0))

say = {"go": False, "keep": 1.2, "top": 0.5}
see = {"state": "follow", "bearing": 0.0, "dist": 2.5, "age": 0.1, "away": 0.0, "spot": None, "alone": True, "round": 0.0, "at": (2.5, 0.0)}


def press(missing, then=None):
    f = Follower(); f.missing = list(missing)
    f.hear(say, 0.0); f.hear(dict(say, go=True), 0.1)
    if then:
        then(f)
    out = None
    for i in range(20):
        f.hear(dict(say, go=True), 0.1 + i * 0.05)
        out = f.step(0.1 + i * 0.05, see, (0.0, 0.0, 0.0))
    return f, out


f, out = press([])
check("GO with nothing missing: drives", out is not None and out[0] > 0.1, out)
f, out = press(["battery at 10.3 V"])
check("GO with something missing: refused by the robot itself", out is None and "10.3" in f.doing, f.doing)
f.missing = []; f.hear(dict(say, go=True), 2.0)
check("  put right, but GO not pressed again: still stands", f.step(2.0, see, (0, 0, 0)) is None)
f.hear(say, 2.1); f.hear(dict(say, go=True), 2.2)
check("  pressed again: drives", f.step(2.2, see, (0, 0, 0)) is not None)
f, out = press([], lambda f: f.halt("battery at 10.1 V"))
check("battery runs down on the way: GO ends and says why", out is None and "10.1" in f.doing, f.doing)

# --- where the floor ends
edge = np.array([[0.45, y, O.DROP] for y in np.arange(-0.2, 0.21, 0.04)])
g = ready(); g.ask(0.5, 0, 1.0)
g.map.views = [(0.9, -1.0, 0.0, 0.0)]                   # it has looked at this floor
free = g.decide(1.0)[0]
for i in range(2):
    g.map.add_depth(edge, 1.0)
twice = g.decide(1.0)[0]
g.map.add_depth(edge, 1.0)
near = g.decide(1.0)
check("a drop 45 cm ahead slows it, once seen in 3 pictures", free > 0.4 and twice == free and near[0] < 0.3, (free, twice, near[0]))
x = 0.0
for i in range(400):                                    # drive at it for 10 s, never seeing it again
    t = 1.0 + i * 0.025
    g.lidar_t = g.depth_t = g.board_t = t
    g.ask(0.5, 0, t)
    v = g.decide(t)[0]
    g.map.moved(t, v, 0, 0, 0.025)
x = g.map.x + O.NOSE
check("it stops before it and remembers it", 0.20 <= 0.45 - x < 0.35, "nose %.2f m from the edge" % (0.45 - x))
p = Planner()
for i in range(3):
    p.see_lidar([(3 * math.cos(a), 3 * math.sin(a)) for a in np.linspace(-3.1, 3.1, 300)], (0, 0, 0), i)
p.plan(3.0, (0, 0, 0), (1.5, 0.0)); straight = p.length
wide = np.array([[0.6, y, O.DROP] for y in np.arange(-0.5, 0.51, 0.04)])
for i in range(3):
    p.see_depth(wide, (0, 0, 0), 3.0 + i)
p.see_depth(np.zeros((0, 3)), (0, 0, 0), 7.0)           # looked there again and saw nothing odd
p.plan(8.0, (0, 0, 0), (1.5, 0.0))
off = min(math.hypot(q[0] - 0.6, q[1] - y) for q in p.route for y in np.arange(-0.5, 0.51, 0.04)) if len(p.route) else 9
check("the planner goes round a drop", p.length is None or (p.length > straight + 0.3 and off > 0.15), (straight, p.length))

def staircase(top, speed, seed, deep=0.9):
    """Depth picture of a floor that ends `top` m ahead of the lidar, with the hall floor `deep` m lower (a door mat there reads, the wood doesn't)."""
    rng = np.random.default_rng(seed)
    t, m, gate = 0.0, O.ObstacleMap(), None
    gate = O.Gate(m)
    v_, u_ = np.mgrid[0:480, 0:640]
    tilt = O.CAM_TILT + math.radians(rng.uniform(-0.7, 0.7))             # the camera isn't exactly as measured
    down = (v_ - 240) / O.CAM_F * math.cos(tilt) - math.sin(tilt); ahead = math.cos(tilt) + (v_ - 240) / O.CAM_F * math.sin(tilt)
    real = 0.0; late = []
    for n in range(int(12 / 0.025)):
        t = n * 0.025
        if n % 3 == 0:
            with np.errstate(divide="ignore", invalid="ignore"):
                z = np.where(down > 1e-3, (O.CAM_H + deep) / down, 9.9)
                over = O.CAM_H / np.maximum(down, 1e-3) * ahead > top - real - O.CAM_X
            z = np.where((down > 1e-3) & over & (z < 4) & (rng.random(z.shape) < 0.3), z * (1 + rng.normal(0, 0.01, z.shape)), 0)
            late.append((t, O.drop_cells(O.depth_drops((z * 1000).astype(np.uint16)))))
        if late and t - late[0][0] >= 0.08:
            m.add_depth(late[0][1], late[0][0]); gate.depth_t = late.pop(0)[0]
        m.add_lidar([3.0] * 360, [t] * 360); gate.lidar_t = gate.board_t = t
        gate.ask(speed, 0, t)
        v = gate.decide(t)[0]
        real += v * rng.uniform(0.97, 1.03) * 0.025
        m.moved(t, v, 0, 0, 0.025)
    return top - real - O.NOSE


for speed in (0.3, 0.7):
    left = [staircase(1.8, speed, s) for s in range(4)]
    # 0.9 m deep, the camera reads the bottom only once the edge is 0.4 m away. Fast, that is too late for 20 cm.
    check("simulated stairs at %.1f m/s, mat at the bottom: stops %s" % (speed, "20 cm before them" if speed < 0.5 else "before them, but NOT 20 cm"),
          min(left) >= (0.20 if speed < 0.5 else 0.05), "nose %s m from the edge" % ", ".join("%.2f" % q for q in left))

# --- backing up
g = ready(); g.ask(-0.15, 0, 1.0)
check("just switched on: won't back up", g.decide(1.0)[0] == 0, g.decide(1.0)[3])
for i in range(100):
    g.map.moved(1.0 + i * 0.01, 0.5, 0, 0, 0.01)
g.lidar_t = g.depth_t = g.board_t = 2.0
g.map.add_lidar([3.0] * 360, [2.0] * 360)
n, x0 = 0, g.map.x
while n < 1000:
    t = 2.0 + n * 0.025
    g.lidar_t = g.depth_t = g.board_t = t
    g.ask(-0.15, 0, t)
    v = g.decide(t)[0]
    if v == 0:
        break
    g.map.moved(t, v, 0, 0, 0.025); n += 1
check("after 50 cm ahead it may go back the same way, and no further", -0.02 <= g.map.x <= 0.10, "back to %.2f m" % g.map.x)

# --- real pictures, whole picture and not only straight ahead
top = os.path.join(HERE, "..", "..", "..", "pi_reports")
floor, counter = [0, 0], [0, 0]
for d in sorted(glob.glob(top + "/rec-*") + glob.glob(top + "/lost/*")):
    kind = counter if os.path.basename(d).startswith("1231-1") and not os.path.basename(d).startswith("1231-17") else floor
    for q in sorted(glob.glob(d + "/*depth.png"))[::3]:
        kind[0] += 1
        kind[1] += len(O.drop_cells(O.depth_drops(cv.imread(q, cv.IMREAD_UNCHANGED)))) > 0
check("saved pictures on the floor: no false alarm", floor[1] == 0, "%d of %d" % (floor[1], floor[0]))
check("saved pictures on the counter: edge seen", counter[1] == counter[0] > 0, "%d of %d" % (counter[1], counter[0]))
print("All fine" if not bad else "%d BAD" % bad)
sys.exit(bool(bad))
