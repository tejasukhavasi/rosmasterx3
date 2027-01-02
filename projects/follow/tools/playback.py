#!/usr/bin/env python3
# coding=utf-8
"""Runs ON THE MAC. Opens what robot/recorder.py kept of a drive (pi_reports/recordings/<time>/).

    .venv/bin/python projects/follow/tools/playback.py check [folder]    is it whole, and do the sensors line up in time?
    .venv/bin/python projects/follow/tools/playback.py again [folder]    the same through today's follow.py and planner.py:
                                                                    where would it have wished for something else?
    .venv/bin/python projects/follow/tools/playback.py video [folder]    the picture, the room from above and the speeds, as video.mp4
    .venv/bin/python projects/follow/tools/playback.py robot [folder]    pretends to be the robot, for mac/live.py to connect to

Without a folder: the newest. Recordings show whoever was there: they stay on this Mac.
In other programs:  s = Session(folder); s.rows["robot"], s.picture(row), s.depth(row), s.at("robot", t)
"""
import argparse
import bisect
import collections
import glob
import json
import math
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import cv2 as cv
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "robot"))
WHERE = os.path.join(HERE, "..", "..", "..", "pi_reports", "recordings")
# The longest s without news from each that still counts as whole, and how far apart two sensors may be.
GAPS, APART = {"color": 0.25, "depth": 0.25, "robot": 0.10, "scan": 0.30}, 0.05


class Session(object):
    def __init__(self, folder):
        self.folder = folder
        self.about = json.load(open(os.path.join(folder, "session.json")))
        self.log, self.torn = [], 0
        size = {k: os.path.getsize(os.path.join(folder, k + ".bin")) for k in ("color", "depth")}
        with open(os.path.join(folder, "log.jsonl"), "rb") as f:
            for line in f:
                try:
                    r = json.loads(line)
                    if r["k"] in size and r["at"] + r["n"] > size[r["k"]]:
                        raise ValueError
                except (ValueError, KeyError):
                    self.torn += 1                      # the power went in the middle of a line or picture
                    continue
                self.log.append(r)
        self.rows = collections.defaultdict(list)
        for r in self.log:
            self.rows[r["k"]].append(r)
        self.rows["scan"] = [r for r in self.rows["robot"] if "scan" in r]
        for v in self.rows.values():
            v.sort(key=lambda r: r["t"])
        self.times = {k: [r["t"] for r in v] for k, v in self.rows.items()}
        for r in self.rows["mac"]:                          # also what was only said after it began
            self.about.update(r.get("about") or {})
        self.t0 = self.about["t0"]
        self.left_out = max([r["total"] for r in self.rows["left_out"]] + [self.about.get("left_out") or 0])
        self.files = {k: open(os.path.join(folder, k + ".bin"), "rb") for k in size}

    def raw(self, row):
        return os.pread(self.files[row["k"]].fileno(), row["n"], row["at"])

    def picture(self, row):
        return cv.imdecode(np.frombuffer(self.raw(row), np.uint8), cv.IMREAD_COLOR)

    def depth(self, row):
        return cv.imdecode(np.frombuffer(self.raw(row), np.uint8), cv.IMREAD_UNCHANGED)

    def at(self, kind, t):
        """The last one before t, or None."""
        i = bisect.bisect_right(self.times.get(kind, []), t) - 1
        return self.rows[kind][i] if i >= 0 else None

    def nearest(self, kind, t):
        T = self.times.get(kind, [])
        i = bisect.bisect_left(T, t)
        return min(self.rows[kind][max(0, i - 1):i + 1], key=lambda r: abs(r["t"] - t), default=None)


def check(s):
    """Prints what is there. Returns what is wrong, as a list."""
    a, bad = s.about, []
    end = s.log[-1]["t"] if s.log else s.t0
    print("%s: set %s, task \"%s\", driven by %s, %.0f s, %s" % (a["name"], a.get("set"), a.get("task"), a.get("driver"), end - s.t0,
          "ended: " + a["ended"] if a.get("ended") else "never closed properly"))
    if not a.get("ended"):
        print("  the robot or its program stopped in the middle; what was written until then is used")
    if s.torn:
        print("  %d torn lines or pictures at the end" % s.torn)
    if s.left_out:
        bad.append("%d pictures left out: the disk was too slow" % s.left_out)
    for k in ("color", "depth", "robot", "scan"):
        T = [s.t0] + sorted(s.times.get(k, [])) + [end]
        gap, where = max((q - p, p) for p, q in zip(T, T[1:]))
        print("  %-6s %6d, %5.1f a second, longest gap %.2f s at %.1f s" % (k, len(T) - 2, (len(T) - 2) / max(0.1, end - s.t0), gap, where - s.t0))
        if gap > GAPS[k]:
            bad.append("%s: nothing for %.2f s at %.1f s" % (k, gap, where - s.t0))
    print("  %-6s %6d, %6d wishes, %d marks" % ("xbox" if s.rows["pad"] else "mac", len(s.rows["pad"] or s.rows["mac"]), len(s.rows["wish"]), len(s.rows["mark"])))
    for k in ("depth", "robot", "scan"):
        d = sorted(abs(s.nearest(k, r["t"])["t"] - r["t"]) for r in s.rows["color"] if s.nearest(k, r["t"]))
        if d:
            p95 = d[int(len(d) * 0.95)]
            print("  nearest %-6s to a picture: usually %.0f ms, 95%% within %.0f ms" % (k, 1e3 * d[len(d) // 2], 1e3 * p95))
            if p95 > APART * (1.5 if k == "scan" else 1):         # the lidar itself turns 10 times a second
                bad.append("%s up to %.0f ms from the pictures" % (k, 1e3 * p95))

    def whole(r):
        p = s.picture(r) if r["k"] == "color" else s.depth(r)
        return p is not None and p.shape[:2] == (480, 640) and not (r["k"] == "color" and cut_off(p))
    from hub import cut_off
    with ThreadPoolExecutor(4) as ex:
        ok = list(ex.map(whole, s.rows["color"] + s.rows["depth"]))
    print("  %d of %d pictures can be read" % (sum(ok), len(ok)))
    if not all(ok):
        bad.append("%d unreadable pictures" % (len(ok) - sum(ok)))
    return bad


def again(s, quiet=False):
    """Everything follow.py was told, in the same order, through the follow.py and planner.py of today.
    Returns [(t, wish then, wish now, doing then, doing now)]."""
    import obstacles
    from follow import Follower
    from hand import Hand
    from xbox import Stick
    f = Stick() if s.rows["pad"] else Hand() if s.rows["mac"] and any("keys" in r for r in s.rows["mac"]) else Follower()
    f.restore(np.load(os.path.join(s.folder, "start.npz"), allow_pickle=False))
    f.go, f.held, f.heard = True, False, s.t0
    poses, out = collections.deque(maxlen=160), []

    def pose_at(t):
        best = None
        for p, q in zip(poses, list(poses)[1:]):
            if p[0] <= t <= q[0]:
                k = (t - p[0]) / max(1e-6, q[0] - p[0])
                return tuple(a + k * (b - a) for a, b in zip(p[1:], q[1:]))
            best = q
        return (best or (poses[-1] if poses else (0, 0.0, 0.0, 0.0)))[1:]
    for r in s.log:                                         # in the order it came in
        if r["k"] == "robot":
            poses.append((r["t"],) + tuple(r["pose"]))
            if "echo" in r:
                f.plan.see_lidar(r["echo"], r["pose"], r["t"])
        elif r["k"] == "depth" and poses:
            d = s.depth(r)
            points, blind = obstacles.depth_points(d)
            if not blind:
                f.plan.see_depth(np.vstack([obstacles.depth_cells(points), obstacles.drop_cells(obstacles.depth_drops(d))]), pose_at(r["t"]), r["t"])
        elif r["k"] == "pad":
            f.press(r, r["t"])
            f.go = r["go"]
            if not f.go and poses:
                f.step(r["t"], None, poses[-1][1:])
        elif r["k"] == "halt":
            f.halt(r["why"])
        elif r["k"] == "mac" and "keys" in r:
            f.press(r["keys"], r["t"])
        elif r["k"] == "mac" and isinstance(r.get("drive"), dict):
            f.hear(r["drive"], r["t"])
            if not f.go and poses:
                f.step(r["t"], None, poses[-1][1:])         # it forgets some things when GO ends
        elif r["k"] == "wish":
            if r.get("dt") is not None:
                f.last = r["t"] - r["dt"]
            w = f.step(r["t"], r["target"], r.get("pose") or (poses[-1][1:] if poses else (0.0, 0.0, 0.0)))
            out.append((r["t"] - s.t0, r["wish"], [round(float(v), 3) for v in w or (0, 0, 0)], r["doing"], f.doing))
    if not quiet and out:
        d = np.abs(np.array([o[1] for o in out], float) - np.array([o[2] for o in out], float))
        other = (d[:, 0] > 0.05) | (d[:, 1] > 0.1)
        print("  %d wishes; %.1f%% different from then; largest difference %.3f m/s, %.3f rad/s" % (len(out), 100 * other.mean(), d[:, 0].max(), d[:, 1].max()))
        last = None
        for o, x in zip(out, other):
            if x and (last is None or o[0] - last > 1.0):
                print("  %6.1f s  then %-38s %s\n            now  %-38s %s" % (o[0], o[3], o[1][:2], o[4], o[2][:2]))
            last = o[0] if x else last
    return out


# ---- to look at ----
M = 110                         # pixels per metre seen from above


def above(s, t, size=480, outline=None):
    """The room from above, the robot in the middle looking up."""
    im = np.full((size, size, 3), 24, np.uint8)
    r = s.nearest("robot", t)
    if r is None:
        return im
    x, y, a = r["pose"]
    c, n = math.cos(a), math.sin(a)

    def px(X, Y):
        dx, dy = X - x, Y - y
        ahead, left = c * dx + n * dy, -n * dx + c * dy
        return int(size / 2 - left * M), int(size * 0.62 - ahead * M)
    for d in (1, 2, 3):
        cv.circle(im, px(x, y), d * M, (48, 48, 48), 1)
    path = [q["pose"] for q in s.rows["robot"][max(0, bisect.bisect_left(s.times["robot"], t - 20)):bisect.bisect_left(s.times["robot"], t):8]]
    for p, q in zip(path, path[1:]):
        cv.line(im, px(*p[:2]), px(*q[:2]), (110, 90, 40), 1, cv.LINE_AA)
    e = s.at("scan", t)
    for X, Y in (e.get("echo", []) if e else []):
        cv.circle(im, px(X, Y), 2, (210, 210, 210), -1)
    o = outline or (0.10, 0.10, 0.10)
    cv.rectangle(im, (int(size / 2 - o[2] * M), int(size * 0.62 - o[0] * M)), (int(size / 2 + o[2] * M), int(size * 0.62 + o[1] * M)), (230, 160, 60), 2)
    w = s.at("wish", t)
    g = w and t - w["t"] < 0.5 and w["target"]
    if g and g.get("bearing") is not None:
        d = g["dist"] or 1.0
        p = (int(size / 2 - d * math.sin(g["bearing"]) * M), int(size * 0.62 - d * math.cos(g["bearing"]) * M))
        cv.circle(im, p, 9, (80, 200, 80) if g["state"] == "follow" else (60, 150, 240), 2, cv.LINE_AA)
    return im


def video(s, path, fps=15):
    out = cv.VideoWriter(path, cv.VideoWriter_fourcc(*"avc1"), fps, (1120, 600))
    if not out.isOpened():
        raise SystemExit("can't write " + path)
    end, t, n = s.log[-1]["t"], s.t0, 0
    put = lambda im, x, y, text, col=(220, 220, 220): cv.putText(im, text, (x, y), cv.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv.LINE_AA)
    blank = np.zeros((480, 640, 3), np.uint8)
    while t <= end:
        im = np.zeros((600, 1120, 3), np.uint8)
        c, r, w = s.at("color", t), s.at("robot", t), s.at("wish", t)
        im[:480, :640] = s.picture(c) if c else blank
        im[:480, 640:] = above(s, t, outline=s.about.get("robot", {}).get("outline"))
        put(im, 10, 505, "%.1f s" % (t - s.t0))
        if r:
            put(im, 90, 505, "asked %.2f m/s %4.0f deg/s   let through %.2f %4.0f   really %.2f %4.0f" % (
                r["want"][0], math.degrees(r["want"][1]), r["did"][0], math.degrees(r["did"][1]), r["speed"], math.degrees(r["turn"])))
            held = abs(r["want"][0] - r["did"][0]) > 0.02 or abs(r["want"][1] - r["did"][1]) > 0.05
            put(im, 10, 555, "safety: " + (r["note"] or "clear"), (90, 170, 255) if held else (150, 150, 150))
        if w and t - w["t"] < 0.5:
            put(im, 10, 530, "robot: " + w["doing"])
        m = s.at("mark", t)
        if m and t - m["t"] < 2:
            put(im, 10, 580, "mark: " + str(m.get("text")), (90, 255, 90))
        out.write(im)
        t, n = t + 1.0 / fps, n + 1
    out.release()
    print("  %s: %d pictures, %.0f MB" % (path, n, os.path.getsize(path) / 1e6))


def robot(s, port=None, speed=1.0):
    """The robot's end of the link, from the recording. Nothing that comes back has any effect."""
    import hub
    import link
    k = link.Link(port or link.PORT)
    print("  waiting for mac/live.py on port %d" % (port or link.PORT), flush=True)
    while not k.connected:
        time.sleep(0.05)
    a, last = time.monotonic(), 0.0
    for c in s.rows["color"]:
        wait = (c["t"] - s.t0) / speed - (time.monotonic() - a)
        if wait > 0:
            time.sleep(wait)
        if c["t"] - last < hub.SEND_EVERY * 0.9:
            continue
        last, r, d, e = c["t"], s.nearest("robot", c["t"]), s.nearest("depth", c["t"]), s.at("scan", c["t"])
        if r is None:
            continue
        near = d is not None and abs(d["t"] - c["t"]) < 0.15

        def make(c=c, r=r, d=d, e=e, near=near):
            pic = hub.squeeze(s.raw(c), hub.QUALITY)
            png = cv.imencode(".png", s.depth(d)[::2, ::2], [cv.IMWRITE_PNG_COMPRESSION, 1])[1].tobytes() if near else b""
            return pic and ({"t": c["t"], "pose": r["pose"], "scan": e["scan"] if e else {}, "volts": r.get("volts"), "note": r["note"], "drives": False,
                             "doing": "a recording", "steps": [], "want": r["want"], "did": r["did"], "held": True, "task": s.about.get("task")}, pic, png)
        k.offer(make)
    time.sleep(0.5)
    print("  played: %d pictures sent" % k.sent)


def newest():
    d = [f for f in sorted(glob.glob(os.path.join(WHERE, "*"))) if os.path.exists(os.path.join(f, "session.json"))]
    return d[-1] if d else sys.exit("nothing in pi_reports/recordings yet")


def main():
    ap = argparse.ArgumentParser(description="Recordings of drives")
    ap.add_argument("what", choices=["check", "again", "video", "robot"])
    ap.add_argument("folder", nargs="?")
    a = ap.parse_args()
    s = Session(a.folder or newest())
    if a.what == "check":
        bad = check(s)
        print("  all there" if not bad else "  NOT WHOLE: " + "; ".join(bad))
        sys.exit(bool(bad))
    print(s.about["name"])
    if a.what == "again":
        again(s)
    elif a.what == "video":
        video(s, os.path.join(s.folder, "video.mp4"))
    else:
        robot(s)


if __name__ == "__main__":
    main()
