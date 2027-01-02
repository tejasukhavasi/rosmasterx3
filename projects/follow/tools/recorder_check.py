#!/usr/bin/env python3
# coding=utf-8
"""Runs ON THE MAC. Puts the recorder through the real hub.py, with a stand-in camera and a stand-in robot that really
"drives" where the follow bot wishes, and checks that nothing is missing afterwards. Takes about half a minute.

    .venv/bin/python projects/follow/tools/recorder_check.py
"""
import json
import math
import os
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

import cv2 as cv
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "robot"), HERE]


class Camera(object):
    """Every picture differs and carries its number; 20 a second, like the real one."""
    damaged, sizes = 0, (0, 0)

    def __init__(self):
        self.lock, self.n = threading.Lock(), 0
        self._color = self._depth = None
        self._color_t = self._depth_t = 0.0
        rng = np.random.default_rng(0)
        self.noise = cv.resize(rng.integers(0, 255, (60, 80, 3), np.uint8), (640, 480))
        self.due = time.monotonic()

    def get_frame(self, timeout=0.6):
        self.due = max(self.due + 0.05, time.monotonic() - 0.05)
        time.sleep(max(0.0, self.due - time.monotonic()))
        self.n += 1
        im = np.roll(self.noise, self.n * 3, 1)
        depth = np.full((480, 640), 2500, np.uint16)
        depth[200:420, 300:340] = 1500 + self.n % 200
        with self.lock:
            self._color, self._color_t = cv.imencode(".jpg", im)[1].tobytes(), time.time()
            self._depth, self._depth_t = depth, time.time()
        return True, self._color


def robot(hub, run):
    """safety.py's news 40 times a second, from a robot that does what it is asked, and a room 6 x 6 m round it."""
    import link
    s, x, y, a, last, n = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), 0.0, 0.0, 0.0, time.monotonic(), 0
    while run:
        time.sleep(0.025)
        now, want, n = time.monotonic(), hub.asked or (0.0, 0.0, 0.0), n + 1
        dt, last = now - last, now
        a = link.wrap(a + want[1] * dt)
        x, y = x + want[0] * math.cos(a) * dt, y + want[0] * math.sin(a) * dt
        news = {"t": round(now, 4), "pose": [round(x, 4), round(y, 4), round(a, 4)], "speed": want[0], "turn": want[1], "side": 0.0, "want": list(want),
                "did": list(want), "sent": list(want), "note": "", "drives": True, "wheels": [0, 0, 0, 0, want[1]], "lidar_age": 0.05, "depth_age": 0.05, "board_age": 0.02}
        if n % 4 == 0:
            scan, echo = {}, []
            for d in range(0, 360, 2):
                b = a - math.radians(d)
                c, e = math.cos(b), math.sin(b)
                r = min(((3 if c > 0 else -3) - x) / c if abs(c) > 1e-6 else 99, ((3 if e > 0 else -3) - y) / e if abs(e) > 1e-6 else 99)
                scan[d] = round(r, 3)
                echo.append([round(x + r * c, 3), round(y + r * e, 3)])
            news.update(scan=scan, echo=echo, volts=12.0, missing=[])
        s.sendto(json.dumps(news).encode(), __import__("hub").NEWS[0])


class Mac(object):
    """Says where somebody is who walks in a circle, and presses GO."""

    def __init__(self, port):
        self.sock, self.go, self.last = socket.create_connection(("127.0.0.1", port), timeout=3), False, {}
        self.f = self.sock.makefile("rb")
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            while True:
                h = json.loads(self.f.read(struct.unpack("<I", self.f.read(4))[0]))
                self.f.read(h["jpeg"] + h["depth"])
                self.last, (x, y, a) = h, h["pose"]
                gone = h["t"] % 9 > 6                          # out of sight a third of the time
                X, Y = 1.8 * math.cos(h["t"] / 3), 1.8 * math.sin(h["t"] / 3)
                b = (math.atan2(Y - y, X - x) - a + math.pi) % (2 * math.pi) - math.pi
                self.say({"got": h["seq"]}, {"target": {"t": h["t"], "state": "search" if gone else "follow", "bearing": None if gone else b,
                         "dist": None if gone else math.hypot(X - x, Y - y), "alone": True}}, {"drive": {"go": self.go, "keep": 0.9, "top": 0.5}})
        except (OSError, ValueError, struct.error):
            pass

    def say(self, *m):
        self.sock.sendall("".join(json.dumps(x) + "\n" for x in m).encode())


def drive(top, port, orders, fill=None, slow=0.0):
    """One process: the real Hub. orders: [(seconds, GO or not)]. Prints the longest time one step of the hub took."""
    import hub
    import link
    import recorder
    hub.NEWS, link.PORT = (("127.0.0.1", port + 1),), port
    hub.Link.__init__.__defaults__ = (port, None)
    if fill:                                                # something else takes the room, this long after the start
        threading.Timer(fill, lambda: setattr(recorder, "LEAVE", 1e15)).start()
    if slow:                                                # a disk that can't keep up
        real = recorder.os.fsync
        recorder.os.fsync = lambda fd: (time.sleep(slow), real(fd))[1]
        recorder.QUEUE, recorder.SYNC_S = 8e6, 0.1
    h, run = hub.Hub(Camera()), [1]
    h.rec.top = top
    threading.Thread(target=robot, args=(h, run), daemon=True).start()
    mac = Mac(port)
    mac.say({"about": {"set": "follow", "task": "a check"}})
    worst, t0, seen = 0.0, time.monotonic(), set()
    for secs, go in [(2.5, False)] + orders:
        mac.go, end = go, time.monotonic() + secs
        while time.monotonic() < end:
            a = time.monotonic()
            h.step()
            if time.monotonic() - t0 > 1:
                worst = max(worst, time.monotonic() - a)
            if h.rec.trouble:
                seen.add(h.rec.trouble)
    h.rec.stop("the program ended")
    run.clear()
    print(json.dumps({"worst": round(worst, 3), "trouble": sorted(seen)}), flush=True)
    os._exit(0)


def case(name, port, orders, kill=None, **kw):
    top = tempfile.mkdtemp(prefix="rec-")
    p = subprocess.Popen([sys.executable, "-c", "import sys; sys.path.insert(0, %r); import recorder_check as r; r.drive(%r, %d, %r, **%r)" % (HERE, top, port, orders, kw)],
                         stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if kill:
        time.sleep(kill)
        p.send_signal(signal.SIGKILL)
    out, err = p.communicate(timeout=90)
    got = next((json.loads(x) for x in out.splitlines()[::-1] if x.startswith("{")), {"error": err[-600:]})
    return top, sorted(os.listdir(top)), got


def main():
    import contextlib
    import io
    from concurrent.futures import ThreadPoolExecutor

    import playback
    jobs = {
        "an ordinary drive": dict(orders=[(14, True), (6.5, False)]),
        "GO, Stop and GO again": dict(orders=[(3, True), (5.3, False), (3, True), (0.3, False), (3, True)]),
        "the computer dies while driving": dict(orders=[(30, True)], kill=12),
        "the disk fills up": dict(orders=[(10, True)], fill=7),
        "a disk that is too slow": dict(orders=[(8, True)], slow=0.8),
    }
    with ThreadPoolExecutor(5) as ex:
        res = {k: f.result() for k, f in {k: ex.submit(case, k, 7100 + 10 * i, **j) for i, (k, j) in enumerate(jobs.items())}.items()}
    fails = 0

    def say(ok, name, text):
        nonlocal fails
        fails += not ok
        print("%s %-34s %s" % ("ok  " if ok else "BAD ", name, text))

    def look(top, n):
        b = io.StringIO()
        with contextlib.redirect_stdout(b):
            s = playback.Session(os.path.join(top, n))
            return s, playback.check(s), b.getvalue()
    top, names, got = res["an ordinary drive"]
    if not names:
        raise SystemExit("nothing was recorded: %s" % got)
    s, bad, text = look(top, names[0])
    print(text.rstrip())
    say(len(names) == 1 and not bad and s.about["ended"] == "GO ended", "an ordinary drive", "; ".join(bad) or "whole, %.0f s, ended by itself" % s.about["seconds"])
    say(got.get("worst", 9) < 0.25, "holds up nothing", "longest step of the hub %s s" % got.get("worst"))
    w = playback.again(s, quiet=True)
    d = np.abs(np.array([o[1] for o in w], float) - np.array([o[2] for o in w], float)).max()
    say(len(w) > 200 and d < 0.02, "the same through the same code", "%d wishes, largest difference %.4f; %s" % (len(w), d, ", ".join(sorted({o[3] for o in w}))))
    say(s.about["task"] == "a check" and s.rows["mac"][0]["t"] - s.t0 < 1, "knows what it is about", repr(s.about["task"]))
    top, names, got = res["GO, Stop and GO again"]
    r = [look(top, n) for n in names]
    say(len(names) == 2 and not any(x[1] for x in r), "GO, Stop and GO again", "%d recordings, %s" % (len(names), [round(x[0].about.get("seconds") or 0, 1) for x in r]))
    top, names, got = res["the computer dies while driving"]
    s, bad, text = look(top, names[0])
    say(not s.about["ended"] and not bad and s.log[-1]["t"] - s.t0 > 5, "the computer dies while driving", "usable up to %.1f s, %d torn lines%s" % (s.log[-1]["t"] - s.t0, s.torn, "; " + "; ".join(bad) if bad else ""))
    top, names, got = res["the disk fills up"]
    s, bad, text = look(top, names[0])
    say(got.get("trouble") and not bad and s.about["ended"] and s.about["seconds"] > 3 and got.get("worst", 9) < 0.25, "the disk fills up while driving",
        "kept %.0f s and said so: %s" % (s.about.get("seconds") or 0, got.get("trouble", got)))
    top, names, got = res["a disk that is too slow"]
    s, bad, text = look(top, names[0])
    say(s.left_out > 0 and got.get("worst", 9) < 0.25, "a disk that is too slow", "%d pictures left out and counted, longest step of the hub %s s" % (s.left_out, got.get("worst")))
    for t, _, _ in res.values():
        shutil.rmtree(t)
    print("All fine" if not fails else "%d FAILED" % fails)
    sys.exit(bool(fails))


if __name__ == "__main__":
    main()
