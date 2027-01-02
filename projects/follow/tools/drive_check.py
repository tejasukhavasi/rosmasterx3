#!/usr/bin/env python3
# coding=utf-8
"""Runs ON THE MAC. Every way that driving by hand must stop: the real mac/drive.py and the real robot/hub.py, with a
stand-in page, a stand-in Wi-Fi that can lag, stall and drop, and a stand-in robot. Takes about a minute.

    .venv/bin/python projects/follow/tools/drive_check.py
    .venv/bin/python projects/follow/tools/drive_check.py practice    the real page and a pretend room, until Ctrl+C
"""
import collections
import http.client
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

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "robot"), HERE]
ROBOT, WIFI, PAGE = 7301, 7302, 7303


class Wifi(object):
    """Between the robot and the Mac. lag: seconds each way. stalled: nothing arrives, all of it comes later."""

    def __init__(self):
        self.up = self.down = 0.0
        self.stalled, self.off, self.both = False, False, []
        self.door = socket.create_server(("127.0.0.1", WIFI))
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            a, _ = self.door.accept()
            if self.off:
                a.close()
                continue
            b = socket.create_connection(("127.0.0.1", ROBOT))
            self.both = [a, b]
            for p, q, way in ((a, b, "up"), (b, a, "down")):
                todo = collections.deque()
                threading.Thread(target=self._read, args=(p, todo, way), daemon=True).start()
                threading.Thread(target=self._write, args=(q, todo), daemon=True).start()

    def _read(self, s, todo, way):
        try:
            while True:
                d = s.recv(65536)
                todo.append((time.time() + getattr(self, way), d))
                if not d:
                    return
        except OSError:
            todo.append((0, b""))

    def _write(self, s, todo):
        try:
            while True:
                if not todo or self.stalled or todo[0][0] > time.time():
                    time.sleep(0.002)
                    continue
                d = todo.popleft()[1]
                if not d:
                    s.shutdown(socket.SHUT_RDWR)
                    return
                s.sendall(d)
        except OSError:
            pass

    def cut(self):
        self.off = True
        for s in self.both:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


def call(path, body=None, **head):
    c = http.client.HTTPConnection("127.0.0.1", PAGE, timeout=3)
    c.request("GET" if body is None else "POST", path, None if body is None else json.dumps(body), head)
    r = c.getresponse()
    return r.status, r.read()


def room(h, run, where=None):
    """In place of safety.py's process: its real Gate and map, in a room 6 x 5 m with a table leg, a low toy that only the
    camera sees, and a staircase going down. where: a dict that gets the robot's place. Same news as from safety.py."""
    import numpy as np
    import obstacles as o
    import hub
    s, m = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), o.ObstacleMap()
    g, v, last, n, did = o.Gate(m), [0.0, 0.0], time.monotonic(), 0, (0.0, 0.0, 0.0)
    LEG, TOY, EDGE, HALL = (1.2, 1.0), (1.3, -0.1), -1.7, (3.2, -2.5, 2.5)      # the stairs: further right than EDGE
    see, h.follower.plan.see_depth = h.follower.plan.see_depth, lambda *a, **k: None       # the room says what the camera sees
    was = {"x": 0.0, "y": 0.0, "a": 0.0}
    while run:
        time.sleep(0.025)
        now, n = time.monotonic(), n + 1
        dt, last = now - last, now
        v = [v[0] + max(-2 * dt, min(2 * dt, did[0] - v[0])), v[1] + max(-8 * dt, min(8 * dt, did[1] - v[1]))]
        m.moved(now, v[0], 0.0, v[1], dt)
        g.board_t, c, e = now, math.cos(m.a), math.sin(m.a)
        seen = lambda X, Y: (c * (X - m.x) + e * (Y - m.y), -e * (X - m.x) + c * (Y - m.y))
        if n % 4 == 0:
            d = np.zeros(360)
            for k in range(0, 360, 2):
                b = m.a - math.radians(k)
                p, q = math.cos(b), math.sin(b)
                r = [(w - m.x) / p for w in (HALL[0], -3.0) if (w - m.x) * p > 0 and abs(p) > 1e-6] + [(w - m.y) / q for w in HALL[1:] if (w - m.y) * q > 0 and abs(q) > 1e-6]
                t = (LEG[0] - m.x) * p + (LEG[1] - m.y) * q
                if t > 0 and abs((LEG[0] - m.x) * q - (LEG[1] - m.y) * p) < 0.04:
                    r.append(t)
                d[k] = min(r)
            m.add_lidar(d, np.full(360, now))
            g.lidar_t, cells = now, []
            for i in range(25):
                X, Y = TOY[0] + 0.02 * (i % 5), TOY[1] + 0.02 * (i // 5)
                cells.append(seen(X, Y) + (0,))
            cells += [seen(X, Y) + (o.DROP,) for X in np.arange(-1, 3, 0.05) for Y in np.arange(EDGE - 0.02, -2.4, -0.05)]
            z = [q for q in cells if q[0] - o.CAM_X > (0.45 if q[2] == o.DROP else o.CAM_NEAR) and abs(math.atan2(q[1], q[0] - o.CAM_X)) < 0.45 and math.hypot(q[0], q[1]) < 1.6]
            m.add_depth(np.array(z).reshape(-1, 3), now)
            g.depth_t, h.cells = now, np.array(z, np.float32).reshape(-1, 3)
            see(h.cells, (m.x, m.y, m.a), now)
        g.ask(*(h.asked or (0.0, 0.0, 0.0))[:2], now)
        if h.asked is None:
            g.wish_t = -1e9
        *did, note = g.decide(now)
        was.update(x=m.x, y=m.y, a=m.a)
        if where is not None:
            where.update(was, note=note)
        news = {"t": round(now, 4), "pose": [round(q, 4) for q in (m.x, m.y, m.a)], "speed": round(v[0], 3), "turn": round(v[1], 3), "side": 0.0, "want": list(g.wish),
                "did": [round(q, 3) for q in did], "sent": did, "note": note, "drives": True, "wheels": [0, 0, 0, 0, 0], "lidar_age": 0.05, "depth_age": 0.05, "board_age": 0.02}
        if n % 4 == 0:
            p, kind, age = m.known(now, 3.0)
            news.update(near=[[round(a, 2), round(b, 2), k, round(t, 1)] for (a, b), k, t in zip(p.tolist(), kind.tolist(), age.tolist())], cause=g.culprit(now) if note else None,
                        echo=np.round(m.echoes(now), 2).tolist(), scan={}, volts=12.0, missing=[])
        s.sendto(json.dumps(news).encode(), hub.NEWS[0])


class Browser(object):
    """What drive.html does."""

    def __init__(self, name):
        self.name, self.n, self.seen, self.s = name, 0, 0.0, {}
        self.ahead = self.turn = 0
        self.fast, self.alive, self.looks = False, True, True
        for f in (self._look, self._beat):
            threading.Thread(target=f, daemon=True).start()

    def _look(self):
        while True:
            try:
                if not self.looks:
                    time.sleep(0.05)
                    continue
                d = call("/frame?after=%d" % self.s.get("seq", -1))[1]
                k = struct.unpack("<I", d[:4])[0]
                s = json.loads(d[4:4 + k])
                if len(d) > 4 + k:
                    self.seen = s["t"]
                self.s = s
            except (OSError, http.client.HTTPException, struct.error):
                time.sleep(0.1)

    def tell(self):
        self.n += 1
        try:
            call("/keys", dict(page=self.name, n=self.n, seen=self.seen, ahead=self.ahead, turn=self.turn, fast=self.fast))
        except (OSError, http.client.HTTPException):
            pass

    def _beat(self):
        while True:
            if self.alive:
                threading.Thread(target=self.tell, daemon=True).start()
            time.sleep(0.1)

    def press(self, ahead=0, turn=0, fast=False):
        self.ahead, self.turn, self.fast = ahead, turn, fast
        self.tell()

    def go(self, on=True):
        call("/drive", dict(page=self.name, go=on, task="a check"))


def practice():
    import hub
    import link
    import recorder_check as stand
    hub.NEWS = (("127.0.0.1", ROBOT + 9),)
    link.Link.__init__.__defaults__ = (ROBOT, None)
    h, run = hub.Hub(stand.Camera(), hand=True), [1]
    h.rec.top = tempfile.mkdtemp(prefix="drive-")
    threading.Thread(target=room, args=(h, run), daemon=True).start()
    boss = subprocess.Popen([sys.executable, os.path.join(HERE, "..", "mac", "drive.py"), "--port", str(ROBOT), "--page", str(PAGE)])
    try:
        while True:
            h.step()
    except KeyboardInterrupt:
        pass
    finally:
        boss.terminate()
        shutil.rmtree(h.rec.top, ignore_errors=True)
        os._exit(0)


def view():
    """What the page is told about the room, against the room itself; and does it say why the robot is held back?"""
    import base64
    import cv2 as cv
    import numpy as np
    import hub
    import link
    import recorder_check as stand
    global ROBOT, PAGE
    ROBOT, PAGE = ROBOT + 20, PAGE + 20
    hub.NEWS = (("127.0.0.1", ROBOT + 9),)
    link.Link.__init__.__defaults__ = (ROBOT, None)
    h, run, me_at, fails = hub.Hub(stand.Camera(), hand=True), [1], {}, []
    h.rec.top = tempfile.mkdtemp(prefix="drive-")
    threading.Thread(target=room, args=(h, run, me_at), daemon=True).start()

    def steps():
        while run:
            h.step()
    threading.Thread(target=steps, daemon=True).start()
    boss = subprocess.Popen([sys.executable, os.path.join(HERE, "..", "mac", "drive.py"), "--port", str(ROBOT), "--page", str(PAGE)], stdout=subprocess.DEVNULL)
    me, room_map = Browser("one"), {}

    def say(ok, name, text):
        fails.extend([] if ok else [name])
        print("%s %-46s %s" % ("ok  " if ok else "BAD ", name, text), flush=True)

    def until(f, most):
        t = time.monotonic()
        while not f():
            if "map" in me.s:
                room_map.update(me.s["map"])
            if time.monotonic() - t > most:
                return False
            time.sleep(0.01)
        return True

    def in_room(s, a, l):
        x, y, h_ = s["now"]
        return x + math.cos(h_) * a - math.sin(h_) * l, y + math.sin(h_) * a + math.cos(h_) * l

    def said(what):
        """Seen on the page: held back by `what`, and the robot stands still."""
        return lambda: me.s.get("cause") and me.s["cause"]["what"] == what and me.s["note"].startswith("blocked") and abs(me.s["speed"]) < 0.01
    try:
        assert until(lambda: me.s.get("live") and not me.s["wrong"], 15), me.s
        me.go()
        me.press(1)
        ok = until(said(0), 9)
        s = dict(me.s)
        x, y = in_room(s, *s["cause"]["at"]) if s.get("cause") else (0, 0)
        say(ok and math.hypot(x - 1.34, y + 0.06) < 0.1 and s["cause"]["ago"] > 1, "a low toy it can't see any more",
            "%s, %s: in the room at %.2f %.2f" % (s["note"], s["cause"], x, y))
        gap = 1.30 - (me_at["x"] + 0.10)
        say(gap > 0.05, "and it stopped before it", "%.0f cm left" % (100 * gap))
        me.press(-1)
        until(lambda: me_at["x"] < 0.55, 6)
        me.press(0, -1)
        until(lambda: me_at["a"] < -1.5, 5)
        me.press(1, 0, True)
        ok = until(said(2), 9)
        s = dict(me.s)
        x, y = in_room(s, *s["cause"]["at"]) if s.get("cause") else (0, 0)
        say(ok and abs(y + 1.72) < 0.08, "stairs", "%s, %s: in the room at %.2f %.2f" % (s["note"], s["cause"], x, y))
        gap = me_at["y"] - 0.10 + 1.7
        say(gap > 0.05, "and it stopped before them, from 0.5 m/s", "%.0f cm left" % (100 * gap))
        until(lambda: False, 0.5)
        m = cv.imdecode(np.frombuffer(base64.b64decode(room_map["png"]), np.uint8), cv.IMREAD_UNCHANGED)
        at = lambda X, Y: int(m[int((X - room_map["x"]) / room_map["cell"]), int((Y - room_map["y"]) / room_map["cell"])])
        wall = [any(at(3.2 + d, Y) & 2 for d in (-0.05, 0, 0.05)) for Y in np.arange(-2.0, 1.5, 0.1)]
        say(np.mean(wall) > 0.9, "the far wall is on the map where it is", "%d of %d spots" % (sum(wall), len(wall)))
        x = me_at["x"]
        say(at(x, -1.55) & 4 and not any(at(x, Y) & 4 for Y in (-1.85, -2.0, -2.2)), "no floor shown beyond the edge", "before it %d, beyond %s" % (at(x, -1.55), [at(x, Y) for Y in (-1.85, -2.0, -2.2)]))
        toy = [p for p in me.s["near"] if p[2] == 0]
        off = [math.dist(in_room(me.s, p[0], p[1]), (1.34, -0.06)) for p in toy]
        say(toy and max(off) < 0.12, "the toy behind it is still remembered", "%d points, at most %.0f cm off, %.0f s old" % (len(toy), 100 * max(off or [9]), toy[0][3] if toy else 0))
    finally:
        run.clear()
        boss.kill()
        time.sleep(0.2)
        shutil.rmtree(h.rec.top, ignore_errors=True)
    os._exit(bool(fails))


def stops():
    import hub
    import link
    import playback
    import recorder_check as stand
    hub.NEWS = (("127.0.0.1", ROBOT + 9),)
    link.Link.__init__.__defaults__ = (ROBOT, None)
    top = tempfile.mkdtemp(prefix="drive-")
    wifi = Wifi()
    h, run, past = hub.Hub(stand.Camera(), hand=True), [1], collections.deque(maxlen=4000)
    h.rec.top = top

    def steps():
        while run:
            h.step()
            past.append((time.monotonic(), h.asked or (0.0, 0.0, 0.0)))
    threading.Thread(target=stand.robot, args=(h, run), daemon=True).start()
    threading.Thread(target=steps, daemon=True).start()
    boss = subprocess.Popen([sys.executable, os.path.join(HERE, "..", "mac", "drive.py"), "--port", str(WIFI), "--page", str(PAGE)], stdout=subprocess.DEVNULL)
    me, fails = Browser("one"), []

    def say(ok, name, text):
        fails.extend([] if ok else [name])
        print("%s %-46s %s" % ("ok  " if ok else "BAD ", name, text), flush=True)

    def until(f, most=6.0):
        t = time.monotonic()
        while time.monotonic() - t < most:
            if f():
                return time.monotonic() - t
            time.sleep(0.01)
        return None
    wish = lambda: h.asked or (0.0, 0.0, 0.0)
    still = lambda: not any(wish())

    def moving(since):
        """The last moment after `since` it still wished to move, in seconds after it."""
        return max([t - since for t, w in list(past) if t > since and any(w)], default=0.0)

    def ready(ahead=1, turn=0, fast=False):
        """Driving, from wherever the last check left it."""
        wifi.up = wifi.down = 0.0
        wifi.stalled = wifi.off = False
        me.alive = me.looks = True
        for again in range(3):          # just after trouble the robot may still refuse GO, rightly: press it again, as people do
            me.press()
            me.go(False)
            assert until(lambda: me.s.get("live") and not me.s["go"] and not me.s["wrong"], 15) is not None, me.s
            me.go()
            me.press(ahead, turn, fast)
            if until(lambda: abs(wish()[0]) > 0.2 or (turn and abs(wish()[1]) > 0.5), 2.5) is not None:
                return
        raise AssertionError("it never set off: %s %s" % ({k: v for k, v in me.s.items() if k not in ("map", "near")}, wish()))

    def stops(name, do, most, after=1.0, go=None):
        t = time.monotonic()
        do()
        time.sleep(most + after)
        last = moving(t)
        ok = last <= most and (go is None or me.s.get("go") is go)
        say(ok, name, "last wish to move after %.2f s%s" % (last, "" if go is None else ", GO %s%s" % ("on" if me.s.get("go") else "off", ": " + me.s["why"] if me.s.get("why") else "")))
    try:
        assert until(lambda: me.s.get("live") and not me.s["wrong"], 15) is not None, me.s
        me.press(1)
        time.sleep(0.7)
        say(still(), "keys without GO", "wishes %s" % (wish(),))
        me.go()
        up = until(lambda: wish()[0] >= 0.25)
        say(up is not None and up > 0.2, "W: speeds up gently", "0.25 m/s after %s s" % (up and round(up, 2)))
        me.press(1, 1, True)
        time.sleep(0.8)
        say(wish() == (0.5, 1.5, 0.0), "Shift and A as well", "wishes %s, %s" % (wish(), h.follower.doing))
        me.press(-1)
        time.sleep(0.5)
        say(wish()[0] == -0.12 and wish()[1] == 0, "S: backs up", "wishes %s" % (wish(),))
        ready()
        stops("key let go", lambda: me.press(), 0.15, go=True)
        ready()
        stops("Stop, Space, page hidden, other window", lambda: me.go(False), 0.15, go=False)
        ready()
        stops("the page is gone without a word", lambda: setattr(me, "alive", False), 0.5, go=False)
        ready()
        stops("the page shows no new pictures", lambda: setattr(me, "looks", False), 0.95)
        ready()
        two = Browser("two")
        two.press(0, 1)
        time.sleep(0.5)
        say(wish()[0] > 0.2 and wish()[1] == 0, "a second page doesn't steer", "wishes %s" % (wish(),))
        stops("but its Stop works", lambda: two.go(False), 0.15, go=False)
        two.alive = two.looks = False
        ready()
        stops("nonsense instead of keys", lambda: (setattr(me, "alive", False), [wifi.both[1].sendall(b'{"keys": {"page": "one", "n": 99999, "seen": 0, "ahead": NaN, "turn": 7}}\n')]), 0.15)
        ready()
        h.from_mac({"target": {"t": time.monotonic(), "state": "follow", "bearing": 1.0, "dist": 3.0}})
        me.press()
        time.sleep(0.4)
        say(still() and h.target.said is None, "nobody is followed meanwhile", "wishes %s" % (wish(),))

        ready()                                         # let go while the Wi-Fi is stuck; then everything arrives at once
        t = time.monotonic()
        wifi.stalled = True
        time.sleep(0.3)
        me.press(0, 0)
        time.sleep(1.2)
        say(moving(t) <= 0.5, "the Wi-Fi stalls", "last wish to move after %.2f s" % moving(t))
        t = time.monotonic()
        wifi.stalled = False
        time.sleep(1.0)
        say(moving(t) == 0, "the old keys arrive in one go", "moved for %.2f s" % moving(t))
        ready()
        wifi.down = 0.30
        time.sleep(1.5)
        v = wish()[0]
        say(0 < v < 0.25, "the view is 0.4-0.5 s old: slower", "%.2f m/s, %s" % (v, h.follower.doing))
        wifi.down = 1.1
        time.sleep(2.5)
        t = time.monotonic()
        time.sleep(1.0)
        say(moving(t) == 0, "the view is over a second old: still", h.follower.doing)
        ready()
        stops("the connection is cut for 3 s", wifi.cut, 0.5, 2.6)
        wifi.off = False
        t = time.monotonic()
        time.sleep(3.0)
        say(moving(t) == 0 and not me.s.get("go"), "back again: waits for GO", "GO %s: %s" % ("on" if me.s.get("go") else "off", me.s.get("why")))
        ready()
        stops("the Mac's program freezes", lambda: boss.send_signal(signal.SIGSTOP), 0.5, 2.6)
        t = time.monotonic()
        boss.send_signal(signal.SIGCONT)
        time.sleep(1.5)
        say(moving(t) == 0, "it thaws: waits for GO", "moved for %.2f s" % moving(t))
        s1 = call("/drive", dict(page="x", go=True), Origin="http://evil.example")[0]
        s2 = call("/", None, Host="evil.example")[0]
        say(s1 == s2 == 403, "another website in the browser", "refused, %d and %d" % (s1, s2))
        ready()
        stops("the Mac's program is killed", boss.kill, 0.5)
        time.sleep(5.3)
        h.rec.stop("the check ended")
        n = bad = 0
        worst, sets = 0.0, set()
        for d in sorted(os.listdir(top)):
            s = playback.Session(os.path.join(top, d))
            w = playback.again(s, quiet=True)
            n += len(w)
            sets.add((s.about["set"], s.about["task"], s.about["driver"]))
            worst = max([worst] + [max(abs(a - b) for a, b in zip(o[1], o[2])) for o in w])
            bad += not any("keys" in r for r in s.rows["mac"])
        say(n > 300 and worst < 0.02 and not bad and sets == {("A: MacBook", "a check", "by hand")}, "recorded, and the same when played back",
            "%d recordings, %d wishes, largest difference %.3f, %s" % (len(os.listdir(top)), n, worst, sets))
    finally:
        run.clear()
        boss.kill()
        shutil.rmtree(top, ignore_errors=True)
    os._exit(bool(fails))


if __name__ == "__main__":
    part = {"practice": practice, "view": view, "stops": stops}.get(sys.argv[1] if sys.argv[1:] else "")
    if part:
        part()
    both = [subprocess.Popen([sys.executable, "-u", os.path.abspath(__file__), p]) for p in ("view", "stops")]
    bad = [p.wait() for p in both]
    print("All fine" if not any(bad) else "SOMETHING FAILED, see above")
    sys.exit(any(bad))
