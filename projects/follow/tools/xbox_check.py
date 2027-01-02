#!/usr/bin/env python3
# coding=utf-8
"""Runs ON THE MAC. Every way that driving with the Xbox controller must stop: the real robot/xbox.py and robot/hub.py, with a
stand-in controller that sends Linux's own input events, and a stand-in robot. Takes about 40 seconds.

    .venv/bin/python projects/follow/tools/xbox_check.py
"""
import collections
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "robot"), HERE]
PORT = 7340
import xbox


class Controller(object):
    """Stands in for xbox.Device: a wireless one. Its sticks are never quite still, like real ones."""
    maker, model, name, shakes = xbox.MICROSOFT, 0x0b13, "stand-in", True

    def __init__(self):
        self.fd, self.w = os.pipe()
        os.set_blocking(self.fd, False)
        self.axes = {c: [0, 65535, 32768] for c in (xbox.X, xbox.Y, xbox.Z, xbox.RZ)}
        self.axes.update({xbox.GAS: [0, 1023, 0], xbox.BRAKE: [0, 1023, 0], xbox.HAT: [-1, 1, 0]})
        self.shaken, self.steady, self.gone, self.n = [], False, False, 0
        self.really = {}                            # for look(): what Linux would say
        threading.Thread(target=self._hand, daemon=True).start()

    def put(self, kind, code, value):
        if not self.gone:
            os.write(self.w, xbox.EVENT.pack(0, 0, kind, code, value) + xbox.EVENT.pack(0, 0, 0, 0, 0))

    def _hand(self):
        while not self.gone:
            if not self.steady:
                self.n += 1
                self.put(xbox.ABS, xbox.X, 32768 + 20 * (self.n % 5))
            time.sleep(0.02)

    def stick(self, ahead=0.0, left=0.0):
        self.put(xbox.ABS, xbox.Y, int(32767.5 - 32767.5 * ahead))
        self.put(xbox.ABS, xbox.Z, int(32767.5 - 32767.5 * left))

    def trigger(self, v=1.0):
        self.put(xbox.ABS, xbox.GAS, int(1023 * v))

    def button(self, name):
        code = {v: k for k, v in xbox.BUTTONS.items()}[name]
        self.put(xbox.KEY, code, 1)
        self.put(xbox.KEY, code, 0)

    def cross(self, v):
        self.put(xbox.ABS, xbox.HAT, v)
        self.put(xbox.ABS, xbox.HAT, 0)

    def off(self):
        self.gone = True
        os.close(self.w)

    def look(self):
        for c, v in self.really.items():
            self.axes[c][2] = v

    def shake(self, strong, seconds):
        self.shaken.append((time.monotonic(), strong))

    def close(self):
        os.close(self.fd)


class Bench(object):
    """The hub with a controller, and what it does."""

    def __init__(self, port, world):
        import hub
        import link
        import recorder_check as stand
        hub.NEWS = (("127.0.0.1", port + 9),)
        link.Link.__init__.__defaults__ = (port, None)
        self.c, self.top, self.fails = Controller(), tempfile.mkdtemp(prefix="xbox-"), []
        self.h = h = hub.Hub(stand.Camera(), pad=xbox.Pad(lambda: None if self.c is None or self.c.gone else self.c), tasks=["to the kitchen", "round the table", "follow someone"])
        h.rec.top, self.run, self.past, self.beeps, self.note = self.top, [1], collections.deque(maxlen=4000), [], ""
        h.ask.beep = lambda ms: self.beeps.append((time.monotonic(), ms))
        listen = h.listen

        def heard():
            listen()
            if self.note and h.news:
                h.news["note"] = self.note
        h.listen = heard
        threading.Thread(target=world, args=(h, self.run), daemon=True).start()
        threading.Thread(target=self._steps, daemon=True).start()

    def _steps(self):
        while self.run:
            self.h.step()
            self.past.append((time.monotonic(), self.h.asked or (0.0, 0.0, 0.0)))

    def say(self, ok, name, text):
        self.fails.extend([] if ok else [name])
        print("%s %-46s %s" % ("ok  " if ok else "BAD ", name, text), flush=True)

    def until(self, f, most=5.0):
        t = time.monotonic()
        while time.monotonic() - t < most:
            if f():
                return time.monotonic() - t
            time.sleep(0.005)
        return None

    wish = property(lambda self: self.h.asked or (0.0, 0.0, 0.0))

    def moving(self, since):
        return max([t - since for t, w in list(self.past) if t > since and any(w)], default=0.0)

    def heard(self, since):
        """The beeps since then, once it is quiet again."""
        time.sleep(0.2)
        self.until(lambda: not self.h.beeps)
        return [ms for t, ms in self.beeps if t > since]

    def ready(self, ahead=1.0, left=0.0):
        if self.c is None or self.c.gone:
            self.c = Controller()
        self.c.steady = False
        self.c.stick()
        self.c.trigger(0)
        assert self.until(lambda: self.h.follower.pad["on"]), "no controller"
        if not self.h.follower.go:
            time.sleep(0.1)
            self.c.button("menu")
            assert self.until(lambda: self.h.follower.go), self.h.follower.why
        time.sleep(0.1)
        self.c.trigger()
        self.c.stick(ahead, left)
        assert self.until(lambda: abs(self.wish[0]) > 0.3 or abs(self.wish[1]) > 0.5), self.h.follower.doing

    def stops(self, name, do, most, go, after=0.8):
        t = time.monotonic()
        do()
        time.sleep(most + after)
        last, f = self.moving(t), self.h.follower
        self.say(last <= most and f.go is go, name, "last wish to move after %.2f s, GO %s%s" % (last, "on" if f.go else "off", ": " + f.why if f.why else ""))


def stops():
    import playback
    import recorder_check as stand
    import safety
    b = Bench(PORT, stand.robot)
    h = b.h
    try:
        assert b.until(lambda: h.follower.pad["on"] and h.news.get("volts")), "no controller"
        b.c.trigger()
        b.c.stick(1, 1)
        time.sleep(0.6)
        b.say(not any(b.wish), "stick and trigger without Menu", "wishes %s, %s" % (b.wish, h.follower.doing))
        t = time.monotonic()
        b.c.cross(1)
        sound = b.heard(t)
        b.say(h.follower.nr == 1 and sound == [80, 80], "cross to the right: the next task", "task %d, beeps %s" % (h.follower.nr + 1, sound))
        t = time.monotonic()
        b.c.button("menu")
        sound = b.heard(t)
        b.say(h.follower.go and not any(b.wish) and sound == [200], "Menu with the trigger already held: no start", "%s, beeps %s" % (h.follower.doing, sound))
        b.c.stick()
        b.c.trigger(0)
        time.sleep(0.15)
        b.c.trigger()
        b.c.stick(1)
        up = b.until(lambda: b.wish[0] >= 0.5)
        b.say(up and 0.5 < up < 0.9, "stick ahead: speeds up gently", "0.5 m/s after %s s" % (up and round(up, 2)))
        b.c.stick(0.5, -1)
        time.sleep(0.7)
        b.say(0.05 < b.wish[0] < 0.2 and b.wish[1] == -1.5, "half ahead and right", "wishes %s" % (b.wish,))
        b.c.stick(-1)
        time.sleep(0.5)
        b.say(b.wish == (-0.12, 0.0, 0.0), "back", "wishes %s" % (b.wish,))
        b.c.stick(0.1, 0.1)
        time.sleep(0.2)
        b.say(not any(b.wish), "a stick that isn't quite in the middle", "wishes %s" % (b.wish,))
        lag = []
        for i in range(10):
            b.ready()
            t = time.monotonic()
            b.c.trigger(0)
            lag.append(b.until(lambda: not any(b.wish)) or 9)
        b.say(max(lag) < 0.15, "trigger let go, ten times", "still after %.0f ms on average, %.0f at most" % (1e3 * sum(lag) / 10, 1e3 * max(lag)))
        b.ready()
        b.stops("stick let go", lambda: b.c.stick(), 0.15, True)
        b.ready()
        b.stops("B", lambda: b.c.button("b"), 0.15, False)
        b.ready()
        b.stops("Menu again", lambda: b.c.button("menu"), 0.15, False)
        b.ready()
        b.stops("the controller is switched off", lambda: b.c.off(), 0.15, False)
        t = time.monotonic()
        b.c = Controller()
        b.until(lambda: h.follower.pad["on"])
        b.c.trigger(0)
        time.sleep(0.1)
        b.c.trigger()
        b.c.stick(1)
        time.sleep(0.6)
        b.say(b.moving(t) == 0, "back again: waits for Menu", h.follower.doing)
        b.ready()
        b.stops("it falls silent with the stick held", lambda: setattr(b.c, "steady", True), 0.5, True)
        b.ready()
        b.c.really = {xbox.GAS: 0}
        b.stops("trigger let go, but Linux drops the event", lambda: b.c.put(0, 3, 0), 0.15, True)
        b.ready()
        b.stops("a flat battery on the way", lambda: setattr(b, "note", "battery at 10.1 V, needs 10.8 V: charge it"), 0.15, False)
        b.note = ""
        b.ready()
        mac = socket.create_connection(("127.0.0.1", PORT))
        mac.sendall(b'{"keys": {"page": "x", "n": 1, "seen": 1, "ahead": -1, "turn": 0, "fast": false}}\n{"drive": {"go": false}}\n')
        time.sleep(0.4)
        b.say(h.follower.go and b.wish[0] > 0.3, "a Mac that wants to steer as well: no say", "wishes %s" % (b.wish,))
        mac.close()
        b.c.button("menu")
        time.sleep(0.3)
        missing, h.missing = h.missing, lambda: ["no lidar"]
        time.sleep(0.2)
        t = time.monotonic()
        b.c.button("menu")
        sound = b.heard(t)
        b.say(not h.follower.go and sound == [500] and b.c.shaken, "Menu while the lidar is missing", "refused: %s, beeps %s" % (h.follower.why, sound))
        h.missing = missing
        time.sleep(0.2)
        b.ready()
        t = time.monotonic()
        b.c.button("a")
        good = b.heard(t)
        t = time.monotonic()
        b.c.button("x")
        wrong = b.heard(t)
        time.sleep(0.5)
        t = time.monotonic()
        h.rec.trouble = "recording ended: the disk is full"      # as the recorder itself says it
        h.rec.stop(h.rec.trouble, wait=3)
        sound = b.heard(t)
        b.say(h.follower.go and sound[:2] == [500, 500], "the recording breaks off: it says so", "beeps %s" % sound)
        b.c.button("menu")
        time.sleep(5.6)
        b.say(not h.rec.on, "recording ends 5 s after Menu", "")
        n, worst, sets, marks = 0, 0.0, set(), []
        for d in sorted(os.listdir(b.top)):
            s = playback.Session(os.path.join(b.top, d))
            w = playback.again(s, quiet=True)
            n += len(w)
            sets.add((s.about["set"], s.about["task"], s.about["driver"]))
            marks += [r["what"] for r in s.rows["mark"]]
            worst = max([worst] + [max(abs(p - q) for p, q in zip(o[1], o[2])) for o in w])
        b.say(n > 200 and worst < 0.02 and sets == {("B: Xbox", "round the table", "by hand")} and marks == ["good", "wrong"] and good == [60] and wrong == [60, 60],
              "recorded with its marks, the same played back", "%d recordings, %d wishes, largest difference %.3f, %s, marks %s" % (len(os.listdir(b.top)), n, worst, sets, marks))

        class Board(object):
            did = []

            def beep(self, ms):
                self.did.append(ms)
        d = safety.Driver.__new__(safety.Driver)
        d.clock, d.board = time.monotonic, Board()
        d.gate = type("Gate", (), {"asked": [], "ask": lambda self, *a: self.asked.append(a)})()
        for m in ({"beep": 80}, {"beep": 1}, {"beep": 99999}, {"beep": "x"}):
            d.hear(json.dumps(m).encode())
        b.say(Board.did == [80, 10, 500] and [a[:2] for a in d.gate.asked] == [(0.0, 0.0)], "safety.py: a beep is no order", "beeps %s; nonsense stops it" % Board.did)
    finally:
        b.run.clear()
        shutil.rmtree(b.top, ignore_errors=True)
    os._exit(bool(b.fails))


def shakes():
    """The real safety rules in the pretend room of drive_check.py: does the driver feel it?"""
    import drive_check
    me = {}
    b = Bench(PORT + 20, lambda h, run: drive_check.room(h, run, me))
    try:
        assert b.until(lambda: b.h.follower.pad["on"] and b.h.news.get("volts")), "no controller"
        b.ready()
        free = len(b.c.shaken)
        b.until(lambda: me.get("note", "").startswith("blocked"), 8)
        time.sleep(0.8)
        felt = [s for t, s in b.c.shaken]
        gap = 1.30 - (me["x"] + 0.10)
        b.say(not free and 0.35 in felt and felt[-1] == 0.9 and gap > 0.05, "a low toy: softly, then hard", "%d shakes, %.0f cm left" % (len(felt), 100 * gap))
        b.c.stick(0, -1)
        b.until(lambda: me["a"] < -1.5)
        b.c.stick(1)
        b.until(lambda: me["y"] < -1.0, 5)
        b.until(lambda: me.get("note", "").startswith("blocked"), 5)
        time.sleep(0.6)
        gap = me["y"] - 0.10 + 1.7
        b.say(gap > 0.05 and b.c.shaken[-1][1] == 0.9 and time.monotonic() - b.c.shaken[-1][0] < 0.6, "stairs, full speed: stops and shakes hard", "%.0f cm left" % (100 * gap))
        b.c.stick()
        time.sleep(0.3)
        n = len(b.c.shaken)
        time.sleep(0.8)
        b.say(len(b.c.shaken) == n, "stick let go: quiet", "")
    finally:
        b.run.clear()
        shutil.rmtree(b.top, ignore_errors=True)
    os._exit(bool(b.fails))


if __name__ == "__main__":
    part = {"stops": stops, "shakes": shakes}.get(sys.argv[1] if sys.argv[1:] else "")
    if part:
        part()
    both = [subprocess.Popen([sys.executable, "-u", os.path.abspath(__file__), p]) for p in ("shakes", "stops")]
    bad = [p.wait() for p in both]
    print("All fine" if not any(bad) else "SOMETHING FAILED, see above")
    sys.exit(any(bad))
