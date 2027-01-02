#!/usr/bin/env python3
"""Runs ON THE MAC (tools/pi.sh follow-check), with the robot's wheels locked. Plays the Mac's part:
invents a target, presses GO, breaks things, and checks what the robot would have done.
The robot needs 1.5 m of free space ahead: it won't plan a straight way to someone inside a wall.
"""
import os
import json
import socket
import struct
import threading
import time

PORT = 6520


SIDE = -1 if os.environ.get("SIDE") == "right" else 1     # where the pretend target starts: needs 1.5 m free there too


class Mac(object):
    def __init__(self):
        self.s = socket.create_connection(("127.0.0.1", PORT), timeout=5)
        self.h, self.on, self.log, self.answered = {}, True, [], 0.0
        self.say = dict(state="follow", bearing=0.4 * SIDE, dist=1.4, go=False, keep=0.8, top=0.3)
        self.talk, self.talking = True, threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        f = self.s.makefile("rb")
        try:
            while self.on:
                h = json.loads(f.read(struct.unpack("<I", f.read(4))[0]))
                f.read(h["jpeg"] + h["depth"])
                self.h = h
                self.log.append((h["t"], h.get("want") or (0, 0)))
                q = self.say
                out = [{"got": h["seq"]}]
                if self.talk:
                    self.answered = h["t"]
                    out += [{"target": {"t": h["t"], "state": q["state"], "bearing": q["bearing"], "dist": q["dist"], "alone": q.get("alone", False)}},
                            {"drive": {"go": q["go"], "keep": q["keep"], "top": q["top"]}}]
                self.send(out)
        except (OSError, struct.error, ValueError):
            pass

    def send(self, out):
        with self.talking:
            self.s.sendall("".join(json.dumps(o) + "\n" for o in out).encode())

    def go(self, on):
        """GO and Stop don't wait for the next picture."""
        self.say["go"] = on
        self.send([{"drive": {"go": on, "keep": self.say["keep"], "top": self.say["top"]}}])

    def close(self):
        self.on = False
        self.s.shutdown(socket.SHUT_RDWR)
        self.s.close()


bad = 0


def check(name, m, want, within=1.0, hold=0.7, once=False):
    """want(vx, vz, header) -> bool on what the robot wishes; must become true in time and stay so. once: for `hold` s is enough."""
    global bad
    t0 = time.time()
    good = None
    while time.time() - t0 < within + hold:
        h = m.h
        if not want(*(h.get("want") or (0, 0))[:2], h) or h.get("drives") is not False:
            good = None
        elif good is None:
            good = time.time()
        elif once and time.time() - good > hold:
            break
        time.sleep(0.01)
    ok = good is not None and good - t0 <= within
    bad += not ok
    vx, vz = (m.h.get("want") or (0, 0))[:2]
    print("%-4s %-46s after %s, wishes %.2f m/s %5.2f rad/s  (%s)" % ("ok" if ok else "BAD", name,
          "%.2f s" % (good - t0) if good else "never", vx, vz, m.h.get("doing")), flush=True)


end = time.time() + 25
while True:
    try:
        m = Mac()
        time.sleep(1.0)
        if m.h.get("want") is not None:
            break
        m.close()
    except OSError:
        pass
    if time.time() > end:
        raise SystemExit("The robot's hub didn't start, see pi_reports/live-robot.log")
    time.sleep(0.5)
if m.h.get("drives") is not False:
    raise SystemExit("The wheels are NOT locked. I won't test like this")
still = lambda x, z, h: x == 0 and z == 0
check("no GO: stands still", m, still)
m.say["go"] = True
check("GO, target 1.4 m away to the %s" % ("left" if SIDE > 0 else "right"), m, lambda x, z, h: z * SIDE > 0.3 and x >= 0)
m.say["bearing"] = 0.0
check("target straight ahead: drives", m, lambda x, z, h: 0.2 < x <= 0.3 and abs(z) < 0.1, 1.5)
m.say["dist"] = 0.8
check("at the right distance: stands still", m, still)
m.say["dist"] = 0.5
check("too close: backs away", m, lambda x, z, h: -0.13 < x < 0)
m.say.update(state="check", bearing=-0.5, dist=1.4)
check("not sure it's them: turns only", m, lambda x, z, h: x == 0 and z < -0.3)
m.say.update(state="search", bearing=-1.5, dist=None)
m.say.update(state="follow", bearing=-0.6, dist=0.7)
check("walks past, someone else about: ordinary turn", m, lambda x, z, h: x < -0.1 and -1.25 < z < -0.5)
m.say.update(alone=True)
check("walks past close by: turns after them, backs away", m, lambda x, z, h: x < -0.1 and z < -1.2)
for k in range(12):                                     # walks across to the right, nearer than the follow distance
    m.say.update(state="follow", bearing=0.25 - 0.045 * k, dist=0.85)
    time.sleep(0.08)
m.say.update(state="search", bearing=-1.2, dist=None)
check("lost to the right: looks to the right", m, lambda x, z, h: z < -0.3, 1.0, 0.2)
check("can't turn that way (wheels locked): other way round", m, lambda x, z, h: z > 0.3, 2.5, 0.5, once=True)     # locked both ways, so it goes on changing sides
m.say.update(state="follow", bearing=0.0, dist=1.4, top=9, keep=-5)
check("nonsense settings are limited", m, lambda x, z, h: 0.3 < x <= 0.7, 1.5)
m.say.update(top=float("nan"))
check("nonsense speed: stands still", m, still)
m.say.update(top=0.3, keep=0.8)
check("sensible again: drives", m, lambda x, z, h: x > 0.1)
time.sleep(0.5)
m.say.update(state="search", dist=None)
check("just lost: looks, or goes on that way if there is room", m, lambda x, z, h: 0 <= x <= 0.3, 1.0, 1.0)
m.say.update(state="follow", dist=1.4)
check("found again: drives", m, lambda x, z, h: x > 0.1)
m.go(False)
check("Stop", m, still, 0.6)
m.say["go"] = True
time.sleep(0.8)
# Timed on the robot's own clock, so that slow Wi-Fi doesn't count: from the last picture it got an
# answer for to the last one in which it still wished to move.
for n in range(3):
    m.log, m.talk = [], False
    time.sleep(3.4)
    took = max([t for t, want in m.log if any(want)], default=m.answered) - m.answered
    bad += took > 0.95
    print("%-4s the Mac goes quiet: stands still %.2f s after the last target" % ("ok" if took <= 0.95 else "BAD", took), flush=True)
    if n < 2:
        m.talk = True
        m.go(False)
        time.sleep(0.3)
        m.go(True)
        time.sleep(1.5)
m.talk = True
check("the Mac is back, GO not pressed again", m, lambda x, z, h: still(x, z, h) and h["held"])
m.go(False)
time.sleep(0.3)
m.go(True)
check("GO pressed again: drives", m, lambda x, z, h: x > 0.1)
m.close()
time.sleep(3.0)
m = Mac()
m.say.update(go=True, bearing=0.0)
time.sleep(1.0)
check("connection lost and back: waits for GO", m, lambda x, z, h: still(x, z, h) and h["held"])
m.close()
print("All passed, with the wheels locked" if not bad else "%d FAILED" % bad)
