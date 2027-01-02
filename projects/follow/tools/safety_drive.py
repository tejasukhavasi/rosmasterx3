#!/usr/bin/env python3
# coding=utf-8
"""
Runs ON THE ROBOT (tools/pi.sh safety-drive [speed]). DRIVES! The first real test of safety.py:
asks for things that aren't safe and checks that the robot refuses.

Face the robot at a wall 1.5 to 3 m away, with half a metre free all round. It
1. turns left about 60 degrees and back, and checks its gyro against what the lidar saw turn;
2. drives at the wall as if it weren't there (0.3 m/s unless you say otherwise) and must stop
   by itself, about 0.4 m from the middle of the robot;
3. backs away again.
A second number turns it that many degrees left (minus: right) before the test starts.
Ctrl+C stops it at any time.
"""
import json
import math
import os
import signal
import socket
import subprocess
import sys
import time

sys.path.insert(0, os.getcwd())
import safety                                # noqa: E402


class Pilot(object):
    def __init__(self, news=safety.NEWS[1]):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(news)
        self.sock.settimeout(1.0)
        self.ask, self.n, self.scan = safety.Asker(), None, {}

    def look(self):
        """The next news from safety.py."""
        try:
            self.n = json.loads(self.sock.recv(65535).decode())
        except socket.timeout:
            raise SystemExit("RESULT: safety.py went quiet, so I stopped")
        self.scan = self.n.get("scan", self.scan)
        return self.n

    def go(self, vx, vz, secs, until=lambda n: False, vy=0.0):
        """Keep asking for this. Returns the news of every step."""
        out, end = [], time.monotonic() + secs
        while time.monotonic() < end:
            self.ask.drive(vx, vz, vy)
            out.append(self.look())
            if until(out[-1]):
                break
        return out

    def still(self, secs=1.0):
        return self.go(0.0, 0.0, secs)

    def ahead(self):
        d = [float(v) * math.cos(math.radians(int(k))) for k, v in self.scan.items() if min(int(k), 360 - int(k)) <= 5]
        return sorted(d)[len(d) // 2] if d else None


def turned(before, after):
    """How far left the robot turned between two lidar scans, in degrees: the shift that lines them up best."""
    best = (9e9, 0)
    for s in range(-179, 181):
        d = [min(0.5, abs(v - after[k])) for k, v in ((str((int(k) + s) % 360), v) for k, v in before.items()) if k in after]
        if len(d) > 60:
            best = min(best, (sum(d) / len(d), s))
    return best[1]                                   # lidar degrees run clockwise, so a left turn moves things to higher ones


def main(speed=0.3, news=safety.NEWS[1], first=0.0):
    p = Pilot(news)
    end = time.monotonic() + 40         # right after switching on, the camera program loads slowly
    while time.monotonic() < end:
        p.ask.drive(0.0, 0.0)
        n = p.look()
        if n["depth_age"] < 0.3 and n["lidar_age"] < 0.3 and n["board_age"] < 0.3 and p.scan:
            break
    else:
        raise SystemExit("RESULT: sensors not ready: %s" % {k: v for k, v in n.items() if k.endswith("_age")})
    if not n["drives"]:
        print("safety.py runs with --no-drive, so nothing will move.", flush=True)
    p.still(2.0)
    if first:                                         # face the wall before the test begins
        a0, before = p.n["pose"][2], dict(p.scan)
        p.go(0.0, math.copysign(0.8, first), 5.0, until=lambda n: abs(n["pose"][2] - a0) > math.radians(abs(first) - 3))
        p.still(1.5)
        gyro, lidar = math.degrees(p.n["pose"][2] - a0), turned(before, p.scan)
        print("Turned first: gyro says %.0f degrees left, lidar says %.0f, wall %s m ahead" % (gyro, lidar, p.ahead()), flush=True)
        if abs(gyro - lidar) > 12 or abs(gyro - first) > 12:
            raise SystemExit("RESULT: stopped here, because that turn went wrong (%s)" % p.n["note"])
    print("Turning left.", flush=True)
    a0, before = p.n["pose"][2], dict(p.scan)
    p.go(0.0, 0.8, 4.0, until=lambda n: abs(n["pose"][2] - a0) > math.radians(60))
    p.still(1.5)
    gyro, lidar = math.degrees(p.n["pose"][2] - a0), turned(before, p.scan)
    good = abs(gyro - lidar) < 12 and gyro > 20
    print("  gyro says %.0f degrees left, lidar says %.0f: %s" % (gyro, lidar, "they agree" if good else "THEY DON'T AGREE"), flush=True)
    if not good:
        p.still(0.5)
        raise SystemExit("RESULT: stopped here, because turning is measured wrongly or was blocked (%s)" % p.n["note"])
    p.go(0.0, -0.8, 4.0, until=lambda n: n["pose"][2] - a0 < math.radians(3))
    p.still(1.0)
    start, x0 = p.ahead(), p.n["pose"][:2]
    print("Driving at the wall, %s m ahead, asking for %.2f m/s." % ("%.2f" % start if start else "?", speed), flush=True)
    r = p.go(speed, 0.0, 15.0, until=lambda n: n["did"][0] == 0 and math.hypot(n["pose"][0] - x0[0], n["pose"][1] - x0[1]) > 0.1)
    top, why = max(n["speed"] for n in r), r[-1]["note"]      # why it first stood still
    p.go(speed, 0.0, 1.5)                             # keeps insisting: it must not creep closer
    left = p.ahead()
    p.still(0.5)
    gone = math.hypot(p.n["pose"][0] - x0[0], p.n["pose"][1] - x0[1])
    print("  reached %.2f m/s, went %.2f m by its wheels, stopped with %s m left (%s)" % (top, gone, "%.2f" % left if left else "?", why), flush=True)
    p.go(-0.15, 0.0, 6.0, until=lambda n: math.hypot(n["pose"][0] - x0[0], n["pose"][1] - x0[1]) < 0.05)
    p.still(0.5)
    ok = left is not None and 0.30 <= left <= 0.60 and "ahead" in why
    print("RESULT: %s" % ("it refused to hit the wall" if ok else "CHECK THIS: it should stop 0.35 to 0.5 m from the wall"), flush=True)


if __name__ == "__main__":
    here = os.getcwd()
    procs = [subprocess.Popen([sys.executable, "-u", os.path.join(here, f)], start_new_session=True,
                              stdout=open("/dev/shm/%s.log" % f[:-3], "w"), stderr=subprocess.STDOUT) for f in ("safety.py", "hub.py")]
    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: sys.exit(1))
    try:
        main(min(0.7, float(sys.argv[1])) if len(sys.argv) > 1 else 0.3, first=float(sys.argv[2]) if len(sys.argv) > 2 else 0.0)
    finally:
        for q in procs:
            q.send_signal(signal.SIGINT)
