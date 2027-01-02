#!/usr/bin/env python3
# coding=utf-8
"""
Runs ON THE ROBOT (tools/pi.sh turn-test [rad/s ...]). TURNS ON THE SPOT, through safety.py.
How well does the robot turn when told to? For each speed: left for 1.5 s, still, right for 1.5 s.
Compares what was asked with the gyro and the four wheels, which tells a weak wheel from a slipping one.
With "slide": drives 1 m ahead, so that the floor beside it has been seen, then slides left and right.
Is left really left, and how far does it get? Measured with the lidar on whatever stands still around it.
Needs half a metre free all round ("slide": 1.7 m ahead and behind together). Ctrl+C stops it. Every step is saved in /dev/shm/turn_test.json.
"""
import json
import math
import os
import signal
import subprocess
import sys
import time

sys.path[:0] = [os.getcwd(), os.path.dirname(os.path.abspath(__file__))]
import numpy as np                           # noqa: E402

from safety_drive import Pilot               # noqa: E402

SECS = 1.5


def main(speeds):
    p, rows, out = Pilot(), [], {}
    end = time.monotonic() + 40         # right after switching on, the camera program loads slowly
    while time.monotonic() < end:
        p.ask.drive(0.0, 0.0)
        n = p.look()
        if max(n["depth_age"], n["lidar_age"], n["board_age"]) < 0.3 and p.scan:
            break
    else:
        raise SystemExit("RESULT: sensors not ready: %s" % {k: v for k, v in n.items() if k.endswith("_age")})
    if not n["drives"]:
        raise SystemExit("RESULT: safety.py runs with --no-drive")
    rows += p.still(2.0)
    print("battery %s V" % next((r["volts"] for r in reversed(rows) if "volts" in r), "?"), flush=True)
    print("  asked   allowed | by the gyro: last 0.7 s  after 0.3 s  reached 63%% after | by the wheels | each wheel, counts/s", flush=True)
    for v in speeds:                                  # below: how long after the order the robot turns at 63% of it
        for sign in (1, -1):
            r = p.go(0.0, sign * v, SECS)
            rows += r
            t0 = r[0]["t"]
            late = [q for q in r if q["t"] > r[-1]["t"] - 0.7]
            turn = sum(q["turn"] for q in late) / len(late)
            at = next((q["t"] - t0 for q in r if q["turn"] / (sign * v) > 0.63), None)
            most = max(q["turn"] / (sign * v) for q in r)
            early = [q["turn"] for q in r if 0.25 < q["t"] - t0 < 0.35]
            w0, w1 = late[0]["wheels"], late[-1]["wheels"]
            per = [(b - a) / (late[-1]["t"] - late[0]["t"]) for a, b in zip(w0[:4], w1[:4])]
            print("  %+.2f    %+.2f    | %+.2f rad/s (%3.0f%%)       %+.2f        %s | %+.2f | %s %s"
                  % (sign * v, late[-1]["did"][1], turn, 100 * turn / (sign * v), sum(early) / max(1, len(early)),
                     "%.2f s" % at if at is not None else "-", sum(q["wheels"][4] for q in late) / len(late),
                     " ".join("%+6.0f" % x for x in per), ("most %.0f%% " % (100 * most)) + late[-1]["note"]), flush=True)
            rows += p.still(1.0)
    json.dump([{k: v for k, v in r.items() if k != "scan"} for r in rows], open("/dev/shm/turn_test.json", "w"))
    print("RESULT: done, turned %.0f degrees from where it started" % math.degrees(p.n["pose"][2] - rows[0]["pose"][2]), flush=True)


def shift(before, after, turn=0.0):
    """(ahead, left, turned, misfit): how far the robot moved between two scans, along its first heading, given about
    how far it turned (rad, by the gyro). The shift and turn that line them up best."""
    xy = lambda s: np.array([(v * math.cos(math.radians(-int(k))), v * math.sin(math.radians(-int(k)))) for k, v in s.items() if v < 3.5])
    a, b = xy(before)[::2], xy(after)
    best = (9e9, 0.0, 0.0, turn)
    for step, r, tr in ((0.05, 0.40, 0.10), (0.02, 0.06, 0.03), (0.01, 0.02, 0.01)):
        _, x0, y0, t0 = best
        for t in np.linspace(t0 - tr, t0 + tr, 5):
            c, s = math.cos(t), math.sin(t)
            B = np.column_stack([c * b[:, 0] - s * b[:, 1], s * b[:, 0] + c * b[:, 1]])      # turned back to the first heading
            for dx in np.arange(x0 - r, x0 + r + 1e-6, step):
                for dy in np.arange(y0 - r, y0 + r + 1e-6, step):
                    d = np.sqrt((((a - (dx, dy))[:, None] - B[None]) ** 2).sum(axis=2).min(axis=1))
                    best = min(best, (float(np.minimum(d, 0.15).mean()), dx, dy, t))
    return best[1], best[2], best[3], best[0]


def slide(first=0.0, speed=0.2, run=1.05):
    p = Pilot()
    end = time.monotonic() + 40
    while time.monotonic() < end:
        p.ask.drive(0.0, 0.0)
        n = p.look()
        if max(n["depth_age"], n["lidar_age"], n["board_age"]) < 0.3 and p.scan:
            break
    else:
        raise SystemExit("RESULT: sensors not ready")
    p.still(1.5)
    if run < 0.1:
        room = 9.0
    if first:                                               # degrees to turn left before it starts, towards more room
        a0 = p.n["pose"][2]
        p.go(0.0, math.copysign(0.8, first), 6.0, until=lambda n: abs(n["pose"][2] - a0) > math.radians(abs(first)) - 0.1)
        p.still(1.5)
    room = p.ahead()
    print("%.2f m free ahead" % room, flush=True)
    gone = lambda far: lambda n: math.hypot(n["pose"][0] - x0[0], n["pose"][1] - x0[1]) > far
    x0 = p.n["pose"]
    if room < run + 0.6:                                    # not enough room ahead: back up first
        p.go(-0.15, 0.0, 9.0, until=gone(run + 0.6 - room))
        p.still(1.0)
    x0 = p.n["pose"]
    p.go(0.25, 0.0, 7.0, until=gone(run))
    p.still(1.0)
    print("drove %.2f m ahead (%s)" % (math.hypot(p.n["pose"][0] - x0[0], p.n["pose"][1] - x0[1]), p.n["note"] or "clear"), flush=True)
    pairs = []
    for way in (1, -1, 1):
        s0, q0 = dict(p.scan), p.n["pose"]
        r = p.go(0.0, 0.0, 1.0, vy=way * speed)
        p.still(1.2)
        c, s = math.cos(q0[2]), math.sin(q0[2])
        dx, dy = p.n["pose"][0] - q0[0], p.n["pose"][1] - q0[1]
        pairs.append((way, s0, dict(p.scan), p.n["pose"][2] - q0[2], -s * dx + c * dy, c * dx + s * dy, r))
    for way, s0, s1, turn, wl, wa, r in pairs:              # worked out once it stands still: it takes a few seconds
        ahead, left, turned_, miss = shift(s0, s1, turn)
        print("asked %+.2f m/s %s for 1 s: allowed %+.2f | lidar: %+.2f m left, %+.2f ahead, turned %+.0f deg, fits to %.0f mm | wheels: %+.2f left, %+.2f ahead | gyro %+.0f deg | %s"
              % (way * speed, "left" if way > 0 else "right", r[-1]["did"][2], left, ahead, math.degrees(turned_), 1e3 * miss, wl, wa,
                 math.degrees(turn), sorted({q["note"] for q in r if q["note"]}) or "clear"), flush=True)
        print("    turning, rad/s every 0.1 s: %s" % " ".join("%+.2f" % q["turn"] for q in r[::4]), flush=True)
    print("RESULT: done", flush=True)


if __name__ == "__main__":
    here = os.getcwd()
    plain = "plain" in sys.argv                       # without the push that makes up for the slow motor board
    sys.argv = [a for a in sys.argv if a != "plain"]
    procs = [subprocess.Popen([sys.executable, "-u", os.path.join(here, f)] + (["--no-push"] if f == "safety.py" and plain else []), start_new_session=True,
                              stdout=open("/dev/shm/%s.log" % f[:-3], "w"), stderr=subprocess.STDOUT) for f in ("safety.py", "hub.py")]
    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: sys.exit(1))
    try:
        if "slide" in sys.argv:
            slide(*(float(a) for a in sys.argv[1:] if a != "slide"))
        else:
            main([min(2.0, abs(float(a))) for a in sys.argv[1:]] or [0.6, 1.2, 2.0])
    finally:
        for q in procs:
            q.send_signal(signal.SIGINT)
