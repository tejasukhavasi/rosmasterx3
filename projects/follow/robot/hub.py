#!/usr/bin/env python3
# coding=utf-8
"""
Runs ON THE ROBOT, next to safety.py. Owns the camera.
- Every depth picture becomes a short list of things that could be bumped into, for safety.py.
- Up to 15 times a second the Mac gets the newest colour and depth picture, the lidar scan and
  where the robot was at that moment (link.py). It answers with where the target is.
- follow.py turns that into a wish to move, which goes to safety.py.

    python3 hub.py [--seconds 20]      # prints once a second what is going on

With --hand the Mac's keys steer instead (hand.py), with --xbox a controller beside the robot (xbox.py).
"""
import argparse
import base64
import collections
import json
import math
import signal
import socket
import time

import cv2 as cv
import numpy as np

import obstacles
import planner
from follow import Follower
from hand import Hand
from link import Link, Target
from recorder import Recorder
from safety import NEWS, Asker
from xbox import Pad, Stick

SEND_EVERY = 1.0 / 15.5         # s between pictures to the Mac
QUALITY = 65                    # JPEG quality for sending: a third of the camera's own size, 10 ms of work


RECORD_ON_S = 5.0               # s a recording goes on after GO ended
LOW_V = 10.8                    # V: the driver beside the robot hears that it will stop soon
# What a driver without a screen hears: lengths in ms. Long ones mean trouble.
SOUNDS = {"go": [200], "stop": [80, 80], "refused": [500], "gone": [100] * 4, "not recording": [500, 500], "battery": [500, 500, 500], "good": [60], "wrong": [60, 60]}


class Hub(object):
    def __init__(self, camera, quality=QUALITY, always=False, hand=False, pad=None, tasks=()):
        self.rec, self.always, self.go_t, self.rec_color = Recorder(), always, -1e9, -1.0      # always: also with the wheels locked
        self.about = {}                         # what the Mac says about this drive: set, task, driver
        self.cam, self.ask, self.quality = camera, Asker(), quality
        self.last_depth = self.last_color = self.sent_t = -1.0
        self.news, self.scan, self.target = {}, {}, Target()
        self.heard, self.gap = 0, 0.0           # news from safety.py, and the longest wait between two of its steps
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(NEWS[0])
        self.sock.setblocking(False)
        self.cells, self.blind = [], False
        self.near, self.cause, self.view_t = [], None, -1.0
        self.hand = hand                        # driven with the Mac's keys: then nothing here follows anybody
        self.pad = pad                          # xbox.Pad: the controller steers, and the Mac has no say
        self.follower, self.asked = Stick(tasks) if pad else Hand() if hand else Follower(), None
        self.beeps, self.shaken, self.warned, self.rec_was = collections.deque(maxlen=40), -1e9, -1e9, False      # (when, ms)
        self.steps = collections.deque(maxlen=300)      # what the robot did since the last picture, for the Mac's record
        self.inbox = collections.deque(maxlen=500)
        self.link = Link(on_line=self.from_mac)

    def from_mac(self, msg):
        """Kept until the next step, so that everything happens in one order, the one in the recording."""
        if self.pad is None:
            self.inbox.append((time.monotonic(), msg if isinstance(msg, dict) else {"drive": {}}))      # nonsense means stop

    def hear_mac(self):
        while self.inbox:
            t, msg = self.inbox.popleft()
            if "got" not in msg:
                self.rec.add("mac", t, msg)
            if isinstance(msg.get("about"), dict):
                self.about = {k: str(v)[:300] for k, v in msg["about"].items() if k in ("set", "task", "driver")}
                self.rec.tell(self.about)
            if "keys" in msg and self.hand:
                self.follower.press(msg["keys"], t)
            if "target" in msg and not self.hand:
                self.target.hear(msg["target"], t)
            if "drive" in msg:
                self.follower.hear(msg["drive"] if isinstance(msg["drive"], dict) else {}, t)
                self.record(t)              # so that what comes after GO is already in it

    def hear_pad(self):
        f, now = self.follower, time.monotonic()
        msg = self.pad.read(now)
        f.press(msg, now)
        self.rec.add("pad", now, dict(msg, go=f.go))       # go: whether Menu was accepted, for playing it back
        if f.go:
            self.about = {"task": f.tasks[f.nr]}
        self.record(now)
        while f.told:
            what = f.told.popleft()
            if what[0] == "mark":
                self.say(what[1] if self.rec.on else "refused", now)
                self.rec.add("mark", now, {"what": what[1]})
            elif what[0] == "task":
                print("[xbox] task %d: %s" % (what[1], f.tasks[f.nr]), flush=True)
                self.beeps.clear()
                self.say([80] * what[1], now)
            else:
                print("[xbox] %s%s" % (what, ": " + f.why if f.why else ""), flush=True)
                self.say(what, now)
                if what in ("refused", "gone"):
                    self.pad.shake(1.0, 0.4)
        # Driving, but not recorded: the driver can't see that.
        drives = self.news.get("drives") or self.always
        if f.go and drives and not self.rec.on and (self.rec_was or self.rec.trouble and self.warned < f.began):
            self.warned = now
            self.say("not recording", now)
        self.rec_was = self.rec.on
        if f.go and self.news.get("volts", 99) < LOW_V and now - self.warned > 60:
            self.warned = now
            self.say("battery", now)
        # It shakes while it is held back: hard when nothing is let through.
        w = self.news
        if f.go and w and w["note"] and w["note"] != "no orders" and now - self.shaken > 0.4:
            want, did = w["want"], w["did"]
            less = abs(want[0] - did[0]) > 0.05 or abs(want[1] - did[1]) > 0.2
            if less:
                self.shaken = now
                self.pad.shake(0.9 if not any(did) else 0.35, 0.25)
        while self.beeps and now >= self.beeps[0][0]:
            self.ask.beep(self.beeps.popleft()[1])

    def say(self, what, now):
        t = max([now] + [t + 0.001 * ms + 0.3 for t, ms in list(self.beeps)[-1:]])
        for ms in SOUNDS[what] if isinstance(what, str) else what:
            self.beeps.append((t, ms))
            t += 0.001 * ms + 0.12

    def step(self):
        """Wait for a picture and pass it on. True when there was new depth."""
        self.cam.get_frame()
        c = self.cam
        with c.lock:
            jpeg, color_t, depth, depth_t = c._color, c._color_t, c._depth, c._depth_t
        steady = time.monotonic() - time.time()                 # the camera stamps by the clock on the wall
        now = time.monotonic()
        new = depth is not None and depth_t != self.last_depth
        if new:
            self.last_depth = depth_t
            self.rec.add("depth", min(depth_t + steady, now), depth)
            points, self.blind = obstacles.depth_points(depth)
            self.cells = np.vstack([obstacles.depth_cells(points), obstacles.drop_cells(obstacles.depth_drops(depth))])
            self.ask.depth(min(depth_t + steady, now), self.blind, self.cells)
            if self.news and not self.blind:
                self.follower.plan.see_depth(self.cells, self.target.pose_at(min(depth_t + steady, now)), now)
        if jpeg is not None and color_t != self.rec_color:
            self.rec_color = color_t
            self.rec.add("color", min(color_t + steady, now), jpeg)
        self.hear_mac()
        if self.pad:
            self.hear_pad()
        self.record(now)                # before steer(): the first wish after GO belongs in it
        self.listen()
        self.steer()
        if jpeg is not None and color_t != self.last_color and now - self.sent_t >= SEND_EVERY:
            self.last_color, self.sent_t = color_t, max(self.sent_t + SEND_EVERY, now - SEND_EVERY)
            t, scan, volts = min(color_t + steady, now), self.scan, self.news.get("volts")
            fresh = depth is not None and abs(depth_t - color_t) < 0.15
            view = self.view(now) if self.hand else {}

            def make():
                pic = squeeze(jpeg, self.quality)
                if pic is None:
                    self.cam.damaged += 1
                    return None
                steps = [self.steps.popleft() for _ in range(len(self.steps))]
                png = cv.imencode(".png", depth[::2, ::2], [cv.IMWRITE_PNG_COMPRESSION, 1])[1].tobytes() if fresh else b""
                return dict(view, **{"t": round(t, 4), "pose": [round(v, 4) for v in self.target.pose_at(t)], "scan": scan,
                        "volts": volts, "note": self.news.get("note"), "drives": self.news.get("drives"), "doing": self.follower.doing, "steps": steps,
                        "rec": self.rec.status(), "task": self.about.get("task"), "hand": self.hand, "speed": self.news.get("speed"), "turn": self.news.get("turn"), "held": self.follower.held, "why": self.follower.why, "missing": self.missing(), "want": self.news.get("want"), "did": self.news.get("did")}), pic, png
            self.link.offer(make)
        return new

    def view(self, now):
        """For whoever drives by hand: what safety.py keeps off, seen or remembered, and the map, five times a second."""
        w, out = self.news, {}
        if now - self.view_t >= 0.2 and w:
            self.view_t = now
            (x, y), m = self.follower.plan.local(now, w["pose"])
            out["map"] = {"x": round(x, 2), "y": round(y, 2), "cell": planner.CELL, "n": len(m), "png": base64.b64encode(cv.imencode(".png", m)[1].tobytes()).decode()}
        return dict(out, now=w.get("pose"), near=self.near, cause=self.cause, old=round(self.follower.age(now), 2))

    def record(self, now):
        """Every drive is recorded whole, from GO until a little after it (BUGS.md I2)."""
        f = self.follower
        if self.always and self.news or (self.news.get("drives") and f.go and not f.held):
            self.go_t = now
        if now - self.go_t < RECORD_ON_S:
            if not self.rec.on and not self.rec.busy and not self.rec.trouble:
                o, about = obstacles, dict({"set": "B: Xbox" if self.pad else "A: MacBook", "task": "", "driver": "by hand"} if self.hand or self.pad else
                                            {"set": "follow", "task": "", "driver": "follow.py"}, **self.about)
                about["robot"] = {"camera": {"ahead": o.CAM_X, "high": o.CAM_H, "tilt": o.CAM_TILT, "f": o.CAM_F, "size": [640, 480]},
                                  "outline": [o.NOSE, o.TAIL, o.HALF_WID], "limits": [o.Gate.MAX_FWD, o.Gate.MAX_BACK, o.Gate.MAX_TURN],
                                  "drives": self.news.get("drives")}
                if self.rec.start(about, f.state()):
                    print("[hub] recording to %s" % self.rec.folder, flush=True)
                else:
                    print("[hub] NOT recording: %s" % self.rec.trouble, flush=True)
        elif self.rec.on:
            self.rec.stop("GO ended", wait=0)
        if not f.go and not self.always:
            self.rec.trouble = ""                   # try again with the next GO

    def missing(self):
        """What has to be put right before GO (BUGS.md S7)."""
        now = time.monotonic()
        if not self.news or now - self.news["t"] > 0.5:
            return ["the safety program isn't running"]
        slow = (self.follower if self.hand or self.pad else self.target).slow(now)
        out = self.news.get("missing", ["still checking"])
        if self.hand or self.pad:                       # a driver may want to get out of a tight corner; safety.py still keeps it off things
            out = [m for m in out if not m.startswith("no room to turn")]
        return out + ([slow] if slow else [])

    def steer(self):
        """Say what movement we'd like. Silent without GO, so that other programs may ask."""
        now = time.monotonic()
        g, w = self.target.now(now), self.news
        if w and w.get("drives"):                       # with the wheels locked GO may always be tried
            self.follower.missing = self.missing()
            if self.follower.go and "battery" in w["note"]:
                self.follower.halt(w["note"])
                self.rec.add("halt", now, {"why": w["note"]})
        before = self.follower.last
        wish = self.follower.step(now, g, w["pose"] if w else (0.0, 0.0, 0.0))
        if w:
            r = lambda v: None if v is None else round(v, 3)
            g = g or {}
            self.steps.append([r(now)] + w["pose"] + [w["speed"], w["turn"], (w.get("wheels") or [0])[-1], *(r(v) for v in (wish or (0, 0))[:2]), *w["did"][:2],
                               g.get("state"), r(g.get("bearing")), r(g.get("dist")), r(g.get("age")), r(g.get("away")), self.follower.doing, w["note"],
                               r((wish or (0, 0, 0))[2]), w["did"][2], r(self.follower.plan.length)])
        if wish is not None:
            self.rec.add("wish", now, {"dt": None if before is None else now - before, "pose": w["pose"] if w else None, "wish": [round(v, 3) for v in wish], "doing": self.follower.doing, "target": self.target.now(now)})
        if wish is not None or self.asked is not None:
            self.ask.drive(*(wish or (0.0, 0.0, 0.0)))
        self.asked = wish

    def listen(self):
        """Catch up with what safety.py said."""
        while True:
            try:
                old, self.news = self.news, json.loads(self.sock.recv(65535).decode())
            except (BlockingIOError, ValueError):
                break
            self.rec.add("robot", self.news["t"], self.news)
            self.news = dict(self.news)
            for k in ("volts", "missing"):
                if k not in self.news and k in old:
                    self.news[k] = old[k]
            self.heard, self.gap = self.heard + 1, max(self.gap, self.news["t"] - old.get("t", self.news["t"]))
            self.scan = self.news.get("scan", self.scan)
            self.near, self.cause = self.news.get("near", self.near), self.news.get("cause", self.cause)
            if "echo" in self.news:
                self.follower.plan.see_lidar(self.news["echo"], self.news["pose"], time.monotonic())
            self.target.moved(self.news["t"], self.news["pose"])


def squeeze(jpeg, quality):
    """The same picture in fewer bytes, or None if part of it is missing. quality 0: as the camera made it."""
    img = cv.imdecode(np.frombuffer(jpeg, np.uint8), cv.IMREAD_COLOR) if quality else None
    if img is not None and cut_off(img):
        return None
    return jpeg if img is None else cv.imencode(".jpg", img, [cv.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()


def cut_off(img):
    """Is the bottom one flat mid grey? That is how the missing part of a JPEG comes out."""
    end = img[-8:].astype(np.int16)
    return bool((np.abs(end - 128) <= 2).all())


def spread(seconds):
    v = sorted(seconds)
    return "%d/%d/%d ms" % (1e3 * v[len(v) // 2], 1e3 * v[int(len(v) * 0.95)], 1e3 * v[-1]) if v else "-"


def main():
    ap = argparse.ArgumentParser(description="The follow bot's sensor hub")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long")
    ap.add_argument("--hand", action="store_true", help="driven with the keys of the Mac (mac/drive.py) instead of following")
    ap.add_argument("--xbox", action="store_true", help="driven with an Xbox controller beside the robot (xbox.py)")
    ap.add_argument("--tasks", help="with --xbox: a file with one task per line")
    ap.add_argument("--record", action="store_true", help="record all the time, also with the wheels locked")
    ap.add_argument("--quality", type=int, default=QUALITY, help="JPEG quality for the Mac, 0 = the camera's own")
    args = ap.parse_args()
    from orbbec_camera import OrbbecCamera
    cam = OrbbecCamera(decode=False)
    if not cam.isOpened() or not cam.with_depth:
        raise SystemExit("[hub] no depth camera: %s" % cam.error)
    tasks = [t.strip()[:300] for t in open(args.tasks) if t.strip()] if args.tasks else []
    hub, stop = Hub(cam, args.quality, args.record, args.hand, Pad() if args.xbox else None, tasks), []
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: stop.append(1))
    print("[hub] camera on, waiting for the %s" % ("controller" if args.xbox else "Mac"), flush=True)
    if args.xbox:
        for i, t in enumerate(hub.follower.tasks):
            print("[xbox] task %d: %s" % (i + 1, t or "(none given)"), flush=True)
    t0 = shown = time.monotonic()
    n = 0
    try:
        while not stop and not (args.seconds and time.monotonic() - t0 > args.seconds):
            n += hub.step()
            if time.monotonic() - shown > 1.0:
                now, w, k = time.monotonic(), hub.news, hub.link
                ahead = [c[0] for c in hub.cells if abs(c[1]) < 0.18]
                drop = [c[0] for c in hub.cells if c[2] == obstacles.DROP]
                if drop:
                    print("[hub] the floor ends %.2f m ahead" % min(drop), flush=True)
                safe = ("safety %d/s, longest gap %.2f s, did %s of %s, ages lidar %.2f depth %.2f board %.2f %s"
                        % (hub.heard, hub.gap, w["did"], w["want"], w["lidar_age"], w["depth_age"], w["board_age"], w["note"])
                        if w and now - w["t"] < 0.5 else "safety: not running")
                if cam.damaged:
                    print("[hub] skipped %d cut-off pictures (%d bytes, a good one has %d)" % ((cam.damaged,) + cam.sizes), flush=True)
                    cam.damaged = 0
                print("[hub] %d depth/s | nearest in depth ahead %s | lidar %d echoes | %s"
                      % (n, "%.2f m" % min(ahead) if ahead else "-", len(hub.scan), safe), flush=True)
                if k.connected or k.sent:
                    g = hub.target.now(now)
                    trips, k.trips = k.trips, []
                    ages, hub.target.ages = hub.target.ages, []
                    print("[follow] %s%s" % (hub.follower.doing, ", wishes %.2f m/s, %.2f rad/s, %.2f m/s left" % hub.asked if hub.asked else ""), flush=True)
                    print("[link] %d pictures/s, %.1f MB/s, there and back %s | %d targets/s, picture to target %s | %s"
                          % (k.sent, k.bytes / 1e6, spread(trips), len(ages), spread(ages),
                             "no target" if g is None else "%s %s %s" % (g["state"],
                             "%.0f deg" % math.degrees(g["bearing"]) if g["bearing"] is not None else "",
                             "%.2f m" % g["dist"] if g["dist"] is not None else "")), flush=True)
                    k.sent = k.bytes = 0
                if hub.pad:
                    print("[xbox] %s%s%s | longest silence %.2f s" % (hub.follower.doing, ", wishes %.2f m/s, %.2f rad/s" % hub.asked[:2] if hub.asked else "",
                          ", recording %.0f s" % hub.rec.status()["s"] if hub.rec.on else "", hub.pad.longest), flush=True)
                    hub.pad.longest = 0.0
                shown, n = now, 0
                hub.heard, hub.gap = 0, 0.0
    except OSError as e:                # printing fails once the connection to the Mac is gone
        stop.append(e)
    finally:                            # whatever happened: close the recording properly
        hub.rec.stop("the program ended" if args.seconds or stop[:1] == [1] else "the connection to the Mac was lost" if stop else "the program crashed")
        cam.close()


if __name__ == "__main__":
    main()
