#!/usr/bin/env python3
# coding=utf-8
"""
Runs ON THE ROBOT, next to safety.py. Owns the camera.
- Every depth picture becomes a short list of things that could be bumped into, for safety.py.
- Up to 15 times a second the Mac gets the newest colour and depth picture, the lidar scan and
  where the robot was at that moment (link.py). It answers with where the target is.
- follow.py turns that into a wish to move, which goes to safety.py.

    python3 hub.py [--seconds 20]      # prints once a second what is going on
"""
import argparse
import json
import math
import signal
import socket
import time

import cv2 as cv
import numpy as np

import obstacles
from follow import Follower
from link import Link, Target
from safety import NEWS, Asker

SEND_EVERY = 1.0 / 15.5         # s between pictures to the Mac
QUALITY = 65                    # JPEG quality for sending: a third of the camera's own size, 10 ms of work


class Hub(object):
    def __init__(self, camera, quality=QUALITY):
        self.cam, self.ask, self.quality = camera, Asker(), quality
        self.last_depth = self.last_color = self.sent_t = -1.0
        self.news, self.scan, self.target = {}, {}, Target()
        self.heard, self.gap = 0, 0.0           # news from safety.py, and the longest wait between two of its steps
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(NEWS[0])
        self.sock.setblocking(False)
        self.cells, self.blind = [], False
        self.follower, self.asked = Follower(), None
        self.link = Link(on_line=self.from_mac)

    def from_mac(self, msg):
        if "target" in msg:
            self.target.hear(msg["target"], time.monotonic())
        if "drive" in msg:
            self.follower.hear(msg["drive"], time.monotonic())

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
            points, self.blind = obstacles.depth_points(depth)
            self.cells = obstacles.depth_cells(points)
            self.ask.depth(min(depth_t + steady, now), self.blind, self.cells)
        self.listen()
        self.steer()
        if jpeg is not None and color_t != self.last_color and now - self.sent_t >= SEND_EVERY:
            self.last_color, self.sent_t = color_t, max(self.sent_t + SEND_EVERY, now - SEND_EVERY)
            t, scan, volts = min(color_t + steady, now), self.scan, self.news.get("volts")
            fresh = depth is not None and abs(depth_t - color_t) < 0.15

            def make():
                pic = squeeze(jpeg, self.quality)
                if pic is None:
                    self.cam.damaged += 1
                    return None
                png = cv.imencode(".png", depth[::2, ::2], [cv.IMWRITE_PNG_COMPRESSION, 1])[1].tobytes() if fresh else b""
                return {"t": round(t, 4), "pose": [round(v, 4) for v in self.target.pose_at(t)], "scan": scan,
                        "volts": volts, "note": self.news.get("note"), "drives": self.news.get("drives"), "doing": self.follower.doing,
                        "held": self.follower.held, "want": self.news.get("want"), "did": self.news.get("did")}, pic, png
            self.link.offer(make)
        return new

    def steer(self):
        """Say what movement we'd like. Silent without GO, so that other programs may ask."""
        now = time.monotonic()
        wish = self.follower.step(now, self.target.now(now), self.news["pose"][2] if self.news else 0.0)
        if wish is not None or self.asked is not None:
            self.ask.drive(*(wish or (0.0, 0.0)))
        self.asked = wish

    def listen(self):
        """Catch up with what safety.py said."""
        while True:
            try:
                old, self.news = self.news, json.loads(self.sock.recv(65535).decode())
            except (BlockingIOError, ValueError):
                break
            if "volts" not in self.news and "volts" in old:
                self.news["volts"] = old["volts"]
            self.heard, self.gap = self.heard + 1, max(self.gap, self.news["t"] - old.get("t", self.news["t"]))
            self.scan = self.news.get("scan", self.scan)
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
    ap.add_argument("--quality", type=int, default=QUALITY, help="JPEG quality for the Mac, 0 = the camera's own")
    args = ap.parse_args()
    from orbbec_camera import OrbbecCamera
    cam = OrbbecCamera(decode=False)
    if not cam.isOpened() or not cam.with_depth:
        raise SystemExit("[hub] no depth camera: %s" % cam.error)
    hub, stop = Hub(cam, args.quality), []
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: stop.append(1))
    print("[hub] camera on, waiting for the Mac", flush=True)
    t0 = shown = time.monotonic()
    n = 0
    while not stop and not (args.seconds and time.monotonic() - t0 > args.seconds):
        n += hub.step()
        if time.monotonic() - shown > 1.0:
            now, w, k = time.monotonic(), hub.news, hub.link
            ahead = [c[0] for c in hub.cells if abs(c[1]) < 0.18]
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
                print("[follow] %s%s" % (hub.follower.doing, ", wishes %.2f m/s %.2f rad/s" % hub.asked if hub.asked else ""), flush=True)
                print("[link] %d pictures/s, %.1f MB/s, there and back %s | %d targets/s, picture to target %s | %s"
                      % (k.sent, k.bytes / 1e6, spread(trips), len(ages), spread(ages),
                         "no target" if g is None else "%s %s %s" % (g["state"],
                         "%.0f deg" % math.degrees(g["bearing"]) if g["bearing"] is not None else "",
                         "%.2f m" % g["dist"] if g["dist"] is not None else "")), flush=True)
                k.sent = k.bytes = 0
            shown, n = now, 0
            hub.heard, hub.gap = 0, 0.0
    cam.close()


if __name__ == "__main__":
    main()
