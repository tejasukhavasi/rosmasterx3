#!/usr/bin/env python3
"""Runs ON THE MAC. Pretends to be the robot: plays a recording through the real link (robot/link.py)
at its real speed, so mac/live.py can be tested without the robot.

    .venv/bin/python projects/follow/tools/play_robot.py pi_reports/rec-130221 [--port 6520] [--hold 25]
"""
import argparse
import io
import json
import os
import sys
import time

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "robot"), os.path.join(HERE, "..", "mac")]
from link import Link, Target                       # noqa: E402
from follow import Follower                         # noqa: E402
from hub import QUALITY, spread, squeeze                              # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("rec")
ap.add_argument("--port", type=int, default=6520)
ap.add_argument("--hold", type=float, default=25, help="s to repeat the first picture, while Qwen loads")
a = ap.parse_args()
meta = json.load(open(a.rec + "/meta.json"))
rows = json.load(open(a.rec + "/motion.json"))["rows"]
yaw_t = np.array([r[0] for r in rows])
yaw = np.concatenate([[0], np.cumsum(-np.array([r[3] for r in rows])[1:] * np.diff(yaw_t))])
target = Target()
follower = Follower()


def hear(m):
    now = time.monotonic()
    if "target" in m:
        target.hear(m["target"], now)
    if "drive" in m:
        follower.hear(m["drive"], now)


link = Link(a.port, hear)
pics = []
for m in meta:
    b = io.BytesIO()
    if m["depth"]:
        Image.fromarray(np.asarray(Image.open("%s/%03d-depth.png" % (a.rec, m["n"])))[::2, ::2]).save(b, "PNG", compress_level=1)
    pics.append((squeeze(open("%s/%03d-color.jpg" % (a.rec, m["n"]), "rb").read(), QUALITY), b.getvalue()))
print("Waiting for live.py...", flush=True)
while not link.connected:
    time.sleep(0.1)
time.sleep(a.hold)
t0 = time.monotonic() + 0.1
sent0, link.trips, target.ages = link.sent, [], []
for m, (jpeg, depth) in zip(meta, pics):
    time.sleep(max(0, t0 + m["t"] - time.monotonic()))
    t, h = time.monotonic(), float(np.interp(m["t"], yaw_t, yaw))
    target.moved(t, [0.0, 0.0, h])
    wish = follower.step(t, target.now(t), (0.0, 0.0, h))
    extra = {"drives": True, "doing": follower.doing, "held": follower.held}     # nothing moves: there is no robot
    link.offer(lambda m=m, t=t, h=h, jpeg=jpeg, depth=depth, extra=extra: (dict(extra, t=t, n=m["n"], pose=[0.0, 0.0, h], scan=m["lidar"]), jpeg, depth))
time.sleep(0.5)
print("sent %d of %d pictures, there and back %s, picture to target %s (median/95%%/worst)"
      % (link.sent - sent0, len(meta), spread(link.trips), spread(target.ages)))
