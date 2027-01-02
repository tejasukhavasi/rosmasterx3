#!/usr/bin/env python3
"""BUGS.md F1, runs on the Mac: a foot is seen 2 m ahead and then goes away. Does the robot still stop for it?

    .venv/bin/python projects/follow/tools/ghost_check.py
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot"))
import obstacles as O

DT = 1 / 30.0
FOOT = np.array([[2.0, y, 0.0] for y in (-0.04, 0.0, 0.04)], np.float32)      # low, 2 m ahead


def run(stays):
    """Drive at it at 0.5 m/s for 20 s, the camera looking at the spot all the way. Returns where the robot ended up."""
    m, t = O.ObstacleMap(), 0.0
    for k in range(600):
        t += DT
        v = O.safe_speed(m.around(t), 0.5, 0.0)[0]
        m.moved(t, v, 0.0, 0.0, DT)
        seen = (stays or k < 3) and 2.0 - m.x > O.CAM_NEAR
        m.add_depth(FOOT - [m.x, 0, 0] if seen else FOOT[:0], t)
    return m.x


gone, there = run(False), run(True)
print("foot gone after 0.1 s: drove %.2f m  %s" % (gone, "ok" if gone > 3 else "BAD: stopped for something that isn't there"))
print("foot still there:      drove %.2f m  %s" % (there, "ok" if there < 2.0 - O.NOSE else "BAD: drove into it"))
