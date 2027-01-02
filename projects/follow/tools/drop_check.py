#!/usr/bin/env python3
"""BUGS.md S1, runs on the Mac: can the depth camera see that the floor ends? Reads saved depth pictures.

    .venv/bin/python projects/follow/tools/drop_check.py [folder ...]     # all in pi_reports/ unless given

A line of sight that should have met the floor within 1.6 m but carried on well below it: no floor there.
It only works when something beyond the edge gives a reading. No reading at all looks the same as the wooden
floor, which gives none either, so "no drop seen" never means "there is floor".
"""
import glob
import os
import sys

import cv2 as cv
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot"))
from obstacles import DROP_POINTS as POINTS, depth_drops as drops          # noqa: E402

LANE = 0.18                     # m to each side of the robot's middle


def main():
    top = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "pi_reports")
    for d in sys.argv[1:] or sorted(glob.glob(top + "/rec-*") + glob.glob(top + "/lost/*")):
        edges = []
        files = sorted(glob.glob(d + "/*depth.png"))[::3]
        for f in files:
            p = drops(cv.imread(f, cv.IMREAD_UNCHANGED))
            p = p[np.abs(p[:, 1]) < LANE]
            edges.append(float(np.percentile(p[:, 0], 10)) if len(p) >= POINTS else None)
        if files:
            hit = [e for e in edges if e is not None]
            print("%-22s %4d pictures, drop ahead in %3.0f%%%s" % (os.path.basename(d.rstrip("/")), len(files), 100.0 * len(hit) / len(files),
                  ", nearest edge %.2f m" % np.median(hit) if hit else ""))


if __name__ == "__main__":
    main()
