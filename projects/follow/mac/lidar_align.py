#!/usr/bin/env python3
"""Which lidar degree points straight ahead? Found by comparing the lidar with the
depth camera, so it still holds after the lidar has been knocked or refitted.

    .venv/bin/python projects/follow/mac/lidar_align.py pi_reports/rec-130221
"""
import json
import math
import sys

import numpy as np

FOCAL_PX, CENTRE_X, CENTRE_Y = 600.0, 320.0, 240.0


def lidar_front(pairs):
    """pairs: [(depth picture in mm, {lidar degree: metres})], 20 or more, of different views
    or with people moving. Returns (degree, share of points that agree, share at the next
    best direction at least 6 degrees away). Trust it when the first share is clearly higher."""
    points = []                                             # (picture, lidar degree, metres)
    for i, (_, scan) in enumerate(pairs):
        points += [(i, float(k), d) for k, d in scan.items() if 0.6 < d < 4.0]
    p = np.array(points)
    depth = np.stack([d for d, _ in pairs]).astype(np.float32) / 1000.0
    share = {}
    for front in range(360):
        a = np.radians((front - p[:, 1] + 180) % 360 - 180)
        q = p[np.abs(a) < 0.45]
        a = a[np.abs(a) < 0.45]
        x = q[:, 2] * np.cos(a)
        u = (CENTRE_X - FOCAL_PX * np.tan(a)).astype(int)
        v = (CENTRE_Y + FOCAL_PX * 0.07 / x).astype(int)    # the lidar's slice is a little below the camera
        ok = (u >= 0) & (u < 640) & (v < 480)
        seen = depth[q[ok, 0].astype(int), v[ok], u[ok]]
        has = seen > 0
        share[front] = float(np.mean(np.abs(seen[has] - x[ok][has]) < 0.08 * x[ok][has])) if has.sum() > 60 else 0.0
    smooth = {f: (share[(f - 1) % 360] + 2 * share[f] + share[(f + 1) % 360]) / 4 for f in share}
    best = max(smooth, key=smooth.get)
    rival = max(v for f, v in smooth.items() if abs((f - best + 180) % 360 - 180) >= 6)
    return best, smooth[best], rival


def for_recording(path, pictures=60):
    from PIL import Image
    meta = [m for m in json.load(open(path + "/meta.json")) if m["depth"] and m["lidar"]]
    meta = meta[::max(1, len(meta) // pictures)]
    return lidar_front([(np.asarray(Image.open("%s/%03d-depth.png" % (path, m["n"]))), m["lidar"]) for m in meta])


if __name__ == "__main__":
    print("straight ahead is lidar degree %d (%.0f%% of points agree, next best direction %.0f%%)" % tuple(
        v if i == 0 else 100 * v for i, v in enumerate(for_recording(sys.argv[1].rstrip("/")))))
