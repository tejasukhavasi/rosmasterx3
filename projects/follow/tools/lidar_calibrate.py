#!/usr/bin/env python3
# coding=utf-8
"""
Find which lidar angle points straight ahead of the robot.

The robot scans, drives forward about 12 cm, scans again and drives back.
Sliding the second scan until it lies on the walls of the first shows how the
lidar moved, and so which of its angles is "forward". This allows for walls
standing at any angle and for the robot turning a little as it drives.

Needs about 50 cm of clear floor in front of the robot. Run from the folder
that holds lidar.py:

    python3 lidar_calibrate.py
"""
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.getcwd())

SPEED = 0.10        # m/s
DRIVE_S = 1.2       # seconds forward (about 12 cm), then the same back
MIN_CLEAR = 0.35    # m. Refuse to move if anything is closer than this, in any direction


def fit_front(before, after):
    """before/after: {lidar_deg: metres}. Returns (front_deg, moved_m, used, rms_m, plus_minus_deg)
    or None. plus_minus_deg: how far off front_deg could plausibly be (two standard errors).

    Each point of the second scan is matched to the nearest stretch of wall in the
    first (neighbouring echoes joined by a line), then the shift and small turn that
    best put the points on those walls are solved for, and matched again.
    """
    def xy(scan):
        k = np.array(sorted(scan))
        d, a = np.array([scan[i] for i in k]), np.radians(-k)          # lidar degrees run clockwise
        near = d < 6.0
        return np.c_[d * np.cos(a), d * np.sin(a)][near]

    p, q = xy(before), xy(after)
    if len(p) < 20 or len(q) < 20:
        return None
    start, along = p, np.roll(p, -1, axis=0) - p
    size = np.hypot(along[:, 0], along[:, 1])
    wall = (size > 0.005) & (size < 0.05 + 0.06 * np.hypot(p[:, 0], p[:, 1]))      # not across gaps
    start, along, size = start[wall], along[wall], size[wall]
    if len(start) < 20:
        return None
    normal = np.c_[-along[:, 1], along[:, 0]] / size[:, None]

    shift, turn = np.zeros(2), 0.0
    for step in range(40):
        c, s = math.cos(turn), math.sin(turn)
        moved = q @ np.array([[c, s], [-s, c]]) + shift
        gap = moved[:, None] - start[None]
        t = np.clip((gap * along).sum(2) / size ** 2, 0, 1)
        dist = np.linalg.norm(gap - t[..., None] * along, axis=2)
        hit = dist.argmin(1)
        off = ((moved - start[hit]) * normal[hit]).sum(1)
        limit = 0.30 if step < 8 else 0.12 if step < 16 else 0.05                  # drop what doesn't match
        use = dist.min(1) < limit
        if use.sum() < 20:
            return None
        n, m = normal[hit][use], moved[use]
        lever = m[:, 0] * n[:, 1] - m[:, 1] * n[:, 0]
        A = np.c_[n, lever]
        weight = 1.0 / np.maximum(0.01, np.abs(off[use]))                          # a few bad points don't rule
        AtA = A.T @ (A * weight[:, None])
        if np.linalg.cond(AtA) > 1e6:
            return None
        fix = -np.linalg.solve(AtA, A.T @ (off[use] * weight))
        # the turn is about the lidar's first position
        c, s = math.cos(fix[2]), math.sin(fix[2])
        shift = np.array([c * shift[0] - s * shift[1], s * shift[0] + c * shift[1]]) + fix[:2]
        turn += fix[2]
    dist_m = float(np.hypot(*shift))
    if dist_m < 1e-3:
        return None
    rms = float(np.sqrt(np.mean(off[use] ** 2)))
    sideways = np.array([-shift[1], shift[0], 0.0]) / dist_m
    # neighbouring echoes share their errors, so count only every third as independent
    spread = math.sqrt(float(sideways @ np.linalg.inv(A.T @ A) @ sideways) * 3.0) * rms
    return (math.degrees(-math.atan2(shift[1], shift[0])) % 360.0, dist_m, int(use.sum()), rms,
            2.0 * math.degrees(math.atan2(spread, dist_m)))


def steady_scan(lidar, seconds=1.5):
    time.sleep(seconds)
    return lidar.raw()


def main():
    from lidar import Lidar
    from Rosmaster_Lib import Rosmaster

    lidar = Lidar(sys.argv[1] if len(sys.argv) > 1 else "/dev/rplidar").start()
    bot = Rosmaster()
    try:
        before = steady_scan(lidar)
        if len(before) < 60:
            print("RESULT: failed, only %d directions returned an echo" % len(before))
            return
        k, d = min(before.items(), key=lambda kv: kv[1])
        if d < MIN_CLEAR:
            print("RESULT: not moving, something is %.2f m away at lidar angle %d. "
                  "Give the robot 50 cm of space all round and try again." % (d, k))
            return
        print("driving forward %.0f cm..." % (SPEED * DRIVE_S * 100), flush=True)
        t0 = time.time()
        while time.time() - t0 < DRIVE_S:
            bot.set_car_motion(SPEED, 0, 0)
            time.sleep(0.05)
        bot.set_car_motion(0, 0, 0)
        after = steady_scan(lidar)
        print("driving back...", flush=True)
        t0 = time.time()
        while time.time() - t0 < DRIVE_S:
            bot.set_car_motion(-SPEED, 0, 0)
            time.sleep(0.05)
        bot.set_car_motion(0, 0, 0)

        fit = fit_front(before, after)
        if fit is None:
            print("RESULT: failed, too few matching directions between the two scans")
        else:
            front, moved, used, rms, give = fit
            ok = 0.04 <= moved <= 0.30 and rms < 0.035 and give <= 8
            print("RESULT: front_deg=%.0f give or take %.0f, moved=%.2f m (expected ~%.2f) points=%d fit_error=%.3f m %s"
                  % (front, give, moved, SPEED * DRIVE_S, used, rms, "OK" if ok else "DOUBTFUL"))
        print("before (deg:cm):", " ".join("%d:%d" % (a, before[a] * 100) for a in sorted(before)))
        print("after  (deg:cm):", " ".join("%d:%d" % (a, after[a] * 100) for a in sorted(after)))
    finally:
        bot.set_car_motion(0, 0, 0)
        lidar.stop()


if __name__ == "__main__":
    main()
