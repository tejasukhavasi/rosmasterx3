#!/usr/bin/env python3
"""Runs ON THE ROBOT, from the folder holding orbbec_camera.py and lidar.py.

Records what the robot's sensors see for a few seconds: colour picture, depth
picture (16-bit PNG, millimetres, lined up with the colour) and a lidar scan,
several times a second, plus turning rate and wheel speeds 50 times a second
(motion.json) when the motor board is free. Used to develop and test the
following logic on real data. It never moves the wheels; push or turn the
robot by hand if the recording needs a moving camera.

    python3 record.py [seconds=12] [frames_per_second=6] [cues=10,25,35]

The robot beeps when recording starts, at each cue (seconds), and long at the end.

Files go to memory (/dev/shm), not the SD card, until tools/pi.sh fetches them.
"""
import json
import os
import shutil
import sys
import threading
import time

import cv2

sys.path.insert(0, os.getcwd())
from orbbec_camera import OrbbecCamera          # noqa: E402

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0
rate = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
cues = [float(c) for c in sys.argv[3].split(",")] if len(sys.argv) > 3 else []
OUT = "/dev/shm/rec"
shutil.rmtree(OUT, ignore_errors=True)
os.makedirs(OUT)

cam = OrbbecCamera()
if not cam.isOpened():
    print("## RESULT: camera failed:", cam.error)
    sys.exit(1)
print("## camera ok, depth %s, lined up %s" % (cam.with_depth, cam.aligned), flush=True)

lidar = None
try:
    if os.path.exists("/dev/rplidar"):
        from lidar import Lidar
        lidar = Lidar("/dev/rplidar").start()
except Exception as e:
    print("## lidar not available:", e, flush=True)

bot, motion, recording = None, [], threading.Event()
try:
    from Rosmaster_Lib import Rosmaster
    bot = Rosmaster()
    bot.create_receive_threading()
    bot.set_auto_report_state(True, False)       # only reads the sensors; no motion command is sent
except Exception as e:
    print("## motion data not available:", e, flush=True)


def beep(ms):
    if bot:
        bot.set_beep(ms)


def log_motion():
    """Same clock as the pictures: seconds since recording began."""
    while recording.is_set():
        motion.append([round(time.time() - t0, 3)] + [round(float(v), 4) for v in
                      bot.get_gyroscope_data() + bot.get_accelerometer_data() + bot.get_motion_data()])
        time.sleep(0.02)


time.sleep(1.5)                                  # exposure and depth settle
print("## RECORDING for %.0f s - go!" % secs, flush=True)
t0, n, meta = time.time(), 0, []
beep(200)
if bot:
    recording.set()
    threading.Thread(target=log_motion, daemon=True).start()
while time.time() - t0 < secs:
    if cues and time.time() - t0 > cues[0]:
        cues.pop(0)
        beep(200)
    ok, color = cam.get_frame()
    if not ok:
        continue
    depth = cam.depth()
    t = time.time() - t0
    if t < n / rate:
        continue
    cv2.imwrite("%s/%03d-color.jpg" % (OUT, n), color, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if depth is not None:
        cv2.imwrite("%s/%03d-depth.png" % (OUT, n), depth)
    meta.append({"n": n, "t": round(t, 3), "depth": depth is not None,
                 "lidar": {str(k): round(v, 3) for k, v in lidar.raw().items()} if lidar else None})
    n += 1
recording.clear()
beep(1000)
json.dump(meta, open(OUT + "/meta.json", "w"))
json.dump({"columns": ["t", "gx", "gy", "gz", "ax", "ay", "az", "vx", "vy", "vz"], "rows": motion}, open(OUT + "/motion.json", "w"))
cam.close()
if lidar:
    lidar.stop()
live = len({tuple(m[1:]) for m in motion}) > 5    # frozen numbers mean the motor board is not reporting
print("## RESULT: recorded %d frames (%d with depth, %d with lidar), %d motion readings%s"
      % (n, sum(m["depth"] for m in meta), sum(bool(m["lidar"]) for m in meta), len(motion), "" if live else " (NOT CHANGING)"))
