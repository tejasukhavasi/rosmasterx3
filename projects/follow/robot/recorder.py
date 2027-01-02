#!/usr/bin/env python3
# coding=utf-8
"""
Keeps everything about a drive, on the robot: what it saw, what it was asked, what was let through, what it did.
Used by hub.py. Nothing here can hold up the driving: a thread of its own writes, and if the disk can't keep up,
pictures are left out and counted, never waited for. Read it on the Mac with tools/playback.py.

One folder per recording:
    session.json   what it is: which set, the task in words, the driver, the robot's measures, how it ended
    log.jsonl      one line per thing that happened, {"k": kind, "t": seconds, ...}, in the order it came in
        color, depth   {"at", "n"}: where the picture is in color.bin / depth.bin, and how many bytes
        robot          everything safety.py says, 40 times a second: position, speeds, gyro, wheels, what was wanted
                       and what was done; 10 times a second with the lidar scan
        mac            everything the Mac said: target, GO, settings
        halt           GO ended by the robot itself, and why
        pad            what the Xbox controller said, at every step
        left_out       how many pictures could not be kept so far, whenever that changes
        wish, mark     what follow.py asked for; a remark by the driver
    start.npz      the planner's map and the follower's settings when it began, to play it through the same code again
    color.bin      the camera's own JPEGs, one after the other, untouched
    depth.bin      full depth pictures as PNG, 16 bit, millimetres
All times are time.monotonic() on the robot, the clock every program here uses. A picture's time is when it arrived.
A recording that ends abruptly is good up to its last second.
"""
import collections
import glob
import json
import os
import threading
import time

import cv2 as cv
import numpy as np

LEAVE = 700e6               # bytes that must stay free: the robot's memory is also its disk here
QUEUE = 60e6                # bytes waiting to be written before pictures are left out
SYNC_S = 2.0
FORMAT = 1


def free(path):
    s = os.statvfs(path)
    return s.f_bavail * s.f_frsize


def place():
    """Where recordings go: a USB drive if one is plugged in, else memory. Never the SD card."""
    for d in sorted(glob.glob("/media/*/*")):
        if os.path.ismount(d) and os.access(d, os.W_OK) and free(d) > 2 * LEAVE:
            return os.path.join(d, "drives")
    return "/dev/shm/drives"


class Recorder(object):
    def __init__(self, top=None):
        self.top, self.lock = top, threading.Condition()
        self.todo, self.waiting = collections.deque(), 0
        self.folder, self.thread, self.ending = None, None, None
        self.left_out = self.bytes = 0
        self.t0, self.trouble, self.about = 0.0, "", {}

    @property
    def on(self):
        return self.folder is not None and self.ending is None

    @property
    def busy(self):
        """The last one is still being written out."""
        return self.ending is not None

    def start(self, about, state=None):
        """about: what goes into session.json. state: {name: array} for start.npz. Returns whether it is recording."""
        if self.folder is not None:
            return self.on
        try:
            top = self.top or place()
            os.makedirs(top, exist_ok=True)
            if free(top) < 1.3 * LEAVE:
                raise OSError("no room left in %s: fetch the recordings first" % top)
            name = time.strftime("%Y%m%d-%H%M%S")
            while os.path.exists(os.path.join(top, name)):
                name += "b"
            folder = os.path.join(top, name)
            os.makedirs(folder)
            about = dict(about, format=FORMAT, name=name, t0=time.monotonic(), clock=time.strftime("%Y-%m-%d %H:%M:%S"), ended=None)
            with open(os.path.join(folder, "session.json"), "w") as f:
                json.dump(about, f, indent=1)
            files = {k: open(os.path.join(folder, n), "wb") for k, n in (("log", "log.jsonl"), ("color", "color.bin"), ("depth", "depth.bin"))}
        except OSError as e:
            self.trouble = str(e)
            return False
        with self.lock:
            self.todo.clear()
            self.waiting = self.left_out = self.bytes = 0
            self.folder, self.ending, self.t0, self.trouble, self.about = folder, None, about["t0"], "", about
        self.thread = threading.Thread(target=self._write, args=(folder, files, about), daemon=True)
        self.thread.start()
        if state:
            self.add("state", about["t0"], {k: np.array(v) for k, v in state.items()})
        return True

    def tell(self, more):
        """Something about this drive that wasn't known when it began."""
        with self.lock:
            if self.on:
                self.about.update(more)

    def stop(self, why="", wait=8.0):
        with self.lock:
            if self.folder is None:
                return
            self.ending = self.ending or why or "stopped"
            self.lock.notify_all()
        self.thread.join(wait)

    def add(self, kind, t, what):
        """what: a dict for the log, or for color the JPEG, for depth the picture as an array."""
        size = len(what) if kind == "color" else what.nbytes if kind == "depth" else 0
        with self.lock:
            if self.folder is None or self.ending:
                return
            if size and self.waiting + size > QUEUE:
                self.left_out += 1
                return
            self.waiting += size
            self.todo.append((kind, t, what, size))
            self.lock.notify_all()

    def status(self):
        """For the page."""
        return {"on": self.on, "s": round(time.monotonic() - self.t0, 1) if self.on else 0, "MB": round(self.bytes / 1e6, 1),
                "left_out": self.left_out, "trouble": self.trouble}

    def _write(self, folder, files, about):
        at, n, synced, told = {"color": 0, "depth": 0}, collections.Counter(), time.monotonic(), 0
        try:
            while True:
                with self.lock:
                    while not self.todo and not self.ending:
                        self.lock.wait(0.5)
                    if not self.todo:
                        break
                    kind, t, what, size = self.todo.popleft()
                if kind == "state":
                    np.savez_compressed(os.path.join(folder, "start.npz"), **what)
                    continue
                if size:
                    data = what if kind == "color" else cv.imencode(".png", what, [cv.IMWRITE_PNG_COMPRESSION, 1, cv.IMWRITE_PNG_STRATEGY, 3])[1].tobytes()
                    files[kind].write(data)
                    what = {"at": at[kind], "n": len(data)}
                    at[kind] += len(data)
                line = (json.dumps(dict(what, k=kind, t=round(t, 4)), default=float) + "\n").encode()
                files["log"].write(line)
                if self.left_out != told:
                    told = self.left_out
                    files["log"].write((json.dumps({"k": "left_out", "t": round(t, 4), "total": told}) + "\n").encode())
                n[kind] += 1
                with self.lock:
                    self.waiting -= size
                    self.bytes += len(line) + (what["n"] if size else 0)
                now = time.monotonic()
                if now - synced > SYNC_S:
                    synced = now
                    for k in ("color", "depth", "log"):         # the log last: it never points at a picture that isn't there
                        files[k].flush()
                        os.fsync(files[k].fileno())
                    if free(folder) < LEAVE:
                        raise OSError("the disk is full")
        except (OSError, ValueError, TypeError) as e:
            self.trouble = "recording ended: %s" % e
            with self.lock:
                self.ending = self.trouble
        try:
            for k in ("color", "depth", "log"):
                files[k].close()
            about.update(ended=self.ending, seconds=round(time.monotonic() - about["t0"], 2), count=dict(n), left_out=self.left_out)
            with open(os.path.join(folder, "session.new"), "w") as f:
                json.dump(about, f, indent=1)
            os.replace(os.path.join(folder, "session.new"), os.path.join(folder, "session.json"))
        except OSError as e:
            self.trouble = "recording ended: %s" % e
        with self.lock:
            self.folder = self.ending = None
            self.todo.clear()
