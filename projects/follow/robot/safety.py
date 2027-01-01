#!/usr/bin/env python3
# coding=utf-8
"""
Runs ON THE ROBOT. The only program that may drive in v0. It owns the motor board and the
lidar; everybody else asks.

    python3 safety.py --no-drive     # everything except moving: says what it would do
    python3 safety.py                # may drive, but only when asked to and only when safe

Two processes, so that no single fault leaves the wheels turning (the motor board keeps
carrying out its last order for ever):
- The driver, 40 times a second: reads the lidar, gyro and wheels, takes in what the depth
  camera saw (from hub.py), and lets an order through only as fast as obstacles.py says.
- The watchdog: has its own line to the motor board. If the driver crashes or says nothing for
  0.25 s, it ends the driver and stops the wheels. If the watchdog dies, the driver stops.

Other programs on the robot talk to it in small messages (UDP, this machine only):
- to port 6510: {"vx": m/s, "vz": rad/s}  what they want. Repeat it at least 4 times a second;
  0.3 s without one and the robot stands still.
  Or a depth message, see pack_depth().
- from it to ports 6511 and 6512: {"t", "pose", "speed", "turn", "want", "did", "note", ...} 40 times a
  second, with a fresh "scan" 10 times a second.
All times are time.monotonic(), the same clock for every program on the robot.
"""
import argparse
import json
import mmap
import os
import signal
import socket
import struct
import sys
import time

import numpy as np

import obstacles

ORDERS = ("127.0.0.1", 6510)
NEWS = (("127.0.0.1", 6511), ("127.0.0.1", 6512))        # hub.py, and whoever is asking
RATE = 40.0
SILENT_S = 0.25                 # the watchdog's patience
BOARD, LIDAR = "/dev/myserial", "/dev/rplidar"
STOP_ORDER = bytes([0xFF, 0xFC, 0x0A, 0x12, 0x01, 0, 0, 0, 0, 0, 0, (0x0A + 0x12 + 0x01 + 0xFF + 0xFC + 5) & 0xFF])


# ---- messages ----
def pack_depth(t, blind, cells):
    """cells from obstacles.depth_cells(), seen at time t (monotonic)."""
    return b"D" + struct.pack("<dB", t, bool(blind)) + np.asarray(cells[:5000], np.float32).tobytes()


def unpack_depth(msg):
    t, blind = struct.unpack("<dB", msg[1:10])
    return t, bool(blind), np.frombuffer(msg[10:], np.float32).reshape(-1, 3)


class Asker(object):
    """What another program uses to ask for movement."""

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def drive(self, vx, vz):
        self._send(json.dumps({"vx": vx, "vz": vz}).encode())

    def depth(self, t, blind, cells):
        self._send(pack_depth(t, blind, cells))

    def _send(self, data):
        try:
            self.sock.sendto(data, ORDERS)
        except OSError:             # safety.py isn't running: nothing will move anyway
            pass


# ---- the driver ----
class Board(object):
    """The motor board through Yahboom's library. With drive=False every order becomes a stop."""

    def __init__(self, drive):
        from Rosmaster_Lib import Rosmaster
        self.may_drive = drive
        self.bot = Rosmaster(com=BOARD)
        self.bot.create_receive_threading()
        self.bot.set_auto_report_state(True, False)

    def send(self, vx, vz):
        if not self.may_drive:
            vx = vz = 0
        self.bot.set_car_motion(vx, 0, vz)

    def read(self):
        """(forward, sideways, turning by the gyro, raw numbers that change whenever it reports)

        This gyro counts right turns as positive (checked against the lidar, 2026-12-31); we count left."""
        g, m = self.bot.get_gyroscope_data(), self.bot.get_motion_data()
        return m[0], m[1], -g[2], g + m + self.bot.get_accelerometer_data()

    def volts(self):
        return self.bot.get_battery_voltage()


class Driver(object):
    def __init__(self, board, lidar, clock=time.monotonic):
        self.board, self.lidar, self.clock = board, lidar, clock
        self.map = obstacles.ObstacleMap()
        self.gate = obstacles.Gate(self.map)
        self.did, self.sent_t = (0.0, 0.0), -1e9
        self.raw, self.bias, self.still_t = None, 0.0, None
        self.last_t = clock()
        self.speed = self.turn = 0.0
        self.note = ""

    def hear(self, msg):
        """One message from another program. Anything malformed counts as an order to stop."""
        now = self.clock()
        try:
            if msg[:1] == b"D":
                t, blind, cells = unpack_depth(msg)
                if now - 1.0 < t <= now + 0.01 and t > self.gate.depth_t and np.isfinite(cells).all():
                    self.map.add_depth(cells, t)
                    self.gate.depth_t, self.gate.depth_blind = t, blind
                return
            o = json.loads(msg.decode())
            self.gate.ask(o["vx"], o["vz"], now)
        except Exception:
            self.gate.ask(0.0, 0.0, now)

    def step(self):
        """Look, decide, drive. Returns what happened, for the other programs."""
        now = self.clock()
        dt, self.last_t = min(0.1, max(0.0, now - self.last_t)), now
        vx, vy, gz, raw = self.board.read()
        if raw != self.raw:
            self.raw, self.gate.board_t = raw, now
        # The gyro never reads exactly zero; learn how far off it is while standing still.
        if self.did == (0.0, 0.0) and vx == 0 and vy == 0 and abs(gz - self.bias) < 0.05:
            self.still_t = self.still_t or now
            if now - self.still_t > 1.0:
                self.bias += 0.01 * (gz - self.bias)
        else:
            self.still_t = None
        self.speed, self.turn = vx, gz - self.bias
        self.map.moved(now, vx, vy, self.turn, dt)
        with self.lidar.lock:
            dist, stamp, run = list(self.lidar.dist), list(self.lidar.stamp), self.lidar._run
        if run:
            self.gate.lidar_t = max(stamp)
            self.map.add_lidar(dist, stamp, self.lidar.front_deg)
        else:
            self.gate.lidar_t = -1e9
        vx, vz, self.note = self.gate.decide(now)
        order = (round(vx, 3), round(vz, 3))
        # Repeat unchanged orders ten times a second; it costs little and covers a lost one.
        if order != self.did or now - self.sent_t > 0.1:
            self.board.send(*order)
            self.sent_t = now
        self.did = order
        self.dist, self.stamp = dist, stamp
        return {"t": round(now, 4), "pose": [round(v, 4) for v in (self.map.x, self.map.y, self.map.a)],
                "speed": round(self.speed, 3), "turn": round(self.turn, 4), "want": self.gate.wish,
                "did": order, "note": self.note, "drives": self.board.may_drive,
                "lidar_age": round(min(9.0, now - self.gate.lidar_t), 3), "depth_age": round(min(9.0, now - self.gate.depth_t), 3),
                "board_age": round(min(9.0, now - self.gate.board_t), 3)}

    def scan(self):
        """Fresh lidar echoes as {degree: metres}."""
        return {k: round(d, 3) for k, (d, t) in enumerate(zip(self.dist, self.stamp)) if d >= 0.15 and self.last_t - t < 0.4}


def run_driver(args, beat, parent):
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: stop.append(1))
    from lidar import Lidar
    board = Board(not args.no_drive)
    board.send(0, 0)
    lidar = Lidar(LIDAR, front_deg=0.0, clock=time.monotonic)
    try:
        lidar.start()
    except Exception as e:
        print("[safety] no lidar (%s). I won't drive without it: check its USB cable, then start me again" % e, flush=True)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(ORDERS)
    d = Driver(board, lidar)
    print("[safety] ready, %s" % ("NOT allowed to move the wheels" if args.no_drive else "may drive"), flush=True)
    due, n, shown = time.monotonic(), 0, None
    try:
        while not stop:
            beat[:8] = struct.pack("<d", time.monotonic())
            if os.getppid() != parent:
                print("[safety] the watchdog is gone, so I'm stopping", flush=True)
                break
            # Take in messages until it is time for the next step.
            due = max(due + 1.0 / RATE, time.monotonic() - 0.05)
            while True:
                left = due - time.monotonic()
                sock.settimeout(max(0.0005, left))
                try:
                    d.hear(sock.recv(65535))
                except (socket.timeout, BlockingIOError):
                    pass
                if left <= 0:
                    break
            news = d.step()
            n += 1
            if n % 4 == 0:
                news["scan"] = d.scan()
            if n % 40 == 0:
                news["volts"] = board.volts()
            for who in NEWS:
                try:
                    sock.sendto(json.dumps(news).encode(), who)
                except OSError:
                    pass
            if d.note != shown and not (d.note == "no orders" and shown is None):
                shown = d.note
                print("[safety] %s" % (shown or "clear"), flush=True)
    finally:
        for _ in range(3):
            board.send(0, 0)
        beat[8:9] = b"\x01"                 # finished properly
        os._exit(0)                         # closing the lidar can take 5 s; the wheels are already stopped


# ---- the watchdog ----
def watch(child, beat, line):
    """Returns why it ended. Runs until the driver ends or goes silent."""
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda num, _: os.kill(child, num))
    born = time.monotonic()
    while True:
        time.sleep(0.02)
        pid, _ = os.waitpid(child, os.WNOHANG)
        last = struct.unpack("<d", beat[:8])[0]
        if beat[8:9] == b"\x01":           # finished properly; closing the lidar may keep it a few seconds
            why = ""
            break
        if pid:
            why = "the driver crashed"
            break
        quiet = time.monotonic() - (last or born + 15.0)    # up to 15 s to start
        if quiet > SILENT_S:
            os.kill(child, signal.SIGKILL)
            why = "the driver said nothing for %.2f s" % SILENT_S
            break
    for _ in range(5):                      # an order may have been cut off half way; repeat
        line.write(STOP_ORDER)
        time.sleep(0.01)
    return why


def main():
    ap = argparse.ArgumentParser(description="The follow bot's safety program")
    ap.add_argument("--no-drive", action="store_true", help="never move the wheels, only say what it would do")
    args = ap.parse_args()
    import serial
    line = serial.Serial(BOARD, 115200, write_timeout=0.2)
    beat = mmap.mmap(-1, 16)
    parent = os.getpid()
    child = os.fork()
    if child == 0:
        try:
            run_driver(args, beat, parent)
        except BaseException:
            import traceback
            traceback.print_exc()
            os._exit(1)
    why = watch(child, beat, line)
    print("[safety] wheels stopped%s" % (": " + why if why else ""), flush=True)
    sys.exit(1 if why else 0)


if __name__ == "__main__":
    main()
