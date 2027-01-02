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
- to port 6510: {"vx": m/s, "vz": rad/s, "vy": m/s to the left}  what they want. Repeat it at least 4 times a second;
  0.3 s without one and the robot stands still.
  Or a depth message, see pack_depth(). Or {"beep": milliseconds}: it owns the buzzer too, and that is no order to move.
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
NEAR_MOST = 500                     # points to show per message, nearest first: one too big for the network would be lost whole
RATE = 40.0
SILENT_S = 0.25                 # the watchdog's patience
BOARD, LIDAR = "/dev/myserial", "/dev/rplidar"
# Chosen on the safe side, not measured yet (BUGS.md S3). Three cells in a row: 12.6 V is full.
START_V, STOP_V = 10.8, 10.2    # V: won't set off below the first, stops when it falls below the second on the way
REST_S = 10.0                   # s without driving before START_V counts again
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

    def drive(self, vx, vz, vy=0.0):
        self._send(json.dumps({"vx": vx, "vz": vz, "vy": vy}).encode())

    def beep(self, ms):
        self._send(json.dumps({"beep": ms}).encode())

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

    def send(self, vx, vz, vy=0.0):
        if not self.may_drive:
            vx = vz = vy = 0
        self.bot.set_car_motion(vx, vy, vz)

    def read(self):
        """(forward, sideways, turning by the gyro, raw numbers that change whenever it reports)

        This gyro counts right turns as positive (checked against the lidar, 2026-12-31); we count left."""
        g, m = self.bot.get_gyroscope_data(), self.bot.get_motion_data()
        self.wheels = [int(v) for v in self.bot.get_motor_encoder()] + [round(m[2], 3)]
        return m[0], m[1], -g[2], g + m + self.bot.get_accelerometer_data()

    def beep(self, ms):
        self.bot.set_beep(ms)

    def volts(self):
        return self.bot.get_battery_voltage()


class Battery(object):
    """Is there enough in it? One low reading, when the motors pull hard, doesn't count."""

    def __init__(self):
        self.seen, self.fit, self.moved_t = [], False, -1e9

    def read(self, volts, now, moving):
        """Call about twice a second. Returns why it won't do, or ""."""
        self.moved_t = now if moving else self.moved_t
        if not (isinstance(volts, (int, float)) and 5.0 < volts < 20.0):
            volts = 0.0                                 # no reading is as bad as an empty battery
        self.seen = self.seen[-4:] + [volts]
        v = sorted(self.seen)[len(self.seen) // 2]
        if len(self.seen) < 3:
            return "the battery hasn't been read yet"
        if self.fit:
            self.fit = v >= (STOP_V if now - self.moved_t < REST_S else START_V)
        else:
            self.fit = v >= START_V
        if self.fit:
            return ""
        return "battery at %.1f V, needs %.1f V: charge it" % (v, START_V) if v else "can't read the battery"


def card_trouble():
    """Has the system found damage on the disk it runs from? Returns what, or ""."""
    try:
        d = os.stat("/").st_dev
        name = os.path.basename(os.path.realpath("/sys/dev/block/%d:%d" % (os.major(d), os.minor(d))))
        with open("/sys/fs/ext4/%s/errors_count" % name) as f:
            n = int(f.read())
    except (OSError, ValueError):
        return "can't tell whether the SD card is sound"
    return "the SD card is damaged (%d errors)" % n if n else ""


class Driver(object):
    def __init__(self, board, lidar, clock=time.monotonic):
        self.board, self.lidar, self.clock = board, lidar, clock
        self.map = obstacles.ObstacleMap()
        self.gate = obstacles.Gate(self.map)
        self.did = self.sent = (0.0, 0.0, 0.0)           # what was decided, and the order that gets there sooner
        self.sent_t, self.pushing = -1e9, True
        self.raw, self.bias, self.still_t = None, 0.0, None
        self.last_t = clock()
        self.speed = self.side = self.turn = 0.0
        self.note = ""
        self.battery, self.battery_t, self.volts = Battery(), -1e9, 0.0
        self.gate.flat = "the battery hasn't been read yet"
        self.card, self.card_t = "", -1e9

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
            if "beep" in o:
                self.board.beep(10 * max(1, min(50, int(o["beep"]) // 10)))       # the board counts in tens; 0 and 1 mean something else
                return
            self.gate.ask(o["vx"], o["vz"], now, o.get("vy", 0.0))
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
        if self.did == (0.0, 0.0, 0.0) and vx == 0 and vy == 0 and abs(gz - self.bias) < 0.05:
            self.still_t = self.still_t or now
            if now - self.still_t > 1.0:
                self.bias += 0.01 * (gz - self.bias)
        else:
            self.still_t = None
        self.speed, self.side, self.turn = vx, vy, gz - self.bias
        self.map.moved(now, vx, vy, self.turn, dt)
        with self.lidar.lock:
            dist, stamp, run = list(self.lidar.dist), list(self.lidar.stamp), self.lidar._run
        if run:
            self.gate.lidar_t = max(stamp)
            self.map.add_lidar(dist, stamp, self.lidar.front_deg)
        else:
            self.gate.lidar_t = -1e9
        if now - self.battery_t > 0.5:
            self.battery_t, self.volts = now, self.board.volts()
            self.gate.flat = self.battery.read(self.volts, now, any(self.did))
        vx, vz, vy, self.note = self.gate.decide(now)
        want = (round(vx, 3), round(vz, 3), round(vy, 3))
        order = (round(obstacles.push(vx, self.speed, obstacles.PUSH_DRIVE, obstacles.PUSH_DRIVE_MOST), 3),
                 round(obstacles.hold(vz, self.turn, vy), 3),
                 round(obstacles.push(vy, self.side, obstacles.PUSH_DRIVE, obstacles.PUSH_DRIVE_MOST), 3)) if self.pushing else want
        # Repeat unchanged orders ten times a second; it costs little and covers a lost one.
        if order != self.sent or now - self.sent_t > 0.1:
            self.board.send(*order)
            self.sent_t = now
        self.sent, self.did = order, want
        self.dist, self.stamp = dist, stamp
        return {"t": round(now, 4), "pose": [round(v, 4) for v in (self.map.x, self.map.y, self.map.a)],
                "speed": round(self.speed, 3), "side": round(self.side, 3), "turn": round(self.turn, 4), "want": self.gate.wish,
                "did": want, "sent": order, "note": self.note, "drives": self.board.may_drive,
                "raw": raw,                                         # gyro (right positive), speeds and accelerometer as the board gives them
                "wheels": getattr(self.board, "wheels", None),      # four wheel counters, and the turning they add up to (rad/s)
                "lidar_age": round(min(9.0, now - self.gate.lidar_t), 3), "depth_age": round(min(9.0, now - self.gate.depth_t), 3),
                "board_age": round(min(9.0, now - self.gate.board_t), 3)}

    def missing(self):
        """Everything that has to be put right before GO, in words."""
        now = self.clock()
        if now - self.card_t > 30:
            self.card, self.card_t = card_trouble(), now
        return self.gate.missing(now) + ([self.card] if self.card else [])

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
    d.pushing = not args.no_push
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
                news["scan"], news["missing"] = d.scan(), d.missing()
                p, kind, age = d.map.known(time.monotonic(), 3.0)
                k = np.argsort(np.hypot(p[:, 0], p[:, 1]))[:NEAR_MOST]
                p, kind, age = p[k], kind[k], age[k]
                news["near"] = [[round(x, 2), round(y, 2), k, round(a, 1)] for (x, y), k, a in zip(p.tolist(), kind.tolist(), age.tolist())]
                news["cause"] = d.gate.culprit(time.monotonic()) if d.note else None
                news["echo"] = np.round(d.gate.map.echoes(time.monotonic()), 2).tolist()
            if n % 40 == 0:
                news["volts"] = d.volts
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
    ap.add_argument("--no-push", action="store_true", help="send the plain orders, without making up for the slow motor board")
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
