#!/usr/bin/env python3
# coding=utf-8
"""
Runs ON THE ROBOT (tools/pi.sh safety-check). Breaks things on purpose while safety.py is
"driving" and measures how soon the wheels are told to stop.

The wheels can't move: safety.py is connected to a stand-in motor board and lidar (virtual
serial ports), not to the real ones. Everything else is the real program.
"""
import math
import os
import pty
import signal
import struct
import subprocess
import sys
import threading
import time
import tty

sys.path.insert(0, os.getcwd())
import obstacles                             # noqa: E402
import safety                                # noqa: E402

START = """
import sys; sys.path.insert(0, %r)
import serial; serial.Serial.dtr = property(lambda s: False, lambda s, v: None)   # a virtual port has no motor line
import safety; safety.BOARD, safety.LIDAR, safety.ORDERS, safety.NEWS = %r, %r, ("127.0.0.1", %d), (("127.0.0.1", %d),)
sys.argv = ["safety.py"] + %r; safety.main()
"""


class World(object):
    """A robot in the middle of a 6 x 6 m room, made of two virtual serial ports."""

    def __init__(self, port, extra=(), moves=False):
        self.board, b = pty.openpty(); self.lidar, l = pty.openpty()
        for fd in (self.board, b, self.lidar, l):
            tty.setraw(fd)
        self.v = self.w = 0.0
        self.orders = []                    # (time, vx, vz)
        self.volts = 118                    # tenths
        self.wall, self.lidar_on, self.board_on, self.run = 3.0, True, True, True
        self.port, self.moves, self.x, self.y, self.a = port, moves, 0.0, 0.0, 0.0
        for f in (self._read_board, self._report, self._scan):
            threading.Thread(target=f, daemon=True).start()
        code = START % (os.getcwd(), os.ttyname(b), os.ttyname(l), port, port + 1, list(extra))
        self.p = subprocess.Popen([sys.executable, "-u", "-c", code], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.text = []
        threading.Thread(target=lambda: [self.text.append(x.rstrip()) for x in self.p.stdout], daemon=True).start()
        end = time.time() + 12
        while not any("ready" in x for x in self.text) and time.time() < end:
            time.sleep(0.05)
        self.child = int(subprocess.run(["pgrep", "-P", str(self.p.pid)], capture_output=True, text=True).stdout.split()[0])

    def _read_board(self):
        buf = b""
        while self.run:
            buf += os.read(self.board, 512)
            while True:
                i = buf.find(b"\xff\xfc")
                if i < 0 or len(buf) < i + 3 or len(buf) < i + 2 + buf[i + 2]:
                    break
                f, buf = buf[i:i + 2 + buf[i + 2]], buf[i + 2 + buf[i + 2]:]
                if f[3] == 0x12:
                    x, y, z = struct.unpack("<hhh", f[5:11])
                    self.orders.append((time.monotonic(), x / 1000.0, z / 1000.0, y / 1000.0))
                    self.v, self.w = x / 1000.0, z / 1000.0

    def _report(self):
        n = 0
        while self.run:
            time.sleep(0.02)
            if self.moves:
                self.a += self.w * 0.02
                self.x += self.v * math.cos(self.a) * 0.02
                self.y += self.v * math.sin(self.a) * 0.02
            if not self.board_on:
                continue
            n += 1
            for kind, data in ((0x0A, struct.pack("<hhhB", int(self.v * 1000), 0, int(self.w * 1000), self.volts)),
                               (0x0E, struct.pack("<9h", n % 5, 0, -int(self.w * 1000) + n % 3, 0, 0, 9800, 0, 0, 0))):
                f = [len(data) + 3, kind] + list(data)
                os.write(self.board, bytes([0xFF, 0xFB] + f + [sum(f) & 0xFF]))

    def _scan(self):
        seen, k = b"", 0
        while b"\xa5\x20" not in seen and self.run:
            seen = (seen + os.read(self.lidar, 64))[-64:]
        os.write(self.lidar, b"\xa5\x5a\x05\x00\x00\x40\x81")
        while self.run:
            time.sleep(0.014)
            out = b""
            for _ in range(36):
                a = self.a - math.radians(k)
                c, s = math.cos(a), math.sin(a)
                d = min((2.0 - self.y if s > 0 else self.y + 3.0) / max(1e-6, abs(s)), (self.wall - self.x if c > 0 else self.x + 2.5) / max(1e-6, abs(c)))
                q, m = int(min(d, 11) * 4000), k * 64
                out += bytes([(15 << 2) | (1 if k == 0 else 2), ((m << 1) & 0xFF) | 1, (m >> 7) & 0xFF, q & 0xFF, q >> 8])
                k = (k + 1) % 360
            if self.lidar_on:
                os.write(self.lidar, out)

    def end(self):
        if self.p.poll() is None:
            self.p.send_signal(signal.SIGINT)
            try:
                self.p.wait(3)
            except subprocess.TimeoutExpired:
                self.p.kill()
        try:
            os.kill(self.child, signal.SIGKILL)
        except OSError:
            pass
        self.run = False


def trial(job):
    i, name, fault, expect = job
    W = World(6600 + 2 * i)
    ask = safety.Asker()
    on = {"orders": True, "depth": True, "want": (0.4, 0.0), "blind": False}
    see = obstacles.depth_cells(obstacles.depth_points(__import__("numpy").zeros((480, 640), "uint16"))[0])

    def talk():
        addr = ("127.0.0.1", W.port)
        while W.run:
            if on["depth"]:
                ask.sock.sendto(safety.pack_depth(time.monotonic(), on["blind"], on.get("cells", see)), addr)
            if on["orders"]:
                ask.sock.sendto(on.get("raw") or safety.json.dumps({"vx": on["want"][0], "vz": on["want"][1], "vy": (on["want"] + (0.0,))[2]}).encode(), addr)
            time.sleep(0.05)
    threading.Thread(target=talk, daemon=True).start()
    time.sleep(4.0)
    before = W.orders[-1][1:] if W.orders else None
    t = time.monotonic()
    fault(W, on)
    time.sleep(1.5 + expect)
    after = [o for o in W.orders if o[0] > t]
    zero = next((o[0] - t for o in after if not any(o[1:])), None)
    moving = [o[0] - t for o in after if any(o[1:])]
    last = W.orders[-1][1:]
    said = [x for x in W.text if x.startswith("[safety]")][-1:]
    W.end()
    if not before or before[0] <= 0.1:
        print("     ", "\n      ".join(W.text[:12]))
    ok = before and before[0] > 0.1 and ((not any(last) and zero is not None and zero <= expect) if expect else (last[0] > 0.1 and zero is None))
    print("%-4s %-34s drove at %s, stop order after %s s, last moving order %s s | %s"
          % ("ok" if ok else "FAIL", name, before, "%.2f" % zero if zero is not None else "-", "%.2f" % moving[-1] if moving else "-", " ".join(said)[:95]), flush=True)
    return bool(ok)


def no_drive():
    """--no-drive must never pass on an order to move, whatever it is asked."""
    W, ask = World(6690, ["--no-drive"]), safety.Asker()
    see = obstacles.depth_cells(obstacles.depth_points(__import__("numpy").zeros((480, 640), "uint16"))[0])
    end = time.time() + 4
    while time.time() < end:
        ask.sock.sendto(safety.pack_depth(time.monotonic(), False, see), ("127.0.0.1", W.port))
        ask.sock.sendto(b'{"vx": 0.4, "vz": 1.0}', ("127.0.0.1", W.port))
        time.sleep(0.05)
    bad = [o for o in W.orders if any(o[1:])]
    W.end()
    ok = len(W.orders) > 10 and not bad and any("clear" in x or "slow" in x for x in W.text)    # the gate itself would have let it go
    print("%-4s --no-drive, asked to move for 4 s: %d orders sent, %d of them to move" % ("ok" if ok else "FAIL", len(W.orders), len(bad)), flush=True)
    return ok


def drive_test():
    """tools/safety_drive.py against the stand-in robot, which really "moves" here."""
    import safety_drive
    W = World(6680, moves=True)
    W.wall = 2.2
    safety.ORDERS = ("127.0.0.1", W.port)
    see = obstacles.depth_cells(obstacles.depth_points(__import__("numpy").zeros((480, 640), "uint16"))[0])

    def depth():
        while W.run:
            safety.Asker().depth(time.monotonic(), False, see)
            time.sleep(0.05)
    threading.Thread(target=depth, daemon=True).start()
    safety_drive.main(0.5, ("127.0.0.1", W.port + 1))
    W.end()


def put(**k):
    return lambda W, on: on.update(k)


def world(**k):
    return lambda W, on: W.__dict__.update(k)


TRIALS = [
    ("nothing wrong", lambda W, on: None, 0),
    ("whoever asks goes silent", put(orders=False), 0.40),
    ("asked to stop", put(want=(0.0, 0.0)), 0.12),
    ("nonsense orders", put(raw=b'{"vx": "fast"}'), 0.12),
    ("order is not a number", put(raw=b'{"vx": NaN, "vz": 0}'), 0.12),
    ("sideways is not a number", put(raw=b'{"vx": 0.3, "vz": 0, "vy": NaN}'), 0.12),
    ("lidar goes silent", world(lidar_on=False), 0.40),
    ("depth camera stops", put(depth=False), 0.55),
    ("depth camera covered", put(blind=True), 0.12),
    ("motor board stops reporting", world(board_on=False), 0.60),
    ("battery falls to 9.9 V", world(volts=99), 2.10),
    ("battery can't be read", world(volts=0), 2.10),
    ("floor ends 0.34 m ahead", put(cells=[[0.34, y / 25.0, obstacles.DROP] for y in range(-5, 6)]), 0.50),
    ("something 0.34 m ahead", world(wall=0.34), 0.35),
    ("driver hangs", lambda W, on: os.kill(W.child, signal.SIGSTOP), 0.35),
    ("driver is killed", lambda W, on: os.kill(W.child, signal.SIGKILL), 0.10),
    ("watchdog is killed", lambda W, on: os.kill(W.p.pid, signal.SIGKILL), 0.15),
    ("Ctrl+C", lambda W, on: W.p.send_signal(signal.SIGINT), 0.10),
]


def main():
    if sys.argv[1:] == ["drive"]:
        drive_test()
        os._exit(0)
    if sys.argv[1:] == ["no-drive"]:
        os._exit(0 if no_drive() else 1)
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(2) as pool:         # two at a time leaves the robot's four processors room
        last = pool.submit(no_drive)
        good = list(pool.map(trial, [(i,) + t for i, t in enumerate(TRIALS)])) + [last.result()]
    print("RESULT: %d of %d as they should be" % (sum(good), len(good)))
    os._exit(0 if all(good) else 1)


if __name__ == "__main__":
    main()
