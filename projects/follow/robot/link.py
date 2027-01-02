#!/usr/bin/env python3
# coding=utf-8
"""
The robot's end of the live link with the Mac (mac/live.py has the other end).

It listens on this machine only. The Mac comes in through SSH (projects/follow/pi.sh live), so
the pictures are encrypted and nobody else on the Wi-Fi can watch or send a target.

Robot to Mac, one message per picture: 4 bytes length of the header, the header as JSON, the
colour picture as JPEG, the depth picture as PNG (every 2nd pixel, millimetres).
    {"seq", "t", "pose": [x, y, heading], "scan": {degree: metres}, "jpeg": bytes, "depth": bytes, ...}
Mac to robot, lines of JSON:
    {"got": seq}                    the picture arrived; no more than 2 are ever under way
    {"target": {"t", "state", "bearing", "dist"}}   where the target was in the picture taken at t
Times are the robot's own clock (time.monotonic), so the two clocks never need to agree.
"""
import json
import math
import socket
import struct
import threading
import time

PORT = 6520
UNDER_WAY = 2               # pictures sent but not yet confirmed
LOST_S = 2.0                # nothing confirmed for this long: the Mac is gone


def pack(header, jpeg, depth):
    head = json.dumps(dict(header, jpeg=len(jpeg), depth=len(depth))).encode()
    return struct.pack("<I", len(head)) + head + jpeg + depth


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Link(object):
    """Sends the newest picture whenever there is room; older ones are dropped, never queued."""

    def __init__(self, port=PORT, on_line=None):
        self.on_line = on_line or (lambda msg: None)
        self.lock = threading.Condition()
        self.conn, self.next, self.seq = None, None, 0
        self.flying = {}                    # seq -> when it was sent
        self.trips = []                     # seconds from sending to confirmation
        self.sent = self.bytes = 0
        self.door = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.door.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.door.bind(("127.0.0.1", port))
        self.door.listen(1)
        for f in (self._accept, self._send):
            threading.Thread(target=f, daemon=True).start()

    @property
    def connected(self):
        return self.conn is not None

    def offer(self, make):
        """make() -> (header, jpeg, depth png), or None to skip it; only called if this picture is really sent."""
        with self.lock:
            self.next = make
            self.lock.notify_all()

    def _accept(self):
        while True:
            conn, _ = self.door.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._drop()                    # one Mac at a time: the newest wins
            with self.lock:
                self.conn, self.flying = conn, {}
                self.lock.notify_all()
            threading.Thread(target=self._listen, args=(conn,), daemon=True).start()

    def _drop(self, conn=None):
        with self.lock:
            if self.conn is not None and conn in (None, self.conn):
                try:
                    self.conn.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                self.conn.close()
                self.conn, self.flying = None, {}

    def _listen(self, conn):
        try:
            for line in conn.makefile("r"):
                msg = json.loads(line)
                if "got" in msg:
                    with self.lock:
                        t = self.flying.pop(msg["got"], None)
                        if t:
                            self.trips.append(time.monotonic() - t)
                        self.lock.notify_all()
                else:
                    self.on_line(msg)
        except (OSError, ValueError):
            pass
        self._drop(conn)

    def _send(self):
        while True:
            with self.lock:
                while self.next is None or self.conn is None or len(self.flying) >= UNDER_WAY:
                    self.lock.wait(0.5)
                    if self.flying and time.monotonic() - min(self.flying.values()) > LOST_S:
                        break
                stuck = len(self.flying) >= UNDER_WAY
                make, conn, self.next = self.next, self.conn, None
            if stuck:
                self._drop(conn)
            if make is None or conn is None or stuck:
                continue
            made = make()
            if made is None:                # a damaged picture: wait for the next one
                continue
            header, jpeg, depth = made
            self.seq += 1
            data = pack(dict(header, seq=self.seq), jpeg, depth)
            with self.lock:
                self.flying[self.seq] = time.monotonic()
            try:
                conn.sendall(data)
                self.sent, self.bytes = self.sent + 1, self.bytes + len(data)
            except OSError:
                self._drop(conn)


WALK_S = 0.4                # s over which the target's walking speed is smoothed
LEAD_S = 0.6                    # s: how far ahead of an old picture their walk is carried on at most


def clamp(v, most=2.0):
    return max(-most, min(most, v))


class Target(object):
    """Where the target is, kept in room coordinates so that the robot's own movement since the
    picture was taken doesn't matter. Pose: [x, y, heading] by wheels and gyro."""

    STALE_S = 0.8                       # older than this counts as no target; bad Wi-Fi delivers at 0.3-0.6

    def __init__(self):
        self.poses = []                     # (t, x, y, heading), last 2 s
        self.said = None                    # what the Mac last said
        self.x = self.y = self.a = None
        self.spot = None                    # (t, x, y) where they were last seen for sure
        self.vx = self.vy = 0.0             # how they were walking then, m/s in the room
        self.ages = []                      # picture taken -> target known, seconds
        self.recent = []                    # (when, the same) for the last 2 s

    def moved(self, t, pose):
        self.poses.append((t,) + tuple(pose))
        if len(self.poses) > 160:
            del self.poses[:80]

    def pose_at(self, t):
        best = None
        for p, q in zip(self.poses, self.poses[1:]):
            if p[0] <= t <= q[0]:
                f = (t - p[0]) / max(1e-6, q[0] - p[0])
                return tuple(a + f * (b - a) for a, b in zip(p[1:], q[1:]))
            best = q
        return tuple((best or (self.poses[-1] if self.poses else (0, 0.0, 0.0, 0.0)))[1:])

    def hear(self, msg, now):
        """A target from the Mac. Anything odd is ignored, and soon counts as no target."""
        try:
            t, state = float(msg["t"]), str(msg["state"])
            bearing, dist = msg.get("bearing"), msg.get("dist")
            if not now - 2.0 < t <= now or not all(v is None or math.isfinite(v) for v in (bearing, dist)):
                return
        except (KeyError, TypeError, ValueError):
            return
        if self.said and t < self.said["t"]:
            return
        x, y, a = self.pose_at(t)
        self.said = {"t": t, "state": state, "alone": msg.get("alone") is True}
        self.a = None if bearing is None else a + bearing
        self.x = self.y = None
        if bearing is not None and dist is not None:
            self.x, self.y = x + dist * math.cos(self.a), y + dist * math.sin(self.a)
            if state == "follow":
                dt = t - self.spot[0] if self.spot else 9.0
                if 0.02 < dt < 0.5:
                    k = dt / (WALK_S + dt)
                    self.vx += k * (clamp((self.x - self.spot[1]) / dt) - self.vx)
                    self.vy += k * (clamp((self.y - self.spot[2]) / dt) - self.vy)
                elif dt >= 0.5:
                    self.vx = self.vy = 0.0
                if dt > 0.02:
                    self.spot = t, self.x, self.y
        self.ages.append(now - t)
        self.recent = [r for r in self.recent if now - r[0] < 2.0] + [(now, now - t)]

    def slow(self, now):
        """Is the link to the Mac too slow to follow someone? Returns what is wrong, or ""."""
        ages = sorted(a for w, a in self.recent if now - w < 2.0)
        if len(ages) < 16:
            return "the Wi-Fi is slow: %d pictures a second, needs 8" % (len(ages) // 2)
        late = ages[int(len(ages) * 0.8)]
        return "the Wi-Fi is slow: pictures %.1f s late" % late if late > 0.4 else ""

    def now(self, now):
        """{"state", "bearing", "dist", "age"} as seen from where the robot is now, or None.
        Also "at": the same place in the room, "round": how fast they move round the robot (rad/s), "away": how fast they walk away from the robot (m/s), and "spot": where they were last
        seen for sure, {"bearing", "dist", "age", "leaves": the way they were walking, or None}."""
        if self.said is None or now - self.said["t"] > self.STALE_S or not self.poses:
            return None
        _, x, y, a = self.poses[-1]
        out = {"state": self.said["state"], "bearing": None, "dist": None, "age": now - self.said["t"], "away": 0.0, "spot": None,
               "alone": self.said["alone"], "round": 0.0, "at": None}
        if self.spot:
            dx, dy = self.spot[1] - x, self.spot[2] - y
            walking = math.hypot(self.vx, self.vy) > 0.25
            out["spot"] = {"bearing": wrap(math.atan2(dy, dx) - a), "dist": math.hypot(dx, dy), "age": now - self.spot[0],
                           "leaves": wrap(math.atan2(self.vy, self.vx) - a) if walking else None,
                           "xy": self.spot[1:], "v": (self.vx, self.vy)}
            if self.said["state"] == "follow":
                out["away"] = (self.vx * dx + self.vy * dy) / max(0.1, math.hypot(dx, dy))
        if self.x is not None:
            # They walked on since the picture was taken.
            lead = min(out["age"], LEAD_S) if self.said["state"] == "follow" and math.hypot(self.vx, self.vy) > 0.2 else 0.0
            X, Y = self.x + lead * self.vx, self.y + lead * self.vy
            out["dist"], out["at"] = math.hypot(X - x, Y - y), (X, Y)
            out["bearing"] = math.atan2(Y - y, X - x) - a
            if self.said["state"] == "follow":                  # rad/s they move round the robot
                out["round"] = ((X - x) * self.vy - (Y - y) * self.vx) / max(0.5, out["dist"]) ** 2
        elif self.a is not None:
            out["bearing"] = self.a - a
        if out["bearing"] is not None:
            out["bearing"] = wrap(out["bearing"])
        return out
