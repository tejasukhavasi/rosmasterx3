#!/usr/bin/env python3
# coding=utf-8
"""
Driving with an Xbox controller that talks straight to the robot over Bluetooth, inside hub.py (--xbox) in place of follow.py.
No Mac and no Wi-Fi are needed. Like follow.py it only wishes: safety.py still decides what is safe and is the only one that drives.

    left stick      ahead and back          right stick     turn
    either trigger  has to be held for it to move: let go and it stands still at once
    Menu (≡)        start and stop: driving is allowed, and recorded, in between
    B               stop at once
    A, X            "that was good", "that went wrong": a mark in the recording
    cross ← →       which task is next, before Menu: it beeps the task's number
It shakes while the safety program holds the robot back: hard when nothing is let through, softly when it only slows down.

    python3 xbox.py [seconds]       on the robot: shows what the controller says and how steadily. Nothing moves

It reads Linux's own input events; nothing has to be installed. The robot has another joystick, Yahboom's USB receiver:
only a Microsoft one counts here.
"""
import array
import collections
import errno
import fcntl
import glob
import math
import os
import select
import struct
import sys
import threading
import time

from follow import Follower, clamp
from hand import ramp

AHEAD, BACK, TURN = 0.5, 0.12, 1.5              # m/s, m/s, rad/s with the stick all the way
RUN_UP, TURN_UP = 0.8, 4.0                      # m/s and rad/s gained per second
DEAD = 0.12                                     # share of the stick's way that counts as the middle
HOLD = 0.3                                      # share of the trigger's way
# A controller that is switched off says goodbye, but one with an empty battery or out of reach just falls silent, and
# Linux takes seconds to notice. A hand is never quite still, so silence while driving means it is gone.
SILENT_S = 0.4
MICROSOFT = 0x045E

EVENT = struct.Struct("llHHi")                  # two parts of the time, type, code, value
KEY, ABS, FF = 1, 3, 0x15
X, Y, Z, RX, RY, RZ, GAS, BRAKE, HAT = 0, 1, 2, 3, 4, 5, 9, 10, 16
BUTTONS = {0x130: "a", 0x131: "b", 0x133: "x", 0x134: "y", 0x13b: "menu"}


def _ioc(way, nr, size):
    return (way << 30) | (size << 16) | (ord("E") << 8) | nr


class Device(object):
    """One input device of Linux."""

    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
        try:
            who = array.array("H", [0] * 4)
            fcntl.ioctl(self.fd, _ioc(2, 0x02, 8), who)
            self.maker, self.model = who[1], who[2]
            name = array.array("B", [0] * 128)
            fcntl.ioctl(self.fd, _ioc(2, 0x06, 128), name)
            self.name = name.tobytes().split(b"\0")[0].decode("utf-8", "replace")
            self.buttons, axes, shakes = self._can(KEY, 96), self._can(ABS, 8), self._can(FF, 16)
            self.axes = {}                                                      # code: [least, most, now]
            for c in axes:
                a = array.array("i", [0] * 6)                                   # now, least, most, fuzz, flat, resolution
                fcntl.ioctl(self.fd, _ioc(2, 0x40 + c, 24), a)
                self.axes[c] = [a[1], a[2], a[0]]
            self.shakes, self.effect = 0x50 in shakes, -1
        except OSError:
            self.close()
            raise

    def _can(self, kind, size):
        b = array.array("B", [0] * size)
        fcntl.ioctl(self.fd, _ioc(2, 0x20 + kind, size), b)
        return {i for i in range(size * 8) if b[i // 8] >> (i % 8) & 1}

    def look(self):
        """Where everything is now, whatever was missed."""
        for c in self.axes:
            a = array.array("i", [0] * 6)
            fcntl.ioctl(self.fd, _ioc(2, 0x40 + c, 24), a)
            self.axes[c][2] = a[0]

    def take(self):
        """Ours alone, and with the smallest movements too: they show that it is still there."""
        fcntl.ioctl(self.fd, _ioc(1, 0x90, 4), 1)
        for c in self.axes:
            a = array.array("i", [0] * 6)
            fcntl.ioctl(self.fd, _ioc(2, 0x40 + c, 24), a)
            a[3] = 0
            fcntl.ioctl(self.fd, _ioc(1, 0xc0 + c, 24), a)

    def shake(self, strong, seconds):
        """strong 0..1. A newer one replaces it."""
        if not self.shakes:
            return
        e = bytearray(struct.pack("HhHHHHH2xHH28x", 0x50, self.effect, 0, 0, 0, int(1000 * seconds), 0, int(65535 * strong), int(65535 * strong)))
        fcntl.ioctl(self.fd, _ioc(1, 0x80, len(e)), e)
        self.effect = struct.unpack_from("h", e, 2)[0]
        os.write(self.fd, EVENT.pack(0, 0, FF, self.effect, 1))

    def close(self):
        os.close(self.fd)


def find():
    """The Xbox controller, or None."""
    for path in sorted(glob.glob("/dev/input/event*")):
        try:
            d = Device(path)
        except OSError:
            continue
        if d.maker == MICROSOFT and 0x130 in d.buttons and X in d.axes:
            try:
                d.take()
                return d
            except OSError:                         # somebody else has it
                pass
        d.close()
    return None


class Pad(object):
    """Listens to the controller, and looks for it again when it is gone. read() says what it does now."""

    def __init__(self, find=find):
        self.find, self.lock, self.dev = find, threading.Lock(), None
        self.pressed, self.heard, self.longest, self.trouble = collections.deque(maxlen=20), -1e9, 0.0, ""
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                dev = self.find()
            except Exception as e:
                dev, self.trouble = None, str(e)
            if dev is None:
                time.sleep(0.5)
                continue
            with self.lock:
                self.dev, self.heard, self.trouble = dev, time.monotonic(), ""
                self.pressed.clear()
            try:
                self._listen(dev)
            except (OSError, struct.error, ValueError) as e:
                self.trouble = "" if getattr(e, "errno", 0) == errno.ENODEV else str(e)
            with self.lock:
                self.dev = None
            try:
                dev.close()
            except OSError:
                pass

    def _listen(self, dev):
        while True:
            select.select([dev.fd], [], [], 1.0)
            try:
                data = os.read(dev.fd, EVENT.size * 64)
            except BlockingIOError:
                continue
            if not data:
                return
            now = time.monotonic()
            with self.lock:
                self.longest, self.heard = max(self.longest, now - self.heard), now
                for _, _, kind, code, value in EVENT.iter_unpack(data):
                    if kind == 0 and code == 3:             # Linux dropped some: maybe a trigger let go
                        dev.look()
                    elif kind == ABS and code in dev.axes:
                        dev.axes[code][2] = value
                        if code == HAT and value:
                            self.pressed.append("right" if value > 0 else "left")
                    elif kind == KEY and value == 1 and code in BUTTONS:
                        self.pressed.append(BUTTONS[code])

    def read(self, now):
        """{"on", "ahead": -1..1, "turn": -1..1 (left positive), "hold": 0..1, "quiet": s, "pressed": [buttons since the last time]}"""
        with self.lock:
            d = self.dev
            if d is None:
                return {"on": False}

            def way(c):                             # -1..1
                least, most, v = d.axes.get(c, (-1, 1, 0))
                return clamp(2.0 * (v - least) / max(1, most - least) - 1, -1.0, 1.0)
            wireless = GAS in d.axes                # by cable the same numbers mean other things
            turn, left, right = (Z, BRAKE, GAS) if wireless else (RX, Z, RZ)
            pull = [(way(c) + 1) / 2 for c in (left, right) if c in d.axes]
            out = {"on": True, "ahead": round(-way(Y), 3), "turn": round(-way(turn), 3), "hold": round(max(pull or [0.0]), 2),
                   "quiet": round(max(0.0, now - self.heard), 3), "pressed": list(self.pressed)}
            self.pressed.clear()
            return out

    def shake(self, strong, seconds):
        with self.lock:
            try:
                if self.dev:
                    self.dev.shake(strong, seconds)
            except OSError:
                pass


def shape(v):
    """The stick's middle is nothing; from there gently at first."""
    v = clamp(v, -1.0, 1.0)
    s = max(0.0, abs(v) - DEAD) / (1 - DEAD)
    return math.copysign(s * s, v) if s else 0.0


class Stick(Follower):
    def __init__(self, tasks=()):
        Follower.__init__(self)
        self.vz, self.pad, self.armed = 0.0, {"on": False}, False       # armed: the trigger was let go since GO
        self.began = -1e9                               # when GO was pressed
        self.tasks, self.nr = list(tasks) or [""], 0
        self.told = collections.deque(maxlen=20)        # what the driver should hear: "go", "stop", "refused", "gone", ("task", nr), ("mark", what)

    def state(self):
        return dict(Follower.state(self), vz=self.vz, armed=self.armed, pad=[self.pad.get(k, 0.0) for k in ("ahead", "turn", "hold", "quiet")])

    def restore(self, saved):
        Follower.restore(self, saved)
        self.vz, self.armed = float(saved["vz"]), bool(saved["armed"])
        self.pad = dict(zip(("ahead", "turn", "hold", "quiet"), saved["pad"].tolist()), on=True)

    def halt(self, why):
        if self.go and not self.held:
            self.told.append("stop" if why in ("Menu", "B") else "gone")
        self.go, self.held, self.why = False, False, why

    def press(self, msg, now):
        """What Pad.read() says, at every step. Anything odd counts as no controller."""
        try:
            pad = {"on": msg["on"] is True}
            if pad["on"]:
                pad.update((k, float(msg[k])) for k in ("ahead", "turn", "hold", "quiet"))
                if not all(math.isfinite(v) for v in pad.values()):
                    raise ValueError
            pressed = list(msg.get("pressed", ()))
        except (KeyError, TypeError, ValueError):
            pad, pressed = {"on": False}, []
        self.pad = pad
        if not pad["on"]:
            if self.go:
                self.halt("the controller is gone: press Menu again")
            return
        for b in pressed:
            if b == "b" or (b == "menu" and self.go):
                if self.go:
                    self.halt("B" if b == "b" else "Menu")
            elif b == "menu":
                if self.missing:
                    self.why = "; ".join(self.missing)
                    self.told.append("refused")
                else:
                    self.go, self.held, self.why, self.armed, self.began = True, False, "", False, now
                    self.told.append("go")
            elif b in ("left", "right") and not self.go:
                self.nr = (self.nr + (1 if b == "right" else -1)) % len(self.tasks)
                self.told.append(("task", self.nr + 1))
            elif b in ("a", "x"):
                self.told.append(("mark", "good" if b == "a" else "wrong"))
        if pad["hold"] < HOLD:
            self.armed = True

    def hear(self, msg, now):
        """The Mac has no say here."""

    def slow(self, now):
        """What is wrong with the controller, for GO. Empty: fine."""
        return "" if self.pad["on"] else "no controller: switch it on near the robot"

    def step(self, now, target, pose):
        dt = clamp(now - self.last, 0.0, 0.1) if self.last is not None else 0.0
        self.pose, self.last = tuple(pose), now
        if not self.go:
            self.vx = self.vz = 0.0
            self.doing = "waiting for Menu" + (" (%s)" % self.why if self.why else "") if self.pad["on"] else "waiting for the controller"
            return None
        p = self.pad
        ahead, turn = shape(p["ahead"]), shape(p["turn"])
        if p["hold"] < HOLD or not self.armed:
            ahead = turn = 0.0
            self.doing = "by hand: no trigger" if self.armed else "by hand: let go of the trigger first"
        elif p["quiet"] > SILENT_S:
            ahead = turn = 0.0
            self.doing = "standing still: the controller is silent"
        else:
            self.doing = "by hand: " + (" and ".join(filter(None, [("ahead" if ahead > 0 else "back") if ahead else "",
                                        ("left" if turn > 0 else "right") if turn else ""])) or "sticks in the middle")
        self.vx = ramp(self.vx, ahead * (AHEAD if ahead > 0 else BACK), RUN_UP * dt)
        self.vz = ramp(self.vz, turn * TURN, TURN_UP * dt)
        return self.vx, self.vz, 0.0


def main():
    """Shows what the controller says: also how long it is silent while a stick is held, which SILENT_S rests on."""
    for path in sorted(glob.glob("/dev/input/event*")):
        try:
            d = Device(path)
            print("%-20s %04x:%04x %s%s" % (path, d.maker, d.model, d.name, ", shakes" if d.shakes else ""))
            d.close()
        except OSError as e:
            print("%-20s %s" % (path, e))
    pad, end, was, silences, shaken = Pad(), time.monotonic() + float(sys.argv[1] if sys.argv[1:] else 30), None, [], False
    print("Hold a trigger and push a stick all the way, and keep it there for a while.", flush=True)
    shown, worst = 0.0, 0.0
    while time.monotonic() < end:
        time.sleep(0.02)
        now = time.monotonic()
        s = pad.read(now)
        if s["on"] and not shaken:
            pad.shake(0.6, 0.4)
            shaken = True
        if s.get("hold", 0) >= HOLD and max(abs(s["ahead"]), abs(s["turn"])) > 0.5:
            worst = max(worst, s["quiet"])
            silences.append(s["quiet"])
        if s.get("pressed") or now - shown > 0.5:
            shown = now
            print("%s" % ("no controller %s" % pad.trouble if not s["on"] else "ahead %5.2f  turn %5.2f  trigger %.2f  %s" % (s["ahead"], s["turn"], s["hold"], " ".join(s["pressed"]))), flush=True)
    if silences:
        silences.sort()
        print("Driving: silent for %.2f s at most, 95%% under %.2f s. The robot stops after %.1f s of silence." % (worst, silences[int(len(silences) * 0.95)], SILENT_S))


if __name__ == "__main__":
    main()
