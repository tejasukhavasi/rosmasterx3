#!/usr/bin/env python3
"""Runs ON THE MAC (projects/follow/pi.sh drive). You drive the robot with the keys, seeing only what it senses.

    .venv/bin/python projects/follow/mac/drive.py

Open http://127.0.0.1:6531. W S or the arrows drive, A D turn, Shift is faster, Space stops.
The page (drive.html) says ten times a second which keys are down and which picture it was showing. That goes straight on to
the robot, where robot/hand.py turns it into a wish to move and safety.py decides what is safe. It all ends by itself:
the page hidden or closed, another window in front, this program frozen, the Wi-Fi gone or slow.
"""
import argparse
import json
import os
import signal
import struct
import threading
import time
from urllib.parse import parse_qs, urlsplit

from feed import Feed, OwnPage, Server

HERE = os.path.dirname(os.path.abspath(__file__))
BEAT_S = 0.6                # the page said nothing for this long: GO has to be pressed again
QUIET_S = 2.5               # no pictures for this long: the same (it stands still long before)
SET = "A: MacBook"


class Desk(object):
    """What the page asked for and what the robot says."""

    def __init__(self, port):
        self.feed, self.lock = Feed(port), threading.Condition()
        self.f, self.at, self.fps, self.count = None, 0.0, 0, []
        self.go, self.why, self.owner, self.task = False, "", None, ""
        self.beat, self.began, self.free, self.end = {}, 0.0, 0.0, False      # free: when the robot last didn't hold GO back
        for job in (self._pictures, self._mind):
            threading.Thread(target=job, daemon=True).start()

    # ---- from the page ----
    def keys(self, b):
        """Passed on at once, or not at all: late is worse than never."""
        page = str(b["page"])[:40]
        self.beat = {page: time.time()} if not self.go else dict(self.beat, **{page: time.time()})
        if self.go and page != self.owner:
            return                          # a second page looks on
        self.feed.tell({"keys": {"page": page, "n": int(b["n"]), "seen": float(b["seen"]), "ahead": float(b["ahead"]),
                                 "turn": float(b["turn"]), "fast": b["fast"] is True}}, wait=False)

    def drive(self, b):
        """GO from the page that will drive, Stop from any."""
        with self.lock:
            if "task" in b:
                self.task = str(b["task"])[:200]
            if b.get("go") is True:
                if not self.go and not self._wrong():
                    self.go, self.why, self.owner, self.began = True, "", str(b["page"])[:40], time.time()
                    self.free = self.began
            elif "go" in b and self.go:
                self.go, self.why = False, str(b.get("why", ""))[:80]
        self._tell()

    # ---- to the robot ----
    def _tell(self):
        if self.f is not None and self.f.get("task") != self.task:
            self.feed.tell({"about": {"set": SET, "task": self.task, "driver": "by hand"}})
        self.feed.tell({"drive": {"go": self.go}})

    def halt(self, why):
        with self.lock:
            if not self.go:
                return
            self.go, self.why = False, why
        print("Stopped: " + why, flush=True)
        self._tell()

    def _mind(self):
        """Ends GO when somebody has gone quiet, and repeats it to the robot."""
        told = 0.0
        while not self.end:
            time.sleep(0.05)
            now = time.time()
            if self.go and now - max(self.began, self.beat.get(self.owner, 0.0)) > BEAT_S:
                self.halt("the page stopped answering")
            if self.go and now - self.at > QUIET_S:
                self.halt("the robot went quiet")
            if now - told > 0.5:
                told = now
                self._tell()

    def _pictures(self):
        while not self.end:
            f = self.feed.next()
            if f is None:
                continue
            now = time.time()
            if now - self.at > QUIET_S and self.at:
                self.halt("the robot went quiet")
            if not f.get("held"):
                self.free = now
            elif self.go and now - self.free > 1.0:     # the robot wants GO pressed again
                self.halt(f.get("why") or "the connection dropped for a moment")
            with self.lock:
                self.count = [t for t in self.count if now - t < 1.0] + [now]
                self.f, self.at, self.fps = f, now, len(self.count)
                self.lock.notify_all()

    # ---- to the page ----
    def _wrong(self):
        """What keeps GO from working, as a list."""
        f = self.f
        if f is None or time.time() - self.at > 1.0:
            return ["no word from the robot"]
        if not f.get("hand"):
            return ["the robot is running the follow program: start it with  tools/pi.sh drive"]
        return f.get("missing", []) if f.get("drives") else []      # with the wheels locked it may always be tried

    def frame(self, after, wait=0.5):
        """(what the page shows, the picture), as soon as there is one newer than `after`."""
        with self.lock:
            if self.f is None or self.f["seq"] == after:
                self.lock.wait(wait)
            f, live = self.f, time.time() - self.at < 1.0
        say = {"live": live, "go": self.go, "why": self.why, "wrong": self._wrong(), "task": self.task, "fps": self.fps if live else 0}
        if f is None:
            return dict(say, seq=-1), b""
        say.update((k, v) for k, v in f.items() if k not in ("jpeg", "depth", "steps", "scan", "task", "why", "missing"))
        return say, f["jpeg"] if f["seq"] != after else b""


class Page(OwnPage):
    desk = None

    def do_GET(self):
        if not self._mine():
            return
        u = urlsplit(self.path)
        if u.path == "/":
            with open(os.path.join(HERE, "drive.html"), "rb") as f:
                self._send(f.read(), "text/html; charset=utf-8")
        elif u.path == "/frame":
            try:
                say, jpeg = self.desk.frame(int(parse_qs(u.query).get("after", ["-1"])[0]))
                head = json.dumps(say).encode()
                self._send(struct.pack("<I", len(head)) + head + jpeg, "application/octet-stream")
            except (ValueError, OSError):
                pass
        else:
            self.send_error(404)

    def do_POST(self):
        if not self._mine():
            return
        try:
            b = json.loads(self.rfile.read(min(4096, int(self.headers.get("Content-Length", 0)))))
            {"/keys": self.desk.keys, "/drive": self.desk.drive}[self.path](b)
            self._send(b"{}", "application/json")
        except OSError:
            pass
        except (ValueError, KeyError, TypeError):
            self.send_error(400)


def main():
    ap = argparse.ArgumentParser(description="Drive the robot with the keys of this Mac")
    ap.add_argument("--port", type=int, default=6520, help="where the robot's link comes out on this Mac")
    ap.add_argument("--page", type=int, default=6531)
    ap.add_argument("--seconds", type=float, default=0)
    args = ap.parse_args()
    Page.desk = desk = Desk(args.port)
    server = Server(("127.0.0.1", args.page), Page)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print("Open http://127.0.0.1:%d" % args.page, flush=True)
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    t0 = time.time()
    try:
        while not args.seconds or time.time() - t0 < args.seconds:
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    desk.halt("the program on the Mac ended")
    time.sleep(0.2)


if __name__ == "__main__":
    main()
