#!/usr/bin/env python3
# coding=utf-8
"""
Driving by hand from the Mac (mac/drive.py), inside hub.py in place of follow.py: turns keys into a wish to move.
Like follow.py it only wishes: safety.py still decides what is safe and is the only one that drives.

The Mac sends the keys that are down ten times a second, each time with "seen": the time of the picture that was on the
screen. So the robot knows how old the driver's view is, whichever way the Wi-Fi was slow:
- up to FRESH_S old: as asked. From there to STALE_S: slower and slower. Older: it stands still.
- no word about the keys for SILENT_S: it stands still, as if all were let go.
- a key let go: it stands still at once, without a run-down.
It moves only while the page says GO.
"""
import math

from follow import QUIET_S, Follower, clamp

AHEAD, AHEAD_FAST, BACK = 0.25, 0.5, 0.12       # m/s
TURN, TURN_FAST = 0.8, 1.5                      # rad/s
RUN_UP, TURN_UP = 0.8, 4.0                      # m/s and rad/s gained per second
FRESH_S, STALE_S, SILENT_S = 0.35, 0.8, 0.35


class Hand(Follower):
    def __init__(self):
        Follower.__init__(self)
        self.keys, self.keys_t, self.n = None, -1e9, {}
        self.vz, self.recent = 0.0, []          # (when, how old the view was) for the last 2 s

    def state(self):
        out = dict(Follower.state(self), vz=self.vz)
        if self.keys:
            out["keys"] = [float(v) for v in self.keys] + [self.keys_t]
        return out

    def restore(self, saved):
        Follower.restore(self, saved)
        self.vz = float(saved["vz"])
        if "keys" in saved:
            a, t, fast, seen, self.keys_t = saved["keys"].tolist()
            self.keys = a, t, fast > 0, seen

    def hear(self, msg, now):
        """{"go": bool} from the Mac, twice a second and with every change."""
        go = msg.get("go") is True
        if not go:
            self.held, self.why = False, ""
        elif not self.go and self.missing:
            self.halt("; ".join(self.missing))
        self.go, self.heard = go, now

    def press(self, msg, now):
        """{"page", "n", "seen", "ahead": -1..1, "turn": -1..1 (left positive), "fast"}. Anything odd counts as no keys."""
        try:
            page, n, seen = str(msg["page"])[:40], int(msg["n"]), float(msg["seen"])
            ahead, turn = float(msg["ahead"]), float(msg["turn"])
            if not (abs(ahead) <= 1 and abs(turn) <= 1 and seen <= now + 0.01):
                raise ValueError
        except (KeyError, TypeError, ValueError, OverflowError):
            self.keys, self.keys_t = None, now
            return
        if n <= self.n.get(page, -1):           # overtaken by a newer one
            return
        self.n = {page: n}
        self.keys, self.keys_t = (ahead, turn, msg.get("fast") is True, seen), now
        self.recent = [r for r in self.recent if now - r[0] < 2.0] + [(now, now - seen)]

    def age(self, now):
        """How old the driver's view was with the last word from them."""
        return self.recent[-1][1] if self.recent else 0.0

    def slow(self, now):
        """What is wrong with the link, for GO. Empty: fine."""
        ages = sorted(a for w, a in self.recent if now - w < 2.0)
        if len(ages) < 8:
            return "no word from the page on the Mac" if not ages else "the Wi-Fi is slow: few messages arrive"
        late = ages[int(len(ages) * 0.8)]
        return "the Wi-Fi is slow: your view is %.1f s old" % late if late > FRESH_S + 0.1 else ""

    def step(self, now, target, pose):
        dt = clamp(now - self.last, 0.0, 0.1) if self.last is not None else 0.0
        self.pose, self.last = tuple(pose), now
        if self.go and now - self.heard > QUIET_S:
            self.held = True
        if not self.go or self.held:
            self.vx = self.vz = 0.0
            self.doing = (self.why or "the Mac went quiet: press GO again") if self.go else "waiting for GO"
            return None
        ahead, turn, fast, seen = self.keys or (0.0, 0.0, False, now)
        old = now - seen
        if now - self.keys_t > SILENT_S:
            ahead = turn = 0.0
            self.doing = "standing still: no word about the keys"
        elif (ahead or turn) and old > STALE_S:
            ahead = turn = 0.0
            self.doing = "standing still: your view is %.1f s old" % old
        else:
            self.doing = "by hand: " + (" and ".join(filter(None, [("ahead" if ahead > 0 else "back") if ahead else "",
                                        ("left" if turn > 0 else "right") if turn else ""])) or "no keys") + (", fast" if fast and (ahead or turn) else "")
        share = clamp((STALE_S - old) / (STALE_S - FRESH_S), 0.0, 1.0)
        if share < 1 and (ahead or turn):
            self.doing += ", slower: your view is %.1f s old" % old
        vx = ahead * (BACK if ahead < 0 else AHEAD_FAST if fast else AHEAD) * share
        vz = turn * (TURN_FAST if fast else TURN) * share
        self.vx, self.vz = ramp(self.vx, vx, RUN_UP * dt), ramp(self.vz, vz, TURN_UP * dt)
        return self.vx, self.vz, 0.0


def ramp(v, want, most):
    """Gently faster, at once slower or the other way."""
    if want * v < 0:
        v = 0.0
    return want if abs(want) <= abs(v) else math.copysign(min(abs(want), abs(v) + most), want)
