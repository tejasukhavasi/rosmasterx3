#!/usr/bin/env python3
# coding=utf-8
"""
Motion control: turns "the target is there" into a wish to move, 30 times a second, inside hub.py.
It only wishes. safety.py decides what is safe and is the only one that drives.

- Sure who and where: face them, match their walking speed and keep the distance.
- Not sure who it is: turn, never drive.
- Just lost: drive to where they were last seen, then turn the way they were walking.
- They walk past close by: turn after them while backing away, which keeps more in view.
- Still lost: turn the way they went, then slowly round until everything was seen once, then wait.
  No room on one side: try the other.
It moves only while the page on the Mac says GO. It stands still when the last target is older than
0.8 s (link.py), and if the Mac is quiet for 2.5 s, GO has to be pressed again.
"""
import math

KEEP, TOP = (0.8, 3.0), (0.2, 0.7)      # m and m/s that may be chosen on the page
SLACK_FAR, SLACK_NEAR = 0.10, 0.25      # m further / nearer than asked before it drives / backs away
BACK = 0.12                 # m/s
SPEED_UP = 1.0              # m/s gained per second; slowing down is immediate
TURN, TURN_GAIN, TURN_SLACK = 1.2, 1.8, math.radians(3)
CHASE_S, THERE = 4.0, 0.7   # go to where they were last seen for this long at most, and stop this far (m) from it
SWING_NEAR, SWING_SIDE = 1.1, 0.25    # someone nearer (m) and further to the side (rad) than this is walking past:
SWING_BACK, SWING_S = 0.15, 1.5      # turn after them while backing away (m/s), until this long (s) after losing them
SWING_TURN, SWING_GAIN = 2.0, 3.0     # rad/s: walking past 0.85 m away at 1.2 m/s is 1.4 rad/s
CHECK_TURN = 0.6            # rad/s towards someone who may be the target
SWEEP = 0.6                 # rad/s when looking round: slow enough to recognise someone on the way
SIDEWAYS = 0.5              # rad; no driving when the target is further to the side than this
WAIT_S = 1.5                # lost straight ahead (someone stepped between): look this long before turning
ALL_ROUND = 2 * math.pi - 0.9        # rad to turn to have seen everything; the camera sees 0.98 at once
STUCK_S, STUCK_TURN = 1.0, 0.15     # after this long and twice this turn (rad) asked for, a quarter of it must have happened
QUIET_S = 2.5               # nothing from the Mac for this long: GO has to be pressed again


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Follower(object):
    def __init__(self):
        self.go, self.heard = False, -1e9
        self.held = True                # GO doesn't count until the Mac has said "not GO" first
        self.keep, self.top = 1.2, 0.5
        self.chase = False              # on the way to where they were last seen
        self.vx, self.last = 0.0, None
        self.lost_t, self.side, self.mark = None, 0, None
        self.doing = "waiting for GO"

    def hear(self, msg, now):
        """{"go": bool, "keep": m, "top": m/s} from the Mac, with every target. Anything odd means stop."""
        try:
            keep, top = float(msg["keep"]), float(msg["top"])
            go = msg["go"] is True and math.isfinite(keep) and math.isfinite(top)
        except (KeyError, TypeError, ValueError):
            go = False
        if go:
            self.keep, self.top = clamp(keep, *KEEP), clamp(top, *TOP)
        else:
            self.held = False
        self.go, self.heard = go, now

    def step(self, now, target, heading):
        """target from link.Target.now(), heading in the room (rad). Returns (vx, vz), or None for
        "nothing to say", which safety.py also takes as stop."""
        dt = clamp(now - self.last, 0.0, 0.1) if self.last is not None else 0.0
        self.last = now
        if self.go and now - self.heard > QUIET_S:
            self.held = True
        if not self.go or self.held:
            self.vx, self.lost_t = 0.0, None
            self.doing = "the Mac went quiet: press GO again" if self.go else "waiting for GO"
            return None
        if target is None or target["state"] == "idle":
            self.vx, self.doing, self.mark = 0.0, "no target", None
            return 0.0, 0.0
        vx, vz = self._wish(now, dt, target, heading)
        self.vx = min(vx, max(self.vx, 0.0) + SPEED_UP * dt) if vx > 0 else vx
        return self.vx, vz

    def _wish(self, now, dt, g, heading):
        state, b, d = g["state"], g["bearing"], g["dist"]
        spot = g.get("spot")
        near = (b, d) if d is not None else (spot["bearing"], spot["dist"]) if spot and spot["age"] < SWING_S else None
        if state != "check" and near and near[0] is not None and near[1] < min(SWING_NEAR, self.keep) and abs(near[0]) > SWING_SIDE:
            self.chase, self.lost_t = state == "follow", None
            self.doing = "turning after them, backing away"
            if g.get("alone"):
                return -SWING_BACK, clamp(SWING_GAIN * near[0], -SWING_TURN, SWING_TURN)
            return -SWING_BACK, clamp(TURN_GAIN * near[0], -TURN, TURN)     # others about: a quick turn mixes people up
        if state == "follow":
            self.chase = True
        elif state == "check" or not spot or spot["age"] > CHASE_S or spot["dist"] < THERE:
            self.chase = False
        elif self.chase and self.lost_t is None and spot["dist"] > THERE and (spot["dist"] > self.keep or self.vx > 0):
            sb = spot["bearing"]
            self.doing = "going to where I last saw them"
            vz = 0.0 if abs(sb) < TURN_SLACK else clamp(TURN_GAIN * sb, -TURN, TURN)
            return max(0.0, 1.0 - abs(sb) / SIDEWAYS) * min(self.top, 0.15 + 0.8 * (spot["dist"] - THERE)), vz
        if state == "search" and spot and spot["leaves"] is not None and spot["age"] < 2 * CHASE_S:
            b = spot["leaves"]
        if state == "search":
            return 0.0, self._search(now, dt, b, heading)
        self.lost_t = None
        if b is None:
            self.doing = "no target"
            return 0.0, 0.0
        turn = CHECK_TURN if state == "check" else TURN
        vz = 0.0 if abs(b) < TURN_SLACK else clamp(TURN_GAIN * (b - math.copysign(TURN_SLACK, b)), -turn, turn)
        if state != "follow" or d is None:
            self.doing = "turning to see if that is them" if state == "check" else "turning after them"
            return 0.0, vz
        ahead = max(0.0, 1.0 - abs(b) / SIDEWAYS)
        off = d - self.keep
        speed = 0.8 * (off - SLACK_FAR) + max(0.0, g.get("away", 0.0) - 0.1)      # catch up, plus their own speed
        if off > -SLACK_FAR and speed > 0.02:
            self.doing = "following"
            return ahead * min(self.top, speed), vz
        if off < -SLACK_NEAR:
            self.doing = "backing away"
            return -ahead * min(BACK, 0.6 * (-off - SLACK_NEAR)), vz
        self.doing = "keeping the distance"
        return 0.0, vz

    def _search(self, now, dt, b, heading):
        """Counts what the robot really turned: safety.py may have held it back."""
        if self.lost_t is None:
            self.lost_t, self.sweeping, self.blocked, self.mark = now, False, 0, None
            self.lo = self.hi = heading
            self.side = 0 if b is None or abs(b) < 0.2 else int(math.copysign(1, b))
        self.lo, self.hi = min(self.lo, heading), max(self.hi, heading)
        if self.side == 0 and now - self.lost_t < WAIT_S:
            self.doing = "lost them, waiting a moment"
            return 0.0
        if self.blocked > 1:
            self.doing = "can't turn any further, waiting"     # something in the way, or the wheels don't obey
            return 0.0
        if self.hi - self.lo > ALL_ROUND:
            self.doing = "can't find them, waiting"
            return 0.0
        if self.mark and now - self.mark[0] > STUCK_S and abs(self.mark[2]) > 2 * STUCK_TURN:
            turned = (heading - self.mark[1]) * math.copysign(1, self.mark[2])
            if turned < 0.25 * abs(self.mark[2]):           # no room on this side: try the other
                self.blocked, self.sweeping, self.side = self.blocked + 1, True, -int(math.copysign(1, self.mark[2]))
            self.mark = None
        if b is not None and abs(b) > 0.2 and not self.sweeping:
            self.doing = "turning the way they went"
            turn = clamp(TURN_GAIN * b, -TURN, TURN)
        else:
            self.sweeping = True
            self.doing = "looking round for them"
            turn = SWEEP * (self.side or 1)
        if self.mark is None or self.mark[2] * turn < 0:    # changing direction starts the count again
            self.mark = now, heading, 0.0
        self.mark = self.mark[:2] + (self.mark[2] + turn * dt,)
        return turn
