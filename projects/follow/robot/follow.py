#!/usr/bin/env python3
# coding=utf-8
"""
Motion control: turns "the target is there" into a wish to move, 30 times a second, inside hub.py.
It only wishes. safety.py decides what is safe and is the only one that drives.

- Sure who and where: face them, match their walking speed and keep the distance.
- Not sure who it is: turn, never drive.
  The way there comes from planner.py: round furniture and wide round corners, keeping them in view if it can.
- Lost: go and look where they can be by now (planner.Hunt), first round the corner they went behind.
  After HUNT_S, or when everywhere has been looked at, it stands still and waits.
- They walk past close by: turn after them while backing away, which keeps more in view.
- Still lost: turn the way they went, then slowly round until everything was seen once, then wait.
  No room on one side: try the other.
It moves only while the page on the Mac says GO. It stands still when the last target is older than
0.8 s (link.py), and if the Mac is quiet for 2.5 s, GO has to be pressed again.
"""
import math

import numpy as np

from planner import Hunt, Planner, wrap

KEEP, TOP = (0.8, 3.0), (0.2, 0.7)      # m and m/s that may be chosen on the page
SLACK_FAR, SLACK_NEAR = 0.10, 0.25      # m further / nearer than asked before it drives / backs away
BACK = 0.12                 # m/s
SPEED_UP = 1.0              # m/s gained per second; slowing down is immediate
TURN, TURN_GAIN, TURN_SLACK = 1.2, 1.8, math.radians(3)
TURN_ALONE = 1.8            # rad/s when nobody else is about who could be mixed up with them
CHASE_S, THERE = 4.0, 0.7   # go to where they were last seen for this long at most, and stop this far (m) from it
SWING_NEAR, SWING_SIDE = 1.1, 0.25    # someone nearer (m) and further to the side (rad) than this is walking past:
SWING_BACK, SWING_S = 0.15, 1.5      # turn after them while backing away (m/s), until this long (s) after losing them
SWING_TURN, SWING_GAIN = 2.0, 3.0     # rad/s: walking past 0.85 m away at 1.2 m/s is 1.4 rad/s
CHECK_TURN = 0.6            # rad/s towards someone who may be the target
SWEEP = 0.6                 # rad/s when looking round: slow enough to recognise someone on the way
SIDEWAYS = 0.5              # rad; no driving when the target is further to the side than this
PLAN_EVERY = 0.2            # s between routes
HUNT_S = 25.0               # go after someone out of sight for this long at most
LOOK_TURN = 1.0             # rad/s towards where they may be; SWEEP when somebody else is about
# m/s sideways, 0.20 at most (safety.py). 0: this robot's wheels spin but it doesn't slide (1-2 cm where the
# wheels say 15, tools/turn_test.py slide, 2027-01-01). Steering along the route works without.
SIDE_TOP = 0.0
ROUND = 0.8                 # rad: when the way leaves the direction to them by more, look where it drives and forget about seeing them
PEEK = 0.0                  # rad: how far it looks aside from its way, towards where they may be behind the corner
LEAN = 0.35                 # rad: how far it may turn from the person towards the way it drives, and still see them well
WAIT_S = 1.5                # lost straight ahead (someone stepped between): look this long before turning
ALL_ROUND = 2 * math.pi - 0.9        # rad to turn to have seen everything; the camera sees 0.98 at once
STUCK_S, STUCK_TURN = 1.0, 0.15     # after this long and twice this turn (rad) asked for, a quarter of it must have happened
QUIET_S = 2.5               # nothing from the Mac for this long: GO has to be pressed again


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Follower(object):
    def __init__(self, planner=True):
        """planner False: straight at them, as before 2027."""
        self.plan, self.pose, self.planned = Planner() if planner else None, (0.0, 0.0, 0.0), -1e9
        self.hunt, self.goal, self.v = None, None, 0.0
        self.tried, self.round, self.turned = None, 0, False
        self.go, self.heard = False, -1e9
        self.held = True                # GO doesn't count until the Mac has said "not GO" first
        self.keep, self.top = 1.2, 0.5
        self.chase = False              # on the way to where they were last seen
        self.vx, self.last = 0.0, None
        self.lost_t, self.side, self.mark = None, 0, None
        self.doing = "waiting for GO"
        self.missing, self.why = [], ""     # what has to be put right before GO (hub.py), and why GO ended

    # What a recording keeps to play this through the same code again (tools/playback.py). A search under way isn't kept.
    PLAN, OWN = ("wall", "low", "gone", "zero", "trail", "person"), ("keep", "top", "v", "vx", "turned", "chase", "side")

    def state(self):
        out = {k: getattr(self, k) for k in self.OWN}
        if self.plan:
            out.update(("plan_" + k, getattr(self.plan, k)) for k in self.PLAN if getattr(self.plan, k) is not None)
        return out

    def restore(self, saved):
        for k in self.OWN:
            setattr(self, k, saved[k].item())
        for k in self.PLAN:
            if self.plan and "plan_" + k in saved:
                v = saved["plan_" + k]
                setattr(self.plan, k, v.copy() if v.ndim == 2 and k != "trail" else float(v) if k == "zero" else
                        tuple(v.tolist()) if k == "person" else [tuple(p) for p in v.tolist()])

    def halt(self, why):
        """End GO. It has to be pressed again."""
        self.held, self.why = True, why

    def hear(self, msg, now):
        """{"go": bool, "keep": m, "top": m/s} from the Mac, with every target. Anything odd means stop."""
        try:
            keep, top = float(msg["keep"]), float(msg["top"])
            go = msg["go"] is True and math.isfinite(keep) and math.isfinite(top)
        except (KeyError, TypeError, ValueError):
            go = False
        if go:
            self.keep, self.top = clamp(keep, *KEEP), clamp(top, *TOP)
            if not self.go and self.missing:
                self.halt("; ".join(self.missing))
        else:
            self.held, self.why = False, ""
        self.go, self.heard = go, now

    def step(self, now, target, pose):
        """target from link.Target.now(), pose (x, y, heading) in the room. Returns (ahead m/s, turn rad/s, to the
        left m/s), or None for "nothing to say", which safety.py also takes as stop."""
        self.pose, heading = tuple(pose), pose[2]
        dt = clamp(now - self.last, 0.0, 0.1) if self.last is not None else 0.0
        self.last = now
        if self.go and now - self.heard > QUIET_S:
            self.held = True
        if not self.go or self.held:
            self.vx, self.lost_t = 0.0, None
            self.doing = (self.why or "the Mac went quiet: press GO again") if self.go else "waiting for GO"
            return None
        if target is None or target["state"] == "idle":
            self.vx, self.doing, self.mark = 0.0, "no target", None
            return 0.0, 0.0, 0.0
        way = self._route(now, dt, target) if self.plan else None
        if way is None:
            vx, vz = self._wish(now, dt, target, heading)
            vy = 0.0
        else:
            vx, vz, vy = way
        v = math.hypot(vx, vy)
        if v > 0 and (vx > 0 or vy):                        # speed up gently, slow down at once
            self.v = min(v, self.v + SPEED_UP * dt)
            vx, vy = vx * self.v / v, vy * self.v / v
        else:
            self.v = 0.0
        self.vx = vx
        return vx, vz, vy

    def _turn(self, b, g=None):
        """Turning rate towards bearing b. With g: as fast as they move round the robot, on top."""
        most = TURN_ALONE if g and g.get("alone") else TURN
        if g and abs(g.get("round", 0.0)) > 0.1:
            return clamp(TURN_GAIN * b + g["round"], -most, most)
        return 0.0 if abs(b) < TURN_SLACK else clamp(TURN_GAIN * (b - math.copysign(TURN_SLACK, b)), -most, most)

    # ---- with a map ----
    def _along(self, now, goal, speed, face, seen=True):
        """Drive along the route to goal. face: bearing to keep in view. Not seen: look towards it, but near the way it drives."""
        if now - self.planned > PLAN_EVERY or self.goal is None or math.hypot(goal[0] - self.goal[0], goal[1] - self.goal[1]) > 0.5:
            self.plan.plan(now, self.pose, goal)
            self.planned, self.goal = now, goal
        way = self.plan.toward(self.pose)
        if way is None:
            return None
        th, left = way
        if not seen:
            look = th + clamp(wrap(face - th), -PEEK, PEEK)
        else:                                               # the further to the side they are, the less it leans
            off = wrap(th - face)
            lean = LEAN if SIDE_TOP == 0 else LEAN * max(0.0, 1.0 - abs(face) / 0.35)
            self.turned = SIDE_TOP == 0 and abs(off) > (ROUND - 0.25 if self.turned else ROUND)      # don't dither
            look = th if self.turned else face + clamp(off, -lean, lean)
        vz = self._turn(look)
        if SIDE_TOP == 0:                                   # it goes where it looks, so slow down until it looks the right way
            return speed * clamp(1.3 - 1.6 * abs(th), 0.0, 1.0), vz, 0.0, left
        speed = min(speed, SIDE_TOP / max(0.05, abs(math.sin(th))))
        if abs(th) > 1.9:                                   # the way is behind it: turn first
            speed = 0.0
        elif not seen:
            speed *= clamp(1.4 - abs(look), 0.0, 1.0)       # don't drive far without looking there
        return speed * math.cos(th), vz, speed * math.sin(th), left

    def _route(self, now, dt, g):
        """The movement along a route, or None when _wish should decide: near them, not sure who it is, or looking round."""
        state, spot = g["state"], g.get("spot")
        if state == "follow" and g["dist"] is not None and spot:
            self.hunt = None
            self.plan.see_person(now, *spot["xy"])
            if g["dist"] < min(SWING_NEAR, self.keep) and abs(g["bearing"]) > SWING_SIDE:
                return None
            off = g["dist"] - self.keep
            speed = min(self.top, 0.8 * (off - SLACK_FAR) + max(0.0, g.get("away", 0.0) - 0.1))
            if off <= -SLACK_FAR or speed <= 0.02:
                return None
            if self.plan.straight(now, self.pose, spot["xy"]):
                return None
            go = self._along(now, spot["xy"], speed, g["bearing"])
            if go is None:
                return None
            self.chase, self.lost_t, self.doing = True, None, "following"
            return go[0], go[1] if abs(g.get("round", 0.0)) < 0.1 else self._turn(g["bearing"], g), go[2]
        if not spot:
            return None
        if state in ("carried", "coast") and g.get("at") and g["dist"] > self.keep:
            go = self._along(now, g["at"], min(self.top, 0.15 + 0.8 * (g["dist"] - self.keep)), g["bearing"])
            if go is not None:                              # out of the picture, but it is still known where they are
                self.doing = "turning after them"
                return go[0], self._turn(g["bearing"], g), go[2]
        if self.hunt is None:
            self.hunt = Hunt(self.plan, now - spot["age"], *spot["xy"], *spot["v"])
        self.hunt.step(now, self.pose, g["age"] < 0.7)
        if state == "check" or spot["age"] < 0.3:
            return None
        if spot["age"] > HUNT_S:
            self.doing = "can't find them, waiting"
            return 0.0, 0.0, 0.0
        at = self.hunt.where(self.pose)
        if at is None:
            self.doing = "looked everywhere, waiting"
            return 0.0, 0.0, 0.0
        x, y, _ = at
        b, d = wrap(math.atan2(y - self.pose[1], x - self.pose[0]) - self.pose[2]), math.hypot(x - self.pose[0], y - self.pose[1])
        fast = LOOK_TURN if g.get("alone") else SWEEP
        turn = clamp(TURN_GAIN * b, -fast, fast)
        open_ = self.plan.sees(*self.pose[:2], *(np.array([v]) for v in (x, y)))[0]
        go = None if d < 0.9 or open_ and d < 1.8 else self._along(now, (x, y), self.top, b, seen=False)
        if go is None:
            self.doing = "looking where they may be"            # turning is enough to see it
            return 0.0, self._other_way(now, dt, turn, b, fast), 0.0
        self.doing = "going after them"
        vx, vz, vy = go[:3]
        if open_:                                               # nothing in between: look straight at it
            slow = clamp(1.4 - abs(b), 0.0, 1.0)
            vx, vz, vy = vx * slow, turn, vy * slow
        if abs(vx) < 0.05 and not vy:                           # only turning: that can be blocked
            vz = self._other_way(now, dt, vz, vz / TURN_GAIN, fast)
        return vx, vz, vy

    def _other_way(self, now, dt, turn, b, fast):
        """Told to turn for a second and nothing happened: no room on this side, so go the other way round."""
        a = self.pose[2]
        if self.tried is None or now - self.tried[3] > 0.5 or self.tried[2] * turn < 0 and not self.round:
            self.tried, self.round = (now, a, 0.0, now), 0
        t0, a0, asked, _ = self.tried
        if self.round and abs(b) < 0.4:
            self.round = 0
        if self.round:
            turn = self.round * fast
        if abs(turn) < 0.2:
            self.tried = now, a, 0.0, now
            return turn
        if now - t0 > STUCK_S:
            if abs(a - a0) < 0.25 * abs(asked):
                self.round = -int(math.copysign(1, turn))
                turn = self.round * fast
            t0, a0, asked = now, a, 0.0
        self.tried = t0, a0, asked + turn * dt, now
        return turn

    # ---- without ----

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
        elif not self.plan and self.chase and self.lost_t is None and spot["dist"] > THERE and (spot["dist"] > self.keep or self.vx > 0):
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
        vz = clamp(self._turn(b), -CHECK_TURN, CHECK_TURN) if state == "check" else self._turn(b, g)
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
