#!/usr/bin/env python3
# coding=utf-8
"""
Runs ON THE ROBOT (tools/pi.sh stop-test). Measures how fast the robot really goes and
how far it rolls after being told to stop, at a few speeds.

Put the robot 3 m or more from a wall or another big flat thing, facing it squarely, with
nothing in between and nobody near. It drives towards the wall, stops, and backs up to
where it began, slowest speed first. The lidar's distance to the wall is the ruler.

    python3 stop_test.py                    # 0.15 0.3 0.5 0.7 m/s, twice each
    python3 stop_test.py 0.15 0.3           # only these speeds
    python3 stop_test.py look               # doesn't move: is there enough room, and is it square?

It stops by itself: well before the wall; if anything comes between it and the wall; if
the lidar goes quiet; if it veers off; if this program stalls or the connection drops.
A faster speed is only tried after the slower one stopped as short as expected.
To stop it yourself: Ctrl+C, or put a foot in front of it, or its power switch.
"""
import json
import math
import os
import signal
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.getcwd())

SPEEDS = (0.15, 0.3, 0.5, 0.7)
TOP = 0.8               # m/s, never told to go faster than this
REPEATS = 2
END_GAP = 0.50          # m from the lidar (middle of the robot) to the wall that must be left over
START_S = 1.1           # getting up to speed; not counted as steady driving. The wheels need 0.7-1.0 s for 80%
START_LAG_S = 0.3       # that slow start costs at least this much of the way (0.4-0.55 s measured)
STEADY_S, STEADY_M = 0.7, 0.5       # steady driving wanted before the stop: at least this long and this far
SETTLE_S = 1.8          # standing still after the stop, to measure where it ended up
BACK_SPEED = 0.15       # m/s
BACK_GAP = 0.45         # m that must stay free behind (from the lidar)
LANE = 0.22             # m either side of the middle that must be free
LIDAR_LATE_S = 0.60     # stop when the wall was last measured longer ago than this (a full turn is 0.21 s)
LIDAR_DEAD_S = 0.15     # stop when the lidar sent nothing at all for so long
STALL_S = 0.25          # the watchdog stops the robot when this program is silent for so long
VEER_DEG = 12.0
SAVE = "/dev/shm/stop_test.json"
LIDAR_GONE = "the lidar stopped sending. Its USB cable may have come loose"


class Stop(Exception):
    """Something isn't right: stand still and say why."""


def room_needed(v):
    """Metres from the wall at which to brake. Deliberately pessimistic: 0.6 s before anything
    happens, then gentle braking."""
    return END_GAP + 0.6 * v + v * v / (2 * 0.8)


def drive_time(v):
    return START_S + max(STEADY_S, STEADY_M / v)


def room_for_run(v):
    """Metres to the wall needed at the start for a full run at this speed."""
    return room_needed(v) + v * (drive_time(v) - START_LAG_S)


class Wheels(object):
    """The only thing here that drives. Stops the robot if nobody calls it for STALL_S."""

    def __init__(self, bot, watchdog=True):
        self.bot, self.t, self.v = bot, time.time(), (0, 0)
        self.lock = threading.Lock()
        self.stalled = False
        if watchdog:
            threading.Thread(target=self._watch, daemon=True).start()

    def drive(self, vx, vz=0.0):
        with self.lock:
            if self.stalled and (vx or vz):
                raise Stop("this program stalled for a moment, so the watchdog stopped the robot")
            self.t, self.v = time.time(), (vx, vz)
            self.bot.set_car_motion(vx, 0, vz)

    def _watch(self):
        while True:
            time.sleep(0.05)
            with self.lock:
                if self.v != (0, 0) and time.time() - self.t > STALL_S:
                    self.stalled, self.v = True, (0, 0)
                    for _ in range(3):
                        self.bot.set_car_motion(0, 0, 0)


class Ruler(object):
    """Distance and direction of the wall ahead, once per turn of the lidar."""

    def __init__(self, lidar):
        self.lidar, self.used, self.last = lidar, 0.0, None

    def read(self, near=None):
        """A new (time, metres, tilt in degrees), or None when there is nothing new. `near`: only
        believe points within 0.35 m of this distance (once we know where the wall is)."""
        with self.lidar.lock:
            now = time.time()
            rows = []
            for a in range(-22, 23):
                k = int(round(self.lidar.front_deg - a)) % 360
                d, t = self.lidar.dist[k], self.lidar.stamp[k]
                if d >= 0.15 and self.used < t and now - t < 0.3:
                    rows.append((d * math.cos(math.radians(a)), d * math.sin(math.radians(a)), t))
        if not rows or now - max(r[2] for r in rows) < 0.03:      # nothing new, or still sweeping past
            return None
        p = np.array(rows)
        p = p[(np.abs(p[:, 1]) < 0.6) & (p[:, 2] > p[:, 2].max() - 0.1)]
        self.used = max(r[2] for r in rows)
        middle = near if near is not None else (np.median(p[:, 0]) if len(p) else 0)
        p = p[np.abs(p[:, 0] - middle) < 0.35]
        if len(p) < 4 or np.ptp(p[:, 1]) < 0.1:
            return None
        for _ in range(3):
            slope, x = np.polyfit(p[:, 1], p[:, 0], 1)
            off = np.abs(p[:, 0] - slope * p[:, 1] - x)
            keep = off < max(0.03, 2.5 * np.median(off))
            if keep.all() or keep.sum() < 4:
                break
            p = p[keep]
        self.last = (float(p[:, 2].mean()), float(x), math.degrees(math.atan(slope)))
        return self.last

    def steady(self, seconds, near=None):
        """Stand still and average."""
        got, end = [], time.time() + seconds
        while time.time() < end or (len(got) < 4 and time.time() < end + 1.5):
            r = self.read(near)
            if r:
                got.append(r)
            time.sleep(0.01)
        if len(got) < 3:
            raise Stop("I can't see a wall ahead. Face a wall or another big flat thing")
        return float(np.median([g[1] for g in got])), float(np.median([g[2] for g in got]))


def check(ruler, lidar, wall, last_seen):
    """Raises Stop unless the way to the wall is known to be free."""
    now = time.time()
    ahead, _ = lidar.clearance(LANE)
    if ahead is None or now - max(lidar.stamp) > LIDAR_DEAD_S:
        raise Stop(LIDAR_GONE)
    if now - last_seen > LIDAR_LATE_S:
        raise Stop("the lidar lost sight of the wall")
    if ahead < wall - 0.35:
        raise Stop("something is %.2f m ahead, between the robot and the wall" % ahead)


def forward(wheels, ruler, lidar, bot, v, wall):
    """One run. Drives at v until steady for long enough or close to the wall, then stops."""
    walls, speeds, tilt0 = [], [], None
    t0 = seen = time.time()
    why = "done"
    try:
        while True:
            wheels.drive(v)
            now = time.time()
            r = ruler.read(wall)
            if r:
                seen, wall = r[0], r[1]
                walls.append(r[:2])
                tilt0 = r[2] if tilt0 is None else tilt0
                if abs(r[2] - tilt0) > VEER_DEG:
                    raise Stop("it veered %.0f degrees off its line" % (r[2] - tilt0))
            speeds.append((now, bot.get_motion_data()[0]))
            check(ruler, lidar, wall, seen)
            # where the wall is by now, not where it was when last measured
            if wall - v * (now - seen) <= room_needed(v):
                why = "ran out of room"
                break
            if now - t0 >= drive_time(v):
                break
            time.sleep(0.01)
    finally:
        wheels.drive(0)
    told = time.time()
    rest = []
    while time.time() < told + SETTLE_S:
        wheels.drive(0)
        r = ruler.read(wall)
        if r:
            wall = r[1]
            (rest if r[0] > told + SETTLE_S - 0.9 else walls).append(r[:2])
        speeds.append((time.time(), bot.get_motion_data()[0]))
        time.sleep(0.01)
    return dict(told_speed=v, t0=t0, told=told, end=why, walls=walls, rest=rest, speeds=speeds)


def work_out(run):
    """Adds the results to a run."""
    steady = np.array([w for w in run["walls"] if run["t0"] + START_S <= w[0] <= run["told"]])
    if len(steady) < 3 or len(run["rest"]) < 2:
        run["problem"] = "too short to measure"
        return run
    slope, at = np.polyfit(steady[:, 0] - run["told"], steady[:, 1], 1)
    rest = float(np.median([r[1] for r in run["rest"]]))
    run.update(speed=float(-slope), roll=float(at - rest), left=rest)
    wheel = np.array(run["speeds"])
    going = wheel[(wheel[:, 0] >= run["t0"] + START_S) & (wheel[:, 0] <= run["told"])]
    full = float(np.median(going[:, 1])) if len(going) else 0.0
    run["wheel_speed"] = full
    if full > 0.03:                             # the motor board does report speeds
        up = wheel[(wheel[:, 1] > 0.8 * full) & (wheel[:, 0] >= run["t0"])]
        run["start_s"] = float(up[0, 0] - run["t0"]) if len(up) else None
        after = wheel[wheel[:, 0] >= run["told"]]
        slowing, still = after[after[:, 1] < 0.8 * full], after[np.abs(after[:, 1]) < 0.02]
        run["react_s"] = float(slowing[0, 0] - run["told"]) if len(slowing) else None
        run["stop_s"] = float(still[0, 0] - run["told"]) if len(still) else None
    return run


def go_back(wheels, ruler, lidar, wall, home):
    """Backs up to the starting distance, turning square to the wall on the way."""
    seen, tilt, limit = time.time(), 0.0, time.time() + 4.0 + 2.5 * max(0.0, home - wall) / BACK_SPEED
    try:
        while wall < home - 0.02 and time.time() < limit:
            r = ruler.read(wall)
            if r:
                seen, wall, tilt = r
            _, behind = lidar.clearance(LANE)
            if behind is None:
                raise Stop(LIDAR_GONE)
            if time.time() - seen > LIDAR_LATE_S:
                raise Stop("the lidar lost sight of the wall")
            if behind < BACK_GAP:
                break
            turn = 0.0 if abs(tilt) < 1.0 else max(-0.3, min(0.3, -1.2 * math.radians(tilt)))
            wheels.drive(-BACK_SPEED, turn)
            time.sleep(0.02)
    finally:
        wheels.drive(0)
    return ruler.steady(1.2, wall)


def say(run):
    if "problem" in run:
        return "told %.2f m/s: %s (%s)" % (run["told_speed"], run["problem"], run["end"])
    s = "told %.2f m/s: really went %.2f m/s, rolled %.0f cm after the stop" % (run["told_speed"], run["speed"], 100 * run["roll"])
    if run.get("stop_s") is not None:
        s += ", standing still after %.2f s" % run["stop_s"]
    return s + " (%.2f m left to the wall)" % run["left"]


def summary(runs):
    good = [r for r in runs if "problem" not in r]
    if not good:
        return ["RESULT: nothing measured"]
    out = ["RESULT", "  told     really    share   wheels say   rolls on   still after"]
    for r in good:
        out.append("  %.2f     %.2f      %3.0f%%    %s         %3.0f cm     %s" % (
            r["told_speed"], r["speed"], 100 * r["speed"] / r["told_speed"],
            "%.2f" % r["wheel_speed"] if r["wheel_speed"] > 0.03 else " -- ", 100 * r["roll"],
            "%.2f s" % r["stop_s"] if r.get("stop_s") is not None else "--"))
    out.append("  This is only the robot's own rolling. The lidar needs up to 0.2 s more to notice something.")
    return out


def session(bot, lidar, speeds, runs, watchdog=True):
    """Adds each run to `runs`. When something is wrong it stands still and says why."""
    wheels, ruler = Wheels(bot, watchdog), Ruler(lidar)
    try:
        time.sleep(1.5)
        if not lidar.alive():
            raise Stop(LIDAR_GONE)
        home, tilt = ruler.steady(1.5)
        print("Wall %.2f m ahead, %.0f degrees off square. Battery %.1f V." % (home, tilt, bot.get_battery_voltage()), flush=True)
        if abs(tilt) > 15:
            raise Stop("turn the robot to face the wall squarely")
        for v in speeds:
            if home < room_for_run(v):
                print("Skipping %.2f m/s: needs %.1f m to the wall, there is %.1f m." % (
                    v, room_for_run(v), home), flush=True)
                continue
            for n in range(REPEATS):
                wall, _ = ruler.steady(0.8, home if n or runs else None)
                if wall < room_for_run(v) - 0.1:
                    raise Stop("it couldn't back up far enough to try again")
                check(ruler, lidar, wall, ruler.last[0])
                run = work_out(forward(wheels, ruler, lidar, bot, v, wall))
                runs.append(run)
                print("  " + say(run), flush=True)
                now, _ = ruler.steady(0.6, run["rest"][-1][1] if run["rest"] else None)
                go_back(wheels, ruler, lidar, now, home)
                if "problem" not in run and (run["speed"] > 1.3 * v or run["roll"] > 0.8 * (room_needed(v) - END_GAP)):
                    raise Stop("it went faster or rolled further than expected, so I won't try anything faster")
    except Stop as e:
        for _ in range(3):
            wheels.drive(0)
        print("STOPPED: %s." % e, flush=True)
    finally:
        for _ in range(3):
            bot.set_car_motion(0, 0, 0)


def look(lidar):
    """Doesn't touch the motors."""
    time.sleep(1.5)
    try:
        wall, tilt = Ruler(lidar).steady(2.0)
    except Stop as e:
        return print("%s." % e, flush=True)
    ahead, behind = lidar.clearance(LANE)
    print("Wall %.2f m ahead, %.0f degrees off square%s." % (wall, tilt, "" if abs(tilt) < 5 else " (turn the robot %s)" % ("right" if tilt > 0 else "left")))
    print("The way there is %s. Free behind: %s." % (
        "clear" if ahead is not None and ahead > wall - 0.35 else "NOT clear, something is %.2f m away" % (ahead or 0),
        "nothing seen" if behind is None or math.isinf(behind) else "%.2f m" % behind))
    print("Room for: " + (", ".join("%.2f" % v for v in SPEEDS if wall >= room_for_run(v)) or "none of the speeds")
          + " m/s. All of them need %.1f m." % max(room_for_run(v) for v in SPEEDS), flush=True)


def main():
    if not os.path.exists("/dev/rplidar"):
        return print("The robot can't find the lidar. Push its USB cable in firmly at both ends, then try again.")
    if sys.argv[1:] == ["look"]:
        from lidar import Lidar
        lidar = Lidar("/dev/rplidar", front_deg=0.0).start()
        try:
            return look(lidar)
        finally:
            lidar.stop()
    speeds = sorted(max(0.1, min(TOP, abs(float(a)))) for a in sys.argv[1:]) or list(SPEEDS)

    def quit_(*_):
        raise KeyboardInterrupt
    for s in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):        # Ctrl+C, connection dropped, asked to end
        signal.signal(s, quit_)

    from lidar import Lidar
    from Rosmaster_Lib import Rosmaster
    lidar = Lidar("/dev/rplidar", front_deg=0.0).start()
    bot = Rosmaster()
    runs = []
    try:
        bot.create_receive_threading()
        print("Driving starts in 5 seconds. Keep the way to the wall clear. Ctrl+C or a foot in front stops it.", flush=True)
        for _ in range(5):
            bot.set_beep(80)
            time.sleep(1)
        session(bot, lidar, speeds, runs)
        bot.set_beep(400)
        print("\n".join(summary(runs)), flush=True)
    except KeyboardInterrupt:
        bot.set_car_motion(0, 0, 0)
        print("Stopped.", flush=True)
    finally:
        for _ in range(3):
            bot.set_car_motion(0, 0, 0)
        lidar.stop()
        with open(SAVE, "w") as f:
            json.dump(runs, f)


if __name__ == "__main__":
    main()
