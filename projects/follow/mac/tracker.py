"""Keeps hold of one chosen person among several.

Where someone is, how far away and how they move decide first; looks only settle
who is who after people cross, overlap or come back into view. The camera's
colours are poor and it often sees nothing but legs, so:
  * looks are kept separately for "legs only" and "body in view", and like is
    compared with like whenever possible;
  * everyone else in view is learned too: "more like the target than like the
    others" is far more reliable than "looks like the target";
  * looks alone never make someone the target. It takes unbroken movement from the
    moment they were chosen, or image similarity AND the VLM agreeing;
  * close up, often only the outline of a leg is found ("part"): that says where someone is, never who;
  * when the person finder misses someone, depth and lidar carry them for a while.

Positions are metres on the floor: x ahead of the robot, y to its left, turned by
`yaw` (radians, left positive) so that the robot's own turning cancels out.
Nothing here touches the robot, the network or the models.
"""
import math

import numpy as np

FOCAL_PX, CENTRE_PX, WIDTH_PX = 600.0, 320.0, 640
MAX_SPEED = 3.0             # m/s, how fast a person can plausibly move
NEW_AFTER = 3               # sightings before a new track is taken seriously
COAST_S = 0.7               # keep the last position this long after losing sight
FORGET_S = 1.5              # drop a track unseen for this long
BRIDGE_S = 1.5              # the lidar may carry a track this long without the person finder
CLEAR = 0.5                 # two people are told apart by movement if swapping them fits this much worse
# The target leaves the picture just as someone else appears close by, and their track passes to the
# wrong person. Any of these gives it away: a gap (s), a jump sideways or in distance (m), or looking
# very unlike all of the last half second, unless they are in exactly the same place: two people
# can't be. Looking like that half second again, twice within a second, clears them: in rec-130221
# the same person was within 0.40 of it in 83% of pictures, the other person in 1%.
HANDOVER, SAME_LOOK = (0.25, 0.12, 0.25, 0.55), 0.40
TOO_NEAR = 0.7              # m: someone who turns up this near the target may be its other leg, so nothing is learned from it
LEG_WIDE = 0.25             # m, something narrower than this is one leg
STRIDE = 0.5                # m, one person's two legs are at most this far apart
HANDOVER_PART = (0.25, 0.35, 0.45)      # the same for legs, without looks: one leg or the other may be found
COMPANY_S = 60.0            # someone else seen this lately may still be about
# Someone walking out past the edge of the picture can slide out in front of another person standing there, so
# gradually that even the looks of the last half second are already the other person's (seen live 2026-12-31).
STOOD_S, STOOD = 20.0, 0.4  # someone else last seen this lately, this near (m): only the VLM can clear it
HIDING_S = 0.5              # someone who vanished behind another counts as "still there" this long
SURE, MAYBE = 2.0, 0.5      # belief needed to be treated as the target / worth turning towards
# Nearer than CLOSE to a trusted look, and LEAD nearer than to anyone else known: in two runs with four people
# (2026-12-31) nobody but the target ever was. CLOSE_N such pictures in a row, half a second, make sure.
CLOSE, LEAD, CLOSE_N = 0.50, 0.12, 8
UNLIKE = 0.78               # further off than this is somebody else, unless the VLM says otherwise
VLM_ALONE = 1.3             # live, the right person scored 1.1 to 2.1, somebody else up to 1.1
UNCLEAR = 0.68              # up to here it may still be them: then the VLM decides
# A track can slide from the target onto somebody else without a visible break. So even while sure, every look is held
# against the pinned ones. Looks nearer to someone else we know are `odd`: not learned yet, and after ODD_N of them the
# VLM is asked, twice. Only it can put the track in doubt: looks alone did that far too often with real pictures. If it
# says all is well, the odd looks are learned and the question rests for STRAY_REST pictures.
STRAY, ODD_N, STRAY_REST = 0.05, 2, 15
PICTURES_MAX, SWAP = 12, 0.10
LOOKS_MAX = 14              # remembered looks per person and kind (legs / body)
VLM_AUDIT_S = 2.0           # recheck the target this often even when all seems well


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(a):
    """The same angle between -pi and pi. The robot may have turned round any number of times."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def overlap(a, b):
    """Shared area as a fraction of the smaller box."""
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    return w * h / float(min((a[2] - a[0]) * (a[3] - a[1]), (b[2] - b[0]) * (b[3] - b[1])))


def legs_only(box, z):
    """Is the top of this person out of the picture? (box touches the top edge and
    what is visible is less than about a body's height)"""
    return box[1] <= 3 and (z is None or (box[3] - box[1]) * z / FOCAL_PX < 0.95)


def box_distance(depth, box):
    """Metres to the person in a box: the near surface in its middle, or None."""
    x1, y1, x2, y2 = [int(v) for v in box]
    mx, my = (x2 - x1) // 5, (y2 - y1) // 8
    mid = depth[max(0, y1 + my):y2 - my:3, max(0, x1 + mx):x2 - mx:3]
    v = mid[mid > 0]
    if mid.size == 0 or v.size < max(12, 0.08 * mid.size):
        return None
    return float(np.percentile(v, 30)) / 1000.0


def lidar_things(scan, front):
    """Leg-sized things in one scan {lidar degree: metres}: list of (x, y)."""
    pts = []
    for k in sorted(int(k) for k in scan):
        d = scan.get(k, scan.get(str(k)))
        a = math.radians(front - k)
        pts.append((d * math.cos(a), d * math.sin(a), k))
    groups = []
    for p in pts:
        if groups and p[2] - groups[-1][-1][2] <= 3 and math.hypot(p[0] - groups[-1][-1][0], p[1] - groups[-1][-1][1]) < 0.15:
            groups[-1].append(p)
        else:
            groups.append([p])
    out = []
    for g in groups:
        if math.hypot(g[0][0] - g[-1][0], g[0][1] - g[-1][1]) < 0.45 and (len(g) > 1 or math.hypot(g[0][0], g[0][1]) > 2.0):
            out.append((sum(p[0] for p in g) / len(g), sum(p[1] for p in g) / len(g)))
    return out


class Scenery(object):
    """Lidar things that stay put are furniture and walls, not people. Remembers how
    long each 15 cm patch of floor has been occupied without a person being there."""

    def __init__(self):
        self.patch = {}

    @staticmethod
    def _key(p):
        return int(math.floor(p[0] / 0.15)), int(math.floor(p[1] / 0.15))

    def look(self, t, things, people):
        for p in things:
            if any(math.hypot(p[0] - x, p[1] - y) < 0.35 for x, y in people):
                continue
            first, last = self.patch.get(self._key(p), (t, t))
            self.patch[self._key(p)] = (first if t - last < 1.0 else t, t)

    def is_fixed(self, t, p):
        i, j = self._key(p)
        for a in (i - 1, i, i + 1):
            for b in (j - 1, j, j + 1):
                first, last = self.patch.get((a, b), (t, t))
                if last - first > 0.8 and t - last < 20.0:
                    return True
        return False


class Looks(object):
    """What someone has looked like so far, legs and body kept apart."""

    def __init__(self):
        self.seen = {True: [], False: []}
        self.pictures = []                          # (look, ref) of clearly different views, to show the VLM
        self.trusted = []                           # see pin()
        self.shown = []                             # see show()

    def pin(self, print_, legs, ref, past):
        """The person as chosen: kept for good. Everything seen of them without a break up to then is trusted too."""
        self.trusted = [(print_, legs)] + [(p, k) for k in (True, False) for p in past.seen[k]]
        self.pinned = len(self.trusted)
        self.pictures = [(print_, ref)] * (ref is not None) + [q for q in self.pictures if q[1] is not ref]

    def trust(self, print_, legs):
        """A new look joins the trusted ones only if it is CLOSE to one of them, which no stranger has been."""
        d = self.off(print_)
        if d is not None and 0.25 < d < CLOSE:
            self.trusted.append((print_, legs))
            if len(self.trusted) > self.pinned + 30:
                del self.trusted[self.pinned]

    def off(self, print_, legs=None):
        """How unlike the nearest trusted look (of the same kind of view, if `legs` is given), or None."""
        near = [float(np.linalg.norm(print_ - p)) for p, k in self.trusted if legs is None or k == legs]
        return min(near) if near else None

    def nearest_kind(self, print_, legs):
        return min((float(np.linalg.norm(print_ - p)) for p in self.seen[legs]), default=None)

    def add(self, print_, legs, ref=None):
        s = self.seen[legs]
        if ref is not None and (not self.pictures or min(np.linalg.norm(print_ - p) for p, _ in self.pictures) > 0.33):
            self.pictures.append((print_, ref))
            if len(self.pictures) > PICTURES_MAX:
                del self.pictures[1]                # the first stays: for the target it is the one that was chosen
        if not s or min(np.linalg.norm(print_ - p) for p in s) > 0.33:
            s.append(print_)
            if len(s) > LOOKS_MAX:
                del s[1]                    # keep the very first look, drop the oldest after it

    def nearest(self, print_):
        """How unlike the most similar look of either kind, or None."""
        both = self.seen[True] + self.seen[False]
        return min(float(np.linalg.norm(print_ - p)) for p in both) if both else None

    def distance(self, print_, legs):
        """(how unlike, was the same kind of view available); None if nothing is known."""
        for kind in (legs, not legs):
            if self.seen[kind]:
                return min(float(np.linalg.norm(print_ - p)) for p in self.seen[kind]), kind == legs
        return None

    def learn_from(self, other):
        for legs in (True, False):
            for p in other.seen[legs]:
                self.add(p, legs)
        self.pictures = (self.pictures + other.pictures)[:PICTURES_MAX]

    def show(self, print_, pinned):
        """2 pictures for the VLM: the ones most like the person in doubt. For the target (pinned) the first is always the
        one that was chosen. For the others this brings up whoever could be confused with them."""
        far = lambda q: float(np.linalg.norm(print_ - q[0]))
        near = (self.pictures[:pinned] + sorted(self.pictures[pinned:], key=far))[:2]
        # New pictures make a question take 1 s instead of 0.3, so change them only for a clearly better match.
        old = self.shown
        if len(old) != len(near) or pinned and old[0][1] is not near[0][1] or min(map(far, old[pinned:]), default=0) > min(map(far, near[pinned:]), default=0) + SWAP:
            self.shown = near
        return [r for _, r in self.shown]


class Track(object):
    def __init__(self, tid, t, det):
        self.id, self.born = tid, t
        self.vx = self.vy = 0.0
        self.x, self.y, self.t = det["x"], det["y"], t
        self.seen_t = t                 # last time the person finder saw them
        self.hits = 0
        self.belief = 0.0               # > SURE: this is the target. < -SURE: this is someone else
        self.look = 0.0                 # running evidence from similarity, for (+) or against (-)
        self.vlm = 0.0                  # the same from the VLM
        self.vlm_t, self.vlm_n = -9.0, 0        # when last asked, how many answers since in doubt
        self.touching = False
        self.unbroken = False           # followed without doubt since it was last known who this is
        self.mixed = {}                 # ids of those they may have been swapped with, and
        self.leaned = 0.0               # the highest belief among them and this one at that moment
        self.how = "seen"
        self.recent = []                # the last half second of looks, while it is known who this is
        self.before = None              # (when, belief, recent, good matches) while a hand-over is suspected
        self.close_n, self.off = 0, None    # pictures in a row that were CLOSE to the target; how unlike it lately
        self.odd = []                   # looks not learned yet, see _who
        self.strays, self.second = 0, None      # looks in a row nearer to somebody else; the VLM's answers since
        self.past = Looks()             # their looks since they could last have been mixed up with anyone
        self.take(t, det)

    def take(self, t, det):
        self.box, self.legs, self.print, self.z, self.ref = det["box"], det["legs"], det["print"], det["z"], det["ref"]
        self.part = det["part"]
        self.move(t, det["x"], det["y"], 0.55 if det["z"] else 0.3)
        self.hits += 1
        self.seen_t, self.how = t, "seen"

    def move(self, t, x, y, gain):
        dt = t - self.t
        if dt > 0:
            px, py = self.at(t)
            self.vx = clamp(self.vx + 0.35 * gain * (x - px) / dt, -MAX_SPEED, MAX_SPEED)
            self.vy = clamp(self.vy + 0.35 * gain * (y - py) / dt, -MAX_SPEED, MAX_SPEED)
            self.x, self.y, self.t = px + gain * (x - px), py + gain * (y - py), t

    def at(self, t):
        dt = min(t - self.t, COAST_S)
        return self.x + self.vx * dt, self.y + self.vy * dt


class Tracker(object):
    def __init__(self, lidar_front):
        """lidar_front: the lidar degree that points straight ahead, from lidar_align.py"""
        self.lidar_front = lidar_front
        self.tracks, self.next_id = [], 1
        self.target, self.others = Looks(), Looks()
        self.chosen = False
        self.last = None                # (time, x, y, vx, vy) of the target when last held
        self.asking = None              # track id the VLM is busy with
        self.events = []
        self.scenery = Scenery()
        self.most_others = 0            # most people seen at once who are certainly not the target
        self.stood = {}                 # track id -> (t, x, y): where others, certainly not the target, were last seen
        self.company_t = -1e9           # when anyone besides the target was last seen
        self.holder = None              # id of the track that currently is the target
        self.where = None               # where the robot was at the last picture

    # ---- choosing ----
    def choose(self, box):
        """Follow the person whose box this is. Everyone else in view is "someone else"."""
        if not self.tracks:
            return False
        best = max(self.tracks, key=lambda k: overlap(k.box, box))
        if overlap(best.box, box) < 0.4:
            return False
        self.target, self.others, self.chosen = Looks(), Looks(), True
        for k in self.tracks:
            k.belief = 3.0 if k is best else -3.0
            k.unbroken = True
            k.look = k.vlm = 0.0
            k.past.add(k.print, k.legs, k.ref)
            (self.target if k is best else self.others).learn_from(k.past)
            k.close_n, k.off, k.strays, k.second = 0, None, 0, None
        self.target.pin(best.print, best.legs, best.ref, best.past)
        self.holder = best.id
        return True

    @property
    def knows_others(self):
        """False after choosing someone who was alone in view: until somebody else has been seen
        too, nobody can be recognised again, because a stranger looks as similar as the target."""
        return any(self.others.seen.values())

    # ---- one camera frame ----
    def update(self, t, people, depth=None, scan=None, yaw=0.0, where=(0.0, 0.0)):
        """people: from PeopleFinder. yaw, where: the robot's heading and position in the room.
        Returns a dict for the control loop, see report()."""
        self._drove(where)
        dets = []
        for p in people:
            box = p["box"]
            z = box_distance(depth, box) if depth is not None else None
            if p["outline"] < 0.02 and p["conf"] < 0.62 and z is None:
                continue                                    # furniture that only looks like legs
            x, y = self._floor(box, z, yaw)
            dets.append(dict(box=box, z=z, x=x, y=y, print=p["print"], legs=legs_only(box, z), guess=z is None, ref=p.get("ref"),
                             part=bool(p.get("part"))))
        self.tracks = [k for k in self.tracks if t - k.t < FORGET_S]      # after a stall nobody is where they were
        dets = self._legs(t, dets)
        self._assign(t, dets, yaw)
        self._bridge(t, scan, yaw)
        self.tracks = [k for k in self.tracks if t - k.t < FORGET_S and t - k.seen_t < BRIDGE_S + 0.3 and not (k.hits < NEW_AFTER and t - k.seen_t > 0.3)]
        self._crossings(t)
        if self.chosen:
            self._who(t)
            for k in self.tracks:
                if k.seen_t == t and k.belief <= -SURE and k.unbroken and not k.part and not k.touching and k.z:
                    self.stood[k.id] = t, k.x, k.y
            self.stood = {i: q for i, q in self.stood.items() if t - q[0] < STOOD_S}
            # Someone who turns up alone while the target is gone is most likely the target coming back.
            here = [k for k in self.tracks if k.seen_t == t and k.hits >= NEW_AFTER and not k.part]
            if any(k.belief <= -SURE or any(math.hypot(k.x - o.x, k.y - o.y) > TOO_NEAR for o in here) for k in here):
                self.company_t = t
        for k in self.tracks:                               # watch everyone, so that a choice starts with many looks
            if k.seen_t == t and not k.touching and not k.part and (k.unbroken or not self.chosen):
                k.past.add(k.print, k.legs, k.ref)
        return self.report(t, yaw)

    def _drove(self, where):
        """Everything is measured from the robot, along the room's axes: when it drives, what it remembers moves the other way."""
        if self.where is not None:
            dx, dy = where[0] - self.where[0], where[1] - self.where[1]
            for k in self.tracks:
                k.x, k.y = k.x - dx, k.y - dy
            if self.last:
                self.last = (self.last[0], self.last[1] - dx, self.last[2] - dy) + self.last[3:]
            self.stood = {i: (q[0], q[1] - dx, q[2] - dy) for i, q in self.stood.items()}
        self.where = tuple(where)

    def _legs(self, t, dets):
        """One person, one detection: drop a box around one leg inside the box around both, and pieces of
        outline of someone already found, and join two single legs that stand a stride apart."""
        size = lambda d: (d["box"][2] - d["box"][0]) * (d["box"][3] - d["box"][1])
        apart = lambda a, b: math.hypot(a["x"] - b["x"], a["y"] - b["y"])
        twin = lambda d, o: (size(o) > size(d) and overlap(o["box"], d["box"]) > 0.85 and (d["legs"] or d["part"])
                             and (not o["z"] or not d["z"] or abs(o["z"] - d["z"]) < 0.25))
        # One leg's width. At the edge of the picture a whole person can look that narrow: then it is
        # only a leg very close up, with nobody else about.
        alone = self.alone(t)
        whole = lambda d: (d["box"][0] > 4 and d["box"][2] < WIDTH_PX - 4) or (alone and (d["z"] or 0.6) < 0.8)
        leg = lambda d: d["part"] or (d["legs"] and whole(d)
                                      and (d["box"][2] - d["box"][0]) * (d["z"] or 0.6) / FOCAL_PX < LEG_WIDE)
        dets = [d for d in dets if not (leg(d) and any(twin(d, o) for o in dets))]
        out = [d for d in dets if not leg(d)]
        parts = [d for d in dets if leg(d) and not (d["part"] and any(apart(d, o) < STRIDE for o in out))]
        people = [k.at(t) for k in self.tracks if k.hits >= NEW_AFTER]
        joined = []
        for d in sorted(parts, key=lambda d: d["box"][0]):
            for o in joined:
                x, y = (d["x"] + o["x"]) / 2.0, (d["y"] + o["y"]) / 2.0
                if apart(d, o) < STRIDE and sum(math.hypot(x - p[0], y - p[1]) < 0.6 for p in people) < 2:
                    a, b = o["box"], d["box"]
                    if (b[2] - b[0]) * (b[3] - b[1]) > (a[2] - a[0]) * (a[3] - a[1]):
                        o["print"] = d["print"]
                    o.update(part=True, box=[min(a[0], b[0]), min(a[1], b[1]), max(a[2], b[2]), max(a[3], b[3])], x=x, y=y,
                             z=min(o["z"], d["z"]) if o["z"] and d["z"] else o["z"] or d["z"])
                    break
            else:
                joined.append(d)
        return out + joined

    @staticmethod
    def _floor(box, z, yaw):
        if z is None:                                       # too close or too dark for depth: guess from the box
            z = 0.6 if box[3] - box[1] > 400 else 1.2
        a = math.atan((CENTRE_PX - (box[0] + box[2]) / 2.0) / FOCAL_PX) + yaw
        return z * math.cos(a), z * math.sin(a)

    def _assign(self, t, dets, yaw):
        pairs = []
        for k in self.tracks:
            px, py = k.at(t)
            reach = 0.45 + MAX_SPEED * min(t - k.t, 0.5) * 0.6
            pa = math.atan2(py, px)
            for i, d in enumerate(dets):
                da = abs(wrap(pa - math.atan2(d["y"], d["x"]))) * max(0.5, math.hypot(px, py))   # sideways, metres
                dr = abs(math.hypot(px, py) - math.hypot(d["x"], d["y"]))                  # nearer / further
                gap = math.hypot(da, dr * (0.25 if d["guess"] else 0.7))
                if gap > reach:
                    continue
                unlike = 0.5 if d["part"] or k.part else float(np.linalg.norm(k.print - d["print"]))
                pairs.append((gap / reach + 0.6 * unlike - 0.5 * overlap(k.box, d["box"]), k.id, i))
        pairs.sort()
        used_k, used_d, by_id = {}, set(), {k.id: k for k in self.tracks}
        cost = {(kid, i): c for c, kid, i in pairs}
        for _, kid, i in pairs:
            if kid not in used_k and i not in used_d:
                used_k[kid] = i
                used_d.add(i)
        held = [(kid, i) for kid, i in used_k.items() if by_id[kid].hits >= NEW_AFTER]
        for n, (ka, ia) in enumerate(held):                 # would swapping two people fit nearly as well?
            for kb, ib in held[n + 1:]:
                if (ka, ib) in cost and (kb, ia) in cost:
                    if cost[ka, ib] + cost[kb, ia] - cost[ka, ia] - cost[kb, ib] < CLEAR:
                        self._doubt(by_id[ka], by_id[kb])
        for kid, i in used_k.items():
            k, d = by_id[kid], dets[i]
            if k.unbroken and self.knows_others:
                px, py = k.at(t)
                side = abs(wrap(math.atan2(py, px) - math.atan2(d["y"], d["x"]))) * max(0.5, math.hypot(px, py))
                far = abs(math.hypot(px, py) - math.hypot(d["x"], d["y"])) if d["z"] and k.z else 0.0
                same_place = d["z"] and k.z and side < 0.05 and far < 0.10 and t - k.seen_t < 0.12
                legs = d["part"] or k.part
                theirs = any(i != k.id and math.hypot(q[1] - d["x"], q[2] - d["y"]) < STOOD for i, q in self.stood.items())
                gap, aside, off = HANDOVER_PART if legs and not theirs else HANDOVER[:3]
                if (t - k.seen_t > gap or side > aside or far > off
                        or (not legs and self._unlike(k.recent, d) > HANDOVER[3] and not same_place)):
                    k.before = [t, k.belief, k.recent, 0]
                    k.unbroken, k.recent, k.vlm_n, k.past, k.odd = False, [], 0, Looks(), []
                    k.belief = clamp(k.belief, -1.5, 1.5)           # below SURE: turn towards them, don't drive
            if k.before and not d["part"]:
                if any(i != k.id and math.hypot(q[1] - d["x"], q[2] - d["y"]) < STOOD for i, q in self.stood.items()):
                    k.before[3] = -99                       # somebody else stood just there
                k.before[3] += self._unlike(k.before[2], d) < SAME_LOOK
                if k.before[3] >= 2 and not k.mixed:
                    k.belief, k.recent, k.unbroken, k.before = k.before[1], k.before[2], True, None
                elif t - k.before[0] > 1.0 or k.mixed or k.unbroken:
                    k.before = None
            k.take(t, d)
            if k.unbroken and not d["part"]:
                k.recent = k.recent[-7:] + [d["print"]]
        for i, d in enumerate(dets):
            if i not in used_d and not (d["part"] and any(math.hypot(d["x"] - k.x, d["y"] - k.y) < 0.7 for k in self.tracks)):
                self.tracks.append(Track(self.next_id, t, d))
                self.next_id += 1

    @staticmethod
    def _unlike(looks, det):
        return min(float(np.linalg.norm(p - det["print"])) for p in looks) if looks else 0.0

    def _bridge(self, t, scan, yaw):
        """Carry tracks the person finder missed with leg-sized things from the lidar."""
        lost = [k for k in self.tracks if k.seen_t < t and k.hits >= NEW_AFTER and t - k.seen_t < BRIDGE_S]
        if not scan:
            return
        c, s = math.cos(yaw), math.sin(yaw)
        things = [(x * c - y * s, x * s + y * c) for x, y in lidar_things(scan, self.lidar_front)]
        rx, ry = self.where                                 # furniture stays put in the room, not beside the robot
        room = lambda p: (p[0] + rx, p[1] + ry)
        self.scenery.look(t, [room(p) for p in things], [room(k.at(t)) for k in self.tracks])
        things = [p for p in things if not self.scenery.is_fixed(t, room(p))]
        things = [p for p in things if not any(k.seen_t == t and math.hypot(p[0] - k.x, p[1] - k.y) < 0.4 for k in self.tracks)]
        for k in lost:
            px, py = k.at(t)
            near = sorted((math.hypot(p[0] - px, p[1] - py), p) for p in things)
            if near and near[0][0] < 0.45:
                k.move(t, near[0][1][0], near[0][1][1], 0.35)
                k.how = "lidar"

    def _crossings(self, t):
        """Someone hidden behind another may come out as either: looks must confirm who is who."""
        now = [k for k in self.tracks if k.hits >= NEW_AFTER]
        for k in now:
            k.touching = False
        for i, a in enumerate(now):
            for b in now[i + 1:]:
                if overlap(a.box, b.box) < 0.3:
                    continue
                if a.seen_t == b.seen_t == t:
                    if overlap(a.box, b.box) > 0.5:             # the crop shows both: useless for looks
                        a.touching = b.touching = True
                elif max(a.seen_t, b.seen_t) == t and t - min(a.seen_t, b.seen_t) < HIDING_S:
                    (a if a.seen_t == t else b).touching = True         # one has gone behind the other
                    self._doubt(a, b)

    @staticmethod
    def _doubt(a, b):
        """Known until a moment ago: keep leaning that way, but have it confirmed again."""
        if a.unbroken or b.unbroken:
            if not a.mixed and not b.mixed:
                a.leaned = b.leaned = 0.0
            a.leaned = b.leaned = max(a.belief, b.belief, a.leaned, b.leaned)
            a.mixed[b.id] = b.mixed[a.id] = True
        for k in (a, b):
            k.unbroken, k.vlm_n, k.past = False, 0, Looks()
            k.belief = clamp(k.belief, -2.2, 2.2)

    def _who(self, t):
        for k in self.tracks:
            if k.seen_t != t or k.touching:
                continue
            if k.part:                                      # a leg says where, not who
                if k.unbroken:
                    k.belief += 0.1 * (math.copysign(3.0, k.belief) - k.belief)
                continue
            a, b = self.target.distance(k.print, k.legs), self.others.distance(k.print, k.legs)
            if a and b:
                # Legs against body says little. But when one of them was only ever seen close up and the other only
                # further off, comparing everything still tells people apart: 49 of 50 right, 2 of 102 wrong (2026-12-31).
                lead = b[0] - a[0] if a[1] == b[1] else self.others.nearest(k.print) - self.target.nearest(k.print)
                k.look = 0.85 * k.look + 0.15 * clamp(lead * 8.0, -1.5, 1.5)
                off, them = self.target.off(k.print), self.others.nearest(k.print)
                k.off = off if k.off is None else 0.8 * k.off + 0.2 * off
                k.close_n = k.close_n + 1 if off < CLOSE and them - off > LEAD else 0
                mine, theirs = self.target.off(k.print, k.legs), self.others.nearest_kind(k.print, k.legs)
                if k.strays < 0 or mine is not None and theirs is not None and mine - theirs > STRAY:   # like with like
                    k.strays += 1
                else:
                    k.strays = 0 if k.close_n else max(0, k.strays - 1)
            if k.unbroken:
                # Nobody came near since it was known who this is. Only both kinds of
                # evidence together, strongly, may overrule that.
                if k.belief > 0 and len(k.odd) >= ODD_N and k.second is None:
                    k.second = []
                if k.second is not None and len(k.second) >= 2:
                    says, k.second = sum(k.second) / len(k.second), None
                    if says < 0:
                        k.unbroken, k.belief, k.look, k.before = False, min(k.belief, 1.0), 0.0, None
                        k.strays, k.vlm, k.vlm_n, k.past, k.odd = 0, says, 1, Looks(), []
                        self.events.append((t, "track %d now looks more like somebody else" % k.id))
                    else:
                        k.strays = -STRAY_REST
                elif k.belief > 0 and k.look < -0.6 and k.vlm < -1.0:
                    k.unbroken = False
                    self.events.append((t, "track %d no longer looks like the target" % k.id))
                else:
                    k.belief += 0.1 * (math.copysign(3.0, k.belief) - k.belief)
        # Whoever turns up beside the target, and never got close enough to be mixed up, is someone else.
        held = next((k for k in self.tracks if k.id == self.holder and k.unbroken and k.belief >= SURE
                     and k.seen_t == t and not k.touching), None)
        for k in self.tracks:
            if (held and k is not held and k.seen_t == t and k.hits >= NEW_AFTER and not k.unbroken and not k.mixed
                    and not k.part and not k.touching and overlap(k.box, held.box) < 0.1
                    and math.hypot(k.x - held.x, k.y - held.y) > TOO_NEAR):
                k.belief, k.unbroken = -3.0, True
        # People in doubt who are in view together are compared with each other: "which of
        # these is more like the target" is right far more often than judging one alone.
        doubt = [k for k in self.tracks if k.seen_t == t and not k.touching and not k.unbroken and k.hits >= NEW_AFTER]
        known = sum(k.seen_t == t and k.unbroken and k.belief < -SURE for k in self.tracks)
        self.most_others = max(self.most_others, known)
        for k in doubt:
            rest = [o for o in doubt if o is not k]
            look = k.look - (max(o.look for o in rest) if rest else 0.0)
            vlm = k.vlm - (max(o.vlm for o in rest) if rest and all(o.vlm_n for o in rest) else 0.0)
            want = clamp(2.0 * look, -1.5, 1.5) + clamp(1.2 * vlm, -1.7, 1.7) * (k.vlm_n > 0)
            if look * vlm <= 0 or not k.vlm_n:
                want = clamp(want, -1.2, 1.2)               # one kind of evidence alone is never enough
            if known and known == self.most_others and k.vlm > -0.5 and k.look > 0.1 and (k.off or 9.0) < 0.6:
                want = max(want, 0.8)       # everyone else we know is standing elsewhere: worth turning towards
            if k.look < 0 and (k.off or 9.0) > UNCLEAR:
                want = min(want, 1.2)       # less unlike the target than the others in view isn't enough: the target may be hidden
            if k.close_n >= CLOSE_N and k.vlm > -0.8 and not any(o.close_n >= CLOSE_N for o in rest):
                want = 3.0
            elif k.off is not None and k.off < UNCLEAR and k.look > 0.3 and k.vlm_n >= 2 and k.vlm > 0.4:
                want = 3.0                          # a fair likeness: the VLM decides
            elif k.vlm_n >= 3 and k.vlm > VLM_ALONE and k.look > -0.6 and (k.off or 9.0) < UNLIKE:
                want = 3.0                          # too close up to look alike, but the VLM keeps saying so
            k.belief += 0.25 * (want - k.belief)
            if abs(k.belief) > SURE and (k.vlm_n >= 2 or k.close_n >= CLOSE_N):
                k.unbroken = True
                k.mixed = {}
        # Two people mixed up with each other: knowing one tells who the other is. If a third
        # was involved who has since gone, the VLM must lean the same way.
        for o in [k for k in doubt if not k.unbroken]:
            left = [k for k in self.tracks if k.id in o.mixed]
            if (len(left) == 1 and left[0].seen_t == t and left[0].unbroken and left[0].belief < -SURE and o.leaned > 0
                    and (len(o.mixed) == 1 or (o.vlm_n >= 2 and o.vlm > 0.2))):
                o.belief, o.unbroken, o.mixed = 2.2, True, {}
                self.events.append((t, "track %d must be the target: track %d is not" % (o.id, left[0].id)))
        sure = [k for k in self.tracks if k.belief >= SURE and k.hits >= NEW_AFTER]
        best = max(sure, key=lambda k: (k.unbroken, k.id == self.holder, k.belief)) if sure else None
        for k in self.tracks:                               # there is only one target
            if best is not None and k is not best and k.belief > 0:
                k.belief, k.unbroken = min(k.belief, 1.0), False
        if best is not None:
            if best.id != self.holder:
                self.events.append((t, "target is now track %d (look %.2f, vlm %.2f)" % (best.id, best.look, best.vlm)))
                self.holder = best.id
            self.last = (t, best.x, best.y, best.vx, best.vy) if best.t == t else self.last
        for k in self.tracks:                               # learn only from people we are certain about
            if k.seen_t == t and k.unbroken and not k.touching and not k.part and abs(k.belief) > 2.6:
                if k.belief < 0:
                    self.others.add(k.print, k.legs, k.ref)
                    continue
                k.odd = (k.odd + [(k.print, k.legs, k.ref)])[-10:]
                if k.strays <= 0:                           # odd looks wait until the doubt has passed
                    for p, legs, ref in k.odd:
                        self.target.add(p, legs, ref)
                        self.target.trust(p, legs)
                    k.odd = []

    # ---- the VLM ----
    def question(self, t):
        """Track the VLM should look at next, or None. Call answer() when it is done."""
        if not self.chosen or self.asking is not None:
            return None
        ready = [k for k in self.tracks if k.seen_t == t and k.hits >= NEW_AFTER and not k.touching]
        open_ = [k for k in ready if (not k.unbroken or k.second is not None) and t - k.vlm_t > 0.3]
        if open_:
            k = min(open_, key=lambda k: k.vlm_t)
        else:
            old = [k for k in ready if k.belief >= SURE and not k.part and t - k.vlm_t > VLM_AUDIT_S]
            if not old:
                return None
            k = old[0]
        self.asking, k.vlm_t = k.id, t
        return k

    def answer(self, tid, score):
        """score > 0: more like the target than like the others. About -2 .. 2."""
        self.asking = None
        for k in self.tracks:
            if k.id == tid:
                k.vlm = clamp(score, -2.0, 2.0) if not k.vlm_n else 0.5 * k.vlm + 0.5 * clamp(score, -2.0, 2.0)
                k.vlm_n += 1
                if k.second is not None:
                    k.second.append(score)

    def alone(self, t):
        """Nobody but the target seen lately. Only then may the robot swing round quickly: in simulation
        a quick turn with others about let the track pass to the wrong person far more often."""
        return t - self.company_t > COMPANY_S

    # ---- for the control loop ----
    def report(self, t, yaw=0.0):
        """state: idle      nobody chosen
                  follow    sure who and where: may drive
                  carried   the person finder lost them, lidar still has them: turn only
                  coast     just gone: keep turning the way they went
                  check     someone who may be the target: turn towards them, don't drive
                  search    gone: `bearing` is where they were heading"""
        if not self.chosen:
            return dict(state="idle", track=None, bearing=None, dist=None)
        k = next((k for k in self.tracks if k.id == self.holder and k.belief >= SURE), None)
        if k is not None and t - k.t < COAST_S:
            state = "follow" if t - k.seen_t < 0.2 else "carried" if k.how == "lidar" and k.t == t else "coast"
            x, y = k.at(t)
            return dict(state=state, track=k, bearing=wrap(math.atan2(y, x) - yaw), dist=math.hypot(x, y))
        maybe = [k for k in self.tracks if k.belief >= MAYBE and k.seen_t == t and k.hits >= NEW_AFTER
                 and (k.off is None or k.off < UNLIKE or k.vlm > 0.5)]
        if maybe:
            k = max(maybe, key=lambda k: k.belief)
            return dict(state="check", track=k, bearing=wrap(math.atan2(k.y, k.x) - yaw), dist=math.hypot(k.x, k.y))
        if self.last is None:
            return dict(state="search", track=None, bearing=0.0, dist=None)
        t0, x, y, vx, vy = self.last
        return dict(state="search", track=None, bearing=wrap(math.atan2(y + vy * 0.7, x + vx * 0.7) - yaw), dist=None)
