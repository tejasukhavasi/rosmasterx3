#!/usr/bin/env python3
"""Runs ON THE MAC. Plays a recording from tools/pi.sh record through the tracker
and, if the recording has labels.json, counts right and wrong.

    .venv/bin/python projects/follow/mac/replay.py pi_reports/rec-130221 "the person in the pink t-shirt" --truth A
    options: --start SECONDS   choose the person at this time instead of the beginning
             --grey            throw the colours away first
             --no-vlm          similarity only        --video out.mp4   draw what it did

The VLM's answers are applied late, by the time it really needs.
"""
import argparse
import fcntl
import hashlib
import io
import json
import os
import pickle
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_align import for_recording           # noqa: E402
from people_finder import PeopleFinder          # noqa: E402
from tracker import Tracker, overlap            # noqa: E402

CHECK_S = 0.30          # one comparison of one crop, asked both ways round


def iou(a, b):
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    i = max(0, w) * max(0, h)
    return i / float((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i)


class Recording(object):
    def __init__(self, path, grey):
        self.path, self.grey = path, grey
        self.meta = json.load(open(path + "/meta.json"))
        cache = path + "/people-parts%s.pkl" % ("-grey" if grey else "")
        if os.path.exists(cache):
            self.people = pickle.load(open(cache, "rb"))
        else:
            f = PeopleFinder()
            self.people = [f.find(self.jpeg(m["n"])) for m in self.meta]
            f.close()
            pickle.dump(self.people, open(cache, "wb"))
        self.front, agree, rival = for_recording(path)
        if agree < rival + 0.1:
            print("Warning: not sure which way the lidar points (%d degrees: %.0f%% against %.0f%%)" % (self.front, 100 * agree, 100 * rival))
        rows = json.load(open(path + "/motion.json"))["rows"] if os.path.exists(path + "/motion.json") else []
        self.yaw_t = np.array([r[0] for r in rows] or [0.0])
        gz = np.array([-r[3] for r in rows] or [0.0])          # the gyro counts right turns as positive; we count left
        self.yaw = np.concatenate([[0], np.cumsum(gz[1:] * np.diff(self.yaw_t))]) if len(rows) > 1 else np.zeros(1)
        self.yaw += float(os.environ.get("FACING", 0))      # rad: as if the robot had been facing another way; must change nothing

    def jpeg(self, n, colour=False):
        raw = open("%s/%03d-color.jpg" % (self.path, n), "rb").read()
        if colour or not self.grey:
            return raw
        b = io.BytesIO()
        Image.open(io.BytesIO(raw)).convert("L").convert("RGB").save(b, "JPEG", quality=90)
        return b.getvalue()

    def image(self, n, colour=False):
        return Image.open(io.BytesIO(self.jpeg(n, colour))).convert("RGB")

    def depth(self, n):
        return np.asarray(Image.open("%s/%03d-depth.png" % (self.path, n)))


class Checker(object):
    """The VLM's part, remembering answers on disk so that replays are quick to repeat."""

    def __init__(self, path):
        self.file = path + "/vlm_answers.json"
        self.known = json.load(open(self.file)) if os.path.exists(self.file) else {}
        self.vlm, self.asked = None, 0

    def _do(self, what, text, img):
        key = hashlib.md5(repr((what, text, img.size)).encode() + img.tobytes()).hexdigest()
        if key not in self.known:
            if self.vlm is None:
                from vlm import Vlm
                self.vlm = Vlm()
            self.known[key] = getattr(self.vlm, what)(*([text, img] if text is not None else [img]))
        self.asked += 1
        return self.known[key]

    def matches(self, who, crop):
        return self._do("matches", who, crop)

    def compare(self, target, others, crop):
        key = hashlib.md5(b"|".join([b"".join(i.tobytes() for i in target), b"".join(i.tobytes() for i in others), crop.tobytes()])).hexdigest()
        if key not in self.known:
            if self.vlm is None:
                from vlm import Vlm
                self.vlm = Vlm()
            self.known[key] = self.vlm.compare(target, others, crop)
        self.asked += 1
        return self.known[key]

    def save(self):
        """Adds to what is on disk: evaluate.py has several of these at work at once."""
        with open(self.file + ".lock", "w") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if os.path.exists(self.file):
                self.known = dict(json.load(open(self.file)), **self.known)
            with open(self.file + ".new", "w") as f:
                json.dump(self.known, f)
            os.replace(self.file + ".new", self.file)


def run(rec, chk, who, start=0.0, use_vlm=True, quiet=False, confirm=None):
    """confirm(picture number, box) stands in for you confirming the choice on screen: it
    returns the box of the right person, or None to choose again."""
    tr, rows, wait, fits, glance = Tracker(rec.front), [], None, {}, -9.0
    cut = lambda ref: rec.image(ref[0]).crop(ref[1])
    for m, people in zip(rec.meta, rec.people):
        t, n = m["t"], m["n"]
        for p in people:
            p["ref"] = (n, tuple(p["box"]))
        out = tr.update(t, people, rec.depth(n) if m["depth"] else None, m["lidar"], float(np.interp(t, rec.yaw_t, rec.yaw)))
        if not tr.chosen and t >= start and tr.tracks:
            # One glance is not enough ("pink t-shirt" when only legs show): look every 0.3 s and
            # wait until one person clearly fits best. On the robot you also confirm the choice.
            # The choice is made in colour even in --grey runs, which test the following.
            if t - glance >= 0.3:
                glance = t
                for k in tr.tracks:
                    if k.seen_t == t and k.hits >= 3 and not k.touching:
                        fits.setdefault(k.id, []).append(chk.matches(who, rec.image(n, True).crop(k.box)))
            here = sorted(((sum(fits[k.id][-5:]) / len(fits[k.id][-5:]), k) for k in tr.tracks
                           if k.seen_t == t and len(fits.get(k.id, [])) >= 3), key=lambda f: -f[0])
            pick = here[0][1].box if here and here[0][0] > 0.3 and (len(here) < 2 or here[0][0] - here[1][0] > 0.4) else None
            if pick and confirm:
                pick = confirm(n, pick)
            if pick and tr.choose(pick):
                if not quiet:
                    print("%.1f s: chose track %d; how well each person fits: %s" % (t, here[0][1].id, ["%.1f" % f[0] for f in here]))
                out = tr.report(t)
        if use_vlm and tr.chosen:
            if wait and t >= wait[0]:
                tr.answer(wait[1], wait[2])
                wait = None
            k = tr.question(t) if wait is None else None
            if k:
                mine, others = tr.target.show(k.print, True), tr.others.show(k.print, False)
                if mine and others:
                    wait = (t + CHECK_S, k.id, chk.compare([cut(r) for r in mine], [cut(r) for r in others], cut(k.ref)))
                else:
                    tr.asking = None
        k = out["track"]
        rows.append(dict(n=n, t=t, state=out["state"], box=list(k.box) if k else None, bearing=out["bearing"], dist=out["dist"],
                         legs=bool(k.legs) if k else None))
    return tr, rows


def score(rows, labels, truth):
    """Judges only labelled frames after the choice was made."""
    by = {}
    for l in labels:
        by.setdefault(l["frame"], []).append(l)
    r = dict(right=0, wrong=0, missed=0, right_legs=0, legs=0, visible=0, false=0, away=0, check_right=0, check_wrong=0, bad=[])
    on = False
    for q in rows:
        on = on or q["state"] != "idle"
        ls = by.get(q["n"])
        if not on or not ls:
            continue
        hit = max(ls, key=lambda l: iou(l["box"], q["box"])) if q["box"] else None
        who = hit["who"] if hit and iou(hit["box"], q["box"]) > 0.5 else None
        mine = [l for l in ls if l["who"] == truth]
        driving = q["state"] == "follow"
        if q["state"] == "check" and who in ("A", "B"):
            r["check_right" if who == truth else "check_wrong"] += 1
        if mine:
            r["visible"] += 1
            legs = mine[0].get("legs", False)
            r["legs"] += legs
            if driving and who in (truth, "mixed"):
                r["right"] += 1
                r["right_legs"] += legs
            elif driving and who:
                r["wrong"] += 1
                r["bad"].append(("WRONG", q["n"]))
            else:
                r["missed"] += 1
                r["bad"].append((q["state"], q["n"]))
        elif not any(l["who"] == "mixed" for l in ls):
            r["away"] += 1
            if driving and who:
                r["false"] += 1
                r["bad"].append(("WRONG-away", q["n"]))
    return r


def video(rec, rows, out):
    p = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "640x480", "-r", "15", "-i", "-",
                          "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "24", out], stdin=subprocess.PIPE)
    colour = dict(follow=(0, 220, 0), carried=(0, 200, 255), coast=(255, 200, 0), check=(255, 140, 0), search=(255, 60, 60), idle=(160, 160, 160))
    for m, people, q in zip(rec.meta, rec.people, rows):
        img = rec.image(m["n"])
        d = ImageDraw.Draw(img)
        for o in people:
            d.rectangle(o["box"], outline=(150, 150, 150), width=1)
        c = colour[q["state"]]
        if q["box"] and q["state"] in ("follow", "check"):
            d.rectangle(q["box"], outline=c, width=4)
        if q["bearing"] is not None and q["state"] != "idle":
            x = max(8, min(632, 320 - 600 * np.tan(max(-1.2, min(1.2, q["bearing"])))))
            d.polygon([(x - 10, 478), (x + 10, 478), (x, 456)], fill=c)
        d.rectangle((0, 0, 200, 24), fill=(0, 0, 0))
        d.text((6, 6), "%5.1f s  %s%s" % (q["t"], q["state"], "  %.1f m" % q["dist"] if q["dist"] else ""), fill=c)
        p.stdin.write(img.tobytes())
    p.stdin.close()
    p.wait()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("recording")
    ap.add_argument("who")
    ap.add_argument("--truth", help="label of the right person in labels.json")
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--grey", action="store_true")
    ap.add_argument("--no-vlm", action="store_true")
    ap.add_argument("--video")
    a = ap.parse_args()
    rec, chk = Recording(a.recording.rstrip("/"), a.grey), Checker(a.recording.rstrip("/"))
    tr, rows = run(rec, chk, a.who, a.start, not a.no_vlm)
    chk.save()
    for t, e in tr.events:
        print("  %5.1f s  %s" % (t, e))
    states = [q["state"] for q in rows]
    print("frames:", ", ".join("%s %d" % (s, states.count(s)) for s in dict.fromkeys(states)), "| VLM questions:", chk.asked)
    if a.truth:
        r = score(rows, json.load(open(rec.path + "/labels.json")), a.truth)
        print("target in view: right %d, wrong person %d, not following %d of %d | legs only: right %d of %d | target away: followed someone else %d of %d | checking: right %d, wrong %d"
              % (r["right"], r["wrong"], r["missed"], r["visible"], r["right_legs"], r["legs"], r["false"], r["away"], r["check_right"], r["check_wrong"]))
        print("  problem frames:", r["bad"])
    if a.video:
        video(rec, rows, a.video)
        print("wrote", a.video)


if __name__ == "__main__":
    main()
