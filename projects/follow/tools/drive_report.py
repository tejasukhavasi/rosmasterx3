#!/usr/bin/env python3
"""Runs ON THE MAC. Where did the robot lose time? Reads what live.py recorded of a drive.

    .venv/bin/python projects/follow/tools/drive_report.py [file]     # the newest in pi_reports/drives unless given
"""
import collections
import glob
import json
import os
import sys

import numpy as np

STEP = "t x y a speed turn wheel_turn want_v want_w did_v did_w state bearing dist age away doing note want_y did_y route".split()
HERE = os.path.dirname(os.path.abspath(__file__))


def load(path):
    """(pictures, steps): both lists of dicts, in order of time. A half-written last line is skipped."""
    pics = []
    for line in open(path):
        try:
            pics.append(json.loads(line))
        except ValueError:
            pass
    return pics, [dict(zip(STEP, s)) for p in pics for s in p["steps"]]


def follows(t, asked, got):
    """How late and how fully `got` follows `asked`: (seconds, share). Both resampled to 50 a second."""
    g = np.arange(t[0], t[-1], 0.02)
    a, b = np.interp(g, t, asked), np.interp(g, t, got)
    best = (-2, 0, 0)
    for k in range(0, 60):
        p, q = a[:len(a) - k or None], b[k:]
        if len(p) > 50 and p.std() > 1e-3 and q.std() > 1e-3:
            best = max(best, (float(np.corrcoef(p, q)[0, 1]), k * 0.02, float((p * q).sum() / (p * p).sum())))
    return best


def main(path):
    pics, steps = load(path)
    on = [s for s in steps if s["doing"] != "waiting for GO" and "press GO" not in s["doing"]]
    print("%s: %.0f s recorded, GO for %.0f s, battery %s V" % (os.path.basename(path), pics[-1]["t"] - pics[0]["t"],
          sum(min(0.2, b["t"] - a["t"]) for a, b in zip(on, on[1:])), pics[-1]["volts"]))
    if len(on) < 60:
        return print("Too little driving to say more.")
    t = np.array([s["t"] for s in on])
    dt = np.minimum(0.2, np.diff(t, append=t[-1]))
    col = lambda k: np.array([np.nan if s.get(k) is None else s[k] for s in on], float)
    spent = collections.Counter()
    for s, d in zip(on, dt):
        spent[s["doing"]] += d
    print("\nWhat it was doing:")
    for k, v in spent.most_common():
        print("  %5.1f s  %s" % (v, k))
    held = collections.Counter()
    for s, d in zip(on, dt):
        if s["note"]:
            held[s["note"]] += d
    print("Held back by the safety program: " + (", ".join("%s %.1f s" % (k, v) for k, v in held.most_common(6)) or "never"))

    print("\nDelays:")
    gaps = np.diff([p["t"] for p in pics])
    print("  between pictures       %3.0f ms typical, %4.0f ms 1 in 20, %4.0f ms worst" % tuple(1e3 * np.percentile(gaps, [50, 95, 100])))
    age = col("age"); age = age[~np.isnan(age)]
    if len(age):
        print("  age of target in use   %3.0f ms typical, %4.0f ms 1 in 20" % tuple(1e3 * np.percentile(age, [50, 95])))
    for name, asked, got in (("turning", "did_w", "turn"), ("driving", "did_v", "speed")):
        r, late, share = follows(t, col(asked), col(got))
        print("  %-8s              follows the order after %.2f s, %.0f%% of it (match %.2f)" % (name, late, 100 * share, r))

    sure = np.array([s["state"] == "follow" and s["bearing"] is not None for s in on])
    b, d = np.degrees(np.abs(col("bearing"))), col("dist")
    if sure.any():
        print("\nWhile sure of them (%.0f s of %.0f s):" % (dt[sure].sum(), dt.sum()))
        print("  off centre  %.0f deg typical, %.0f deg 1 in 10 (the picture ends at 28)" % tuple(np.nanpercentile(b[sure], [50, 90])))
        print("  distance    %.1f m typical, %.1f m 1 in 10; asked for %.1f m" % (*np.nanpercentile(d[sure], [50, 90]), pics[-1]["keep"]))
        far = sure & (d > pics[-1]["keep"] + 0.3)
        if far.any():
            print("  too far for %.1f s: drove %.2f m/s on average then (most allowed %.1f), they walked away at up to %.1f m/s"
                  % (dt[far].sum(), col("speed")[far].mean(), pics[-1]["top"], np.nanpercentile(col("away")[far], 95)))
    # The robot's own doing: in the second before it stopped being sure, did it turn away from them? (BUGS.md F2)
    stopped = own = 0
    for i in range(1, len(on)):
        if on[i - 1]["state"] == "follow" and on[i]["state"] != "follow":
            w = [k for k in range(max(0, i - 60), i) if t[i] - t[k] < 1.0 and on[k]["state"] == "follow" and on[k]["bearing"] is not None]
            stopped += 1
            own += sum(dt[k] for k in w if abs(on[k]["bearing"]) > 0.14 and abs(on[k]["did_w"]) > 0.25 and on[k]["bearing"] * on[k]["did_w"] < 0) > 0.2
    detour = sure & (col("route") > 2 * d + 1.5)
    print("\nIts own doing:")
    print("  stopped being sure %d times, %d of them just after turning away from them" % (stopped, own))
    print("  had them in sight but planned a way more than twice as long: %.1f s" % dt[detour].sum())
    print("  turned %.1f full turns in all" % (np.abs(np.diff(col("a"))).sum() / 2 / np.pi))

    print("\nLosses:")
    n, last = 0, None
    for i, s in enumerate(on):
        if s["state"] == "follow":
            last = i
        elif last is not None and s["state"] == "search":
            last, was = None, last
            back = next((q["t"] - s["t"] for q in on[i:] if q["state"] == "follow"), None)
            w = [q for q in on[:was + 1] if on[was]["t"] - q["t"] < 1.0 and q["bearing"] is not None and q["dist"]]
            n += 1
            if len(w) > 3:
                room = np.unwrap([q["a"] + q["bearing"] for q in w])
                moved = np.degrees(room[-1] - room[0]) / max(0.1, w[-1]["t"] - w[0]["t"])
                print("  %6.1f s: %.0f deg off centre, %.1f m away, moving round it at %.0f deg/s; told to turn %.0f, turned %.0f | %s"
                      % (s["t"] - pics[0]["t"], np.degrees(w[-1]["bearing"]), w[-1]["dist"], moved, np.degrees(np.mean([q["did_w"] for q in w])),
                         np.degrees(np.mean([q["turn"] for q in w])), "back after %.1f s" % back if back is not None else "not found again"))
    print("  %d in all" % n)


if __name__ == "__main__":
    files = sys.argv[1:] or sorted(glob.glob(os.path.join(HERE, "..", "..", "..", "pi_reports", "drives", "*.jsonl")), key=os.path.getmtime)[-1:]
    if not files:
        sys.exit("No drive recorded yet.")
    main(files[0])
