#!/usr/bin/env python3
"""Runs ON THE MAC. Replays a labelled recording many ways and prints one line each,
so a change to the tracker can be judged on more than one lucky run.

    .venv/bin/python projects/follow/mac/evaluate.py pi_reports/rec-130221 [colour] [grey] [no-vlm]

right      frames where it follows the right person        (of those where they are in view)
facing     the same, plus frames where it turns to the right person but is not yet sure
WRONG      frames where it follows somebody else: must be 0
The last column says whether the VLM picked the right person from your words. If not, the
replay corrects it, as you would on screen, so the other columns only judge the following.
longest    longest time it did not follow the target although they were in view
"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor

from replay import Checker, Recording, iou, run, score

PEOPLE = (("the person in the pink t-shirt", "A"), ("the person in the blue sweatshirt", "B"))
STARTS = (0.0, 15.0, 21.0, 28.0)


def longest_gap(rows, labels, truth):
    seen = {l["frame"] for l in labels if l["who"] == truth}
    good = {q["n"]: q["state"] == "follow" for q in rows}
    on = next((q["n"] for q in rows if q["state"] != "idle"), 0)
    worst, since = 0.0, None
    when = {q["n"]: q["t"] for q in rows}
    for n in sorted(k for k in {l["frame"] for l in labels} if k >= on):
        if n in seen and not good[n]:
            since = when[n] if since is None else since
            worst = max(worst, when[n] - since + 0.4)
        else:
            since = None
    return worst


_open = {}          # each worker process keeps its recording and model between cases


def case(job):
    path, mode, who, truth, start = job
    if (path, mode == "grey") not in _open:
        _open[path, mode == "grey"] = Recording(path, mode == "grey")
    if path not in _open:
        _open[path] = Checker(path)
    labels, chk = json.load(open(path + "/labels.json")), _open[path]
    said = []

    def confirm(n, box):
        """You, looking at the screen: tap the right person if the wrong one was picked."""
        f = min({l["frame"] for l in labels}, key=lambda f: abs(f - n))
        mine = [l["box"] for l in labels if l["frame"] == f and l["who"] == truth]
        if not mine:
            return None
        said.append(iou(mine[0], box) > iou(max((l["box"] for l in labels if l["frame"] == f), key=lambda o: iou(o, box)), box) - 1e-6)
        return mine[0]

    tr, rows = run(_open[path, mode == "grey"], chk, who, start, mode != "no-vlm", quiet=True, confirm=confirm)
    chk.save()
    r = score(rows, labels, truth)
    on = next((q["t"] for q in rows if q["state"] != "idle"), None)
    first = "never chose" if on is None else "%s at %.1f s" % ("picked right" if said[-1] else "picked WRONG, you corrected it", on)
    vals = [r["right"], r["visible"], r["right"] + r["check_right"], r["right_legs"], r["legs"], r["wrong"] + r["false"]]
    return vals, longest_gap(rows, labels, truth), first


def main():
    path, modes = sys.argv[1].rstrip("/"), sys.argv[2:] or ["colour", "grey", "no-vlm"]
    jobs = [(path, m, who, truth, start) for m in modes for who, truth in PEOPLE for start in STARTS]
    print("%-8s %-6s %-5s  %9s  %9s  %11s  %5s  %7s" % ("mode", "target", "start", "right", "facing", "legs only", "WRONG", "longest"))
    total = {}
    with ProcessPoolExecutor(3) as pool:
        for (_, mode, _, truth, start), (v, gap, first) in zip(jobs, pool.map(case, jobs)):
            total[mode] = [a + b for a, b in zip(total.get(mode, [0] * 6), v)]
            print("%-8s %-6s %3.0f s  %4d/%-4d  %4d/%-4d  %5d/%-5d  %5d  %5.1f s  %s" % (
                mode, truth, start, v[0], v[1], v[2], v[1], v[3], v[4], v[5], gap, first), flush=True)
    for mode, v in total.items():
        print("%-8s ALL            %4d%%       %4d%%        %4d%%     %4d" % (
            mode, 100 * v[0] / max(1, v[1]), 100 * v[2] / max(1, v[1]), 100 * v[3] / max(1, v[4]), v[5]))


if __name__ == "__main__":
    main()
