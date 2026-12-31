#!/usr/bin/env python3
"""Draws a project's architecture file (projects/<name>/architecture/architecture.yaml) as an SVG picture.

    .venv/bin/python tools/draw_architecture.py                     # every project's
    .venv/bin/python tools/draw_architecture.py some.yaml out.svg   # "-" reads from stdin

Knows nothing about the robot: everything shown comes from the YAML file, whose
comments explain the fields. Stops with a clear message if the file does not add up.
"""
import glob
import os
import sys
from html import escape

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
W, H, GX, GY = 290, 138, 100, 78           # block size and gaps
LEFT, TOP, RIGHT = 120, 150, 120           # margins: side channels for `via` flows
INK, SOFT, LINE = "#1f2430", "#5b6272", "#6b7385"
AREA = {"teal": ("#eef7f6", "#2b7f78"), "violet": ("#f4f1fb", "#6a4fb3"), "grey": ("#f4f5f7", "#5b6272")}
BASIS = {"measured": ("#1c7c43", "#ffffff"), "setting": ("#dfe4ec", "#2f3a4d"), "target": ("#fff1d6", "#8a5300")}
STATES = ("working", "prototype", "planned")


def width(s, size, bold=False):
    """Rough width of a text in pixels."""
    thin = sum(c in "iljtf.,:;|'()[] " for c in s)
    return size * ((len(s) - thin) * 0.56 + thin * 0.30) * (1.06 if bold else 1.0)


def wrap(s, size, room):
    lines, now = [], ""
    for w in s.split():
        if now and width(now + " " + w, size) > room:
            lines.append(now)
            now = w
        else:
            now = (now + " " + w).strip()
    return lines + [now]


def check(a):
    problems = []
    ids = [b["id"] for b in a["blocks"]]
    areas = {x["id"] for x in a["areas"]}
    cells = {}
    if len(ids) != len(set(ids)):
        problems.append("two blocks share an id")
    for b in a["blocks"]:
        if b["area"] not in areas:
            problems.append("block %s: unknown area %s" % (b["id"], b["area"]))
        if b["rate"]["basis"] not in BASIS:
            problems.append("block %s: rate basis must be one of %s" % (b["id"], ", ".join(BASIS)))
        if b["rate"]["basis"] == "measured" and not b["rate"].get("source"):
            problems.append("block %s: a measured rate needs a source" % b["id"])
        if b["state"] not in STATES:
            problems.append("block %s: state must be one of %s" % (b["id"], ", ".join(STATES)))
        (c, r), (cs, rs) = b["place"], b.get("size", [1, 1])
        for cell in [(x, y) for x in range(c, c + cs) for y in range(r, r + rs)]:
            if cell in cells:
                problems.append("blocks %s and %s overlap" % (cells[cell], b["id"]))
            cells[cell] = b["id"]
    for f in a["flows"]:
        for end in ("from", "to"):
            if f[end] not in ids:
                problems.append("flow %s > %s: no block called %s" % (f["from"], f["to"], f[end]))
    if problems:
        sys.exit("Cannot draw this architecture:\n  " + "\n  ".join(problems))


def text(x, y, s, size=13, fill=INK, bold=False, anchor="start"):
    return '<text x="%.1f" y="%.1f" font-size="%s" fill="%s"%s text-anchor="%s">%s</text>' % (
        x, y, size, fill, ' font-weight="600"' if bold else "", anchor, escape(s))


def draw(a):
    check(a)
    blocks = {b["id"]: b for b in a["blocks"]}
    cols = max(b["place"][0] + b.get("size", [1, 1])[0] for b in a["blocks"])
    rows = max(b["place"][1] + b.get("size", [1, 1])[1] for b in a["blocks"])
    first = {ar["id"]: min(b["place"][1] for b in a["blocks"] if b["area"] == ar["id"]) for ar in a["areas"]}
    # extra room above every row where a new area begins, for its title
    top_of, y = [], TOP
    for r in range(rows):
        y += 34 if r in first.values() else 0
        top_of.append(y)
        y += H + GY
    bottom = y - GY
    total_w = LEFT + cols * W + (cols - 1) * GX + RIGHT

    def rect(b):
        (c, r), (cs, rs) = b["place"], b.get("size", [1, 1])
        x0, y0 = LEFT + c * (W + GX), top_of[r]
        return x0, y0, x0 + cs * W + (cs - 1) * GX, top_of[r + rs - 1] + H

    under, lines, labels, cards = [], [], [], []

    for ar in a["areas"]:
        rs = [rect(b) for b in a["blocks"] if b["area"] == ar["id"]]
        y0, y1 = min(r[1] for r in rs) - 42, max(r[3] for r in rs) + 16
        back, edge = AREA[ar.get("colour", "grey")]
        under.append('<rect x="%d" y="%d" width="%d" height="%d" rx="14" fill="%s"/>' % (LEFT - 22, y0, total_w - LEFT - RIGHT + 44, y1 - y0, back))
        under.append(text(LEFT - 6, y0 + 25, ar["name"], 15, edge, True))

    def label(x, y, f, anchor="middle", room=170):
        parts = [(l, INK) for l in wrap(f["carries"], 12, room)] + ([(f["rate"], "#8a5300" if f.get("wireless") else SOFT)] if f.get("rate") else [])
        w = max(width(p, 12) for p, _ in parts) + 10
        x0 = x - w / 2 if anchor == "middle" else x
        y0 = y - len(parts) * 7.5
        labels.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%d" rx="4" fill="#ffffff" fill-opacity="0.93"/>' % (x0, y0 - 2, w, len(parts) * 15 + 4))
        for i, (p, c) in enumerate(parts):
            labels.append(text(x0 + w / 2, y0 + 11 + i * 15, p, 12, c, anchor="middle"))

    for f in a["flows"]:
        p, q = rect(blocks[f["from"]]), rect(blocks[f["to"]])
        at = f.get("at", 0.5)
        lo, hi = max(p[0], q[0]), min(p[2], q[2])
        if f.get("via"):
            left = f["via"] == "left"
            xs = 44 if left else total_w - 44
            y0, y1 = (p[1] + p[3]) / 2, (q[1] + q[3]) / 2
            xp, xq = (p[0], q[0]) if left else (p[2], q[2])
            pts = [(xp, y0), (xs, y0), (xs, y1), (xq, y1)]
            label(xs, (y0 + y1) / 2, f, room=78)
        elif hi - lo > 30:                                   # one above the other
            x = lo + (hi - lo) * at
            down = q[1] > p[1]
            pts = [(x, p[3] if down else p[1]), (x, q[1] if down else q[3])]
            label(x, (pts[0][1] + pts[1][1]) / 2 - (12 if blocks[f["from"]]["area"] != blocks[f["to"]]["area"] and down else 0), f, room=210)
        else:                                                # side by side
            lo, hi = max(p[1], q[1]), min(p[3], q[3])
            if hi - lo < 20:
                sys.exit("flow %s > %s: blocks are neither above nor beside each other; move one or use via: left/right" % (f["from"], f["to"]))
            y = lo + (hi - lo) * at
            right = q[0] > p[0]
            pts = [(p[2] if right else p[0], y), (q[0] if right else q[2], y)]
            label((pts[0][0] + pts[1][0]) / 2, y - (14 if len(wrap(f["carries"], 12, 84)) == 1 else 22), f, room=84)
        dash = ' stroke-dasharray="7 5"' if f.get("wireless") else ' stroke-dasharray="2 5" stroke-linecap="round"' if f.get("feedback") else ""
        colour = "#c07a12" if f.get("wireless") else LINE
        lines.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="2"%s marker-end="url(#%s)" stroke-linejoin="round"/>' % (
            " ".join("%.1f,%.1f" % pt for pt in pts), colour, dash, "wifi" if f.get("wireless") else "arrow"))

    for b in a["blocks"]:
        x0, y0, x1, y1 = rect(b)
        edge = AREA[next(ar for ar in a["areas"] if ar["id"] == b["area"]).get("colour", "grey")][1]
        dash = {"working": "", "prototype": ' stroke-dasharray="9 4"', "planned": ' stroke-dasharray="3 4"'}[b["state"]]
        cards.append('<g><title>%s</title>' % escape("%s: %s (%s). %s" % (b["name"], b["rate"]["value"], b["rate"]["basis"], b["rate"].get("source", ""))))
        cards.append('<rect x="%d" y="%d" width="%d" height="%d" rx="9" fill="#ffffff" stroke="%s" stroke-width="1.6"%s/>' % (x0, y0, x1 - x0, y1 - y0, edge, dash))
        cards.append(text(x0 + 14, y0 + 25, b["name"], 15, INK, True))
        cards.append(text(x1 - 12, y0 + 24, b["state"], 11, SOFT, anchor="end"))
        for i, l in enumerate(wrap(b["does"], 12.5, x1 - x0 - 28)):
            cards.append(text(x0 + 14, y0 + 46 + i * 16, l, 12.5, SOFT))
        back, fore = BASIS[b["rate"]["basis"]]
        s = "%s · %s" % (b["rate"]["value"], b["rate"]["basis"])
        cards.append('<rect x="%d" y="%d" width="%.1f" height="22" rx="11" fill="%s"/>' % (x0 + 12, y1 - 31, width(s, 12, True) + 20, back))
        cards.append(text(x0 + 22, y1 - 16, s, 12, fore, True))
        cards.append("</g>")

    head = [text(LEFT - 22, 46, "%s architecture v%s" % (a["title"], a["version"]), 26, INK, True),
            text(LEFT - 22, 72, a["summary"], 14, SOFT), text(total_w - RIGHT + 22, 46, str(a["date"]), 13, SOFT, anchor="end")]
    x, y = LEFT - 22, 106                                    # key
    for name, (back, fore) in BASIS.items():
        s = {"measured": "measured", "setting": "hardware setting", "target": "target, not shown yet"}[name]
        w = width(s, 12, True) + 20
        head.append('<rect x="%.1f" y="%d" width="%.1f" height="22" rx="11" fill="%s"/>' % (x, y - 15, w, back) + text(x + 10, y, s, 12, fore, True))
        x += w + 10
    x += 16
    for s, dash in (("working", ""), ("prototype", "9 4"), ("planned", "3 4")):
        head.append('<rect x="%.1f" y="%d" width="26" height="16" rx="4" fill="#fff" stroke="%s" stroke-width="1.6" stroke-dasharray="%s"/>' % (x, y - 12, SOFT, dash) + text(x + 33, y, s, 12, SOFT))
        x += 33 + width(s, 12) + 20
    x += 6
    head.append('<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="#c07a12" stroke-width="2" stroke-dasharray="7 5" marker-end="url(#wifi)"/>' % (x, y - 4, x + 40, y - 4) + text(x + 50, y, "over Wi-Fi", 12, SOFT))

    foot, y = [], bottom + 58
    col = (total_w - LEFT - RIGHT + 44) / max(1, len(a.get("loops", [])))
    deepest = y
    for i, l in enumerate(a.get("loops", [])):
        x, yy = LEFT - 22 + i * col, y
        foot.append(text(x, yy, "%s: %s" % (l["name"], l["rate"]), 14, INK, True))
        for s, c in [(s, INK) for s in wrap(l["path"], 12.5, col - 36)] + [(s, SOFT) for s in wrap(l["note"], 12.5, col - 36)]:
            yy += 18
            foot.append(text(x, yy, s, 12.5, c))
        deepest = max(deepest, yy)
    if a.get("settings"):
        y = deepest + 40
        col = (total_w - LEFT - RIGHT + 44) / len(a["settings"])
        for i, l in enumerate(a["settings"]):
            x, yy = LEFT - 22 + i * col, y
            foot.append(text(x, yy, "Setting: " + l["name"], 14, INK, True))
            for s, c in [(s, INK) for s in wrap(l["value"], 12.5, col - 36)] + [(s, SOFT) for s in wrap(l["why"], 12.5, col - 36)]:
                yy += 18
                foot.append(text(x, yy, s, 12.5, c))
            deepest = max(deepest, yy)
    total_h = deepest + 32

    mark = lambda i, c: '<marker id="%s" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0 0L10 5L0 10z" fill="%s"/></marker>' % (i, c)
    return "\n".join(['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" width="%d" height="%d" font-family="-apple-system, BlinkMacSystemFont, \'Segoe UI\', Helvetica, Arial, sans-serif">' % (total_w, total_h, total_w, total_h),
                      "<title>%s</title>" % escape("%s architecture v%s" % (a["title"], a["version"])),
                      "<defs>" + mark("arrow", LINE) + mark("wifi", "#c07a12") + "</defs>",
                      '<rect width="100%" height="100%" fill="#ffffff"/>'] + under + lines + cards + labels + head + foot + ["</svg>", ""])


def main():
    if len(sys.argv) > 1:
        src = sys.argv[1]
        if src == "-" and len(sys.argv) < 3:
            sys.exit("Say where to draw it:  tools/draw_architecture.py - out.svg")
        jobs = [(src, sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(src)[0] + ".svg")]
    else:
        jobs = [(f, os.path.splitext(f)[0] + ".svg") for f in sorted(glob.glob(os.path.join(ROOT, "projects", "*", "architecture", "*.yaml")))]
    for src, dst in jobs:
        data = yaml.safe_load(sys.stdin if src == "-" else open(src, encoding="utf-8"))
        with open(dst, "w", encoding="utf-8") as fh:
            fh.write(draw(data))
        print("Drew %s v%s to %s" % (data["title"], data["version"], os.path.relpath(dst)))


if __name__ == "__main__":
    main()
