#!/usr/bin/env python3
"""Runs ON THE MAC (projects/follow/pi.sh live). The robot's pictures come in, the target's position goes back.

    .venv/bin/python projects/follow/mac/live.py ["the person in the striped top"]

Open http://127.0.0.1:6530 to watch, to type who to follow, or to click on them.
Each picture goes through the person finder and the tracker at once; Qwen runs in its own
process and its answers count when they arrive, so following never waits for it.
The robot's end is robot/link.py. Nothing here drives by itself: it says where the target is, and whether you pressed GO on the page.
"""
import argparse
import io
import json
import math
import multiprocessing as mp
import os
import re
import shutil
import signal
import socket
import socketserver
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from people_finder import PeopleFinder          # noqa: E402
from tracker import Tracker                     # noqa: E402

LIDAR_FRONT = 0
# How well someone must fit the words (mean of up to 5 looks). In rec-130221 the wrong person, alone in
# view, reached 1.0 and the right one was often lower than that, so in between the page asks you.
SURE_FIT, MAYBE_FIT = 1.0, 0.3
CLICKED = "the person you clicked"
ANYONE = re.compile(r"\b(whoever|whomever|anyone|anybody|someone|somebody|any person|(the )?(first|nearest|closest) (person|one))\b", re.I)
BACK_SOON_S = 3.0           # someone alone in view this soon after the loss, with nobody else seen yet, is still them
CLEAR_LEAD = 1.0            # with several people in view, being this far ahead of the next also counts
QUIET_S = 2.5               # no pictures for this long: GO has to be pressed again (it stands still long before)
PAGE_S = 3.0                # the robot only moves while the page is open and in view
COLOURS = dict(follow=(0, 220, 0), carried=(0, 200, 255), coast=(255, 200, 0), check=(255, 140, 0), search=(255, 60, 60), idle=(160, 160, 160))


# ---- the link ----
class Feed(object):
    """Keeps the newest picture from the robot. Connects again by itself."""

    def __init__(self, port):
        self.port, self.sock, self.talking = port, None, threading.Lock()
        self.new = threading.Condition()
        self.frame, self.count, self.skipped = None, 0, 0
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                s = socket.create_connection(("127.0.0.1", self.port), timeout=3)
                s.settimeout(3)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                f = s.makefile("rb")
                self.sock = s
                while True:
                    n = f.read(4)
                    if len(n) < 4:
                        break
                    h = json.loads(f.read(struct.unpack("<I", n)[0]))
                    h["jpeg"], h["depth"] = f.read(h["jpeg"]), f.read(h["depth"])
                    self.tell({"got": h["seq"]})
                    with self.new:
                        self.skipped += self.frame is not None
                        self.frame, self.count = h, self.count + 1
                        self.new.notify()
            except (OSError, ValueError):
                pass
            self.sock = None
            time.sleep(0.5)

    def tell(self, msg):
        s = self.sock
        if s is not None:
            try:
                with self.talking:
                    s.sendall((json.dumps(msg) + "\n").encode())
            except OSError:
                pass

    def next(self, timeout=0.5):
        with self.new:
            if self.frame is None:
                self.new.wait(timeout)
            f, self.frame = self.frame, None
            return f


# ---- Qwen, in its own process ----
def _qwen(pipe):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    os.environ.setdefault("HF_HUB_OFFLINE", "1")
    from vlm import Vlm
    v = Vlm()
    v.matches("a person", Image.new("RGB", (96, 192)))      # the first question is slow; get it over with
    pipe.send(("ready", None, 0.0))
    while True:
        try:
            tag, what, args = pipe.recv()
        except EOFError:
            return
        t = time.time()
        pipe.send((tag, getattr(v, what)(*args), time.time() - t))


class Qwen(object):
    """One question at a time; ask() refuses while it is busy."""

    def __init__(self):
        ctx = mp.get_context("spawn")
        self.pipe, other = ctx.Pipe()
        self.proc = ctx.Process(target=_qwen, args=(other,), daemon=True)
        self.proc.start()
        other.close()
        self.ready, self.busy, self.took = False, True, []

    def ask(self, tag, what, *args):
        if self.busy:
            return False
        self.busy = True
        self.pipe.send((tag, what, args))
        return True

    def answers(self):
        out = []
        try:
            while self.pipe.poll():
                tag, value, took = self.pipe.recv()
                self.busy = False
                if tag == "ready":
                    self.ready = True
                else:
                    self.took.append(took)
                    out.append((tag, value))
        except (EOFError, OSError):
            self.ready, self.busy = False, True             # it died; the tracker goes on without it
        return out


# ---- following ----
class Session(object):
    """The tracker plus choosing who to follow, fed one picture at a time."""

    def __init__(self, qwen, who=None):
        self.finder, self.qwen = PeopleFinder(), qwen
        self.lock = threading.Lock()
        self.click, self.seen = None, None
        self.round = 0                      # answers from before the last change of mind don't count
        self.said, self.shown = [], 0
        self.changed = lambda: None         # called when GO, distance or speed change, so the robot hears at once
        self.go, self.keep, self.top, self.why = False, 1.2, 0.5, ""
        self.follow(who)

    def follow(self, who):
        """Words for who to follow, or None to follow nobody."""
        with self.lock:
            self.who, self.round = who, self.round + 1
            was, self.go = self.go, False
            self.track = Tracker(LIDAR_FRONT)
            self.fits, self.todo, self.glance, self.maybe, self.held_t = {}, [], -9.0, None, None
            self.anyone = bool(who and ANYONE.search(who))
        if was:
            self.changed()

    def pick(self, x, y):
        """Follow the person at this spot of the picture."""
        with self.lock:
            self.click = (x, y)

    def drive(self, b):
        """GO, Stop, closer, further, slower, faster, from the page."""
        with self.lock:
            if "go" in b:
                self.go, self.why = b["go"] is True and self.track.chosen, ""
            self.keep = round(max(0.8, min(3.0, self.keep + float(b.get("closer", 0)))), 1)
            self.top = round(max(0.2, min(0.7, self.top + float(b.get("faster", 0)))), 1)
        self.changed()

    def halt(self, why):
        if self.go:
            self.go, self.why = False, why
            self.changed()
            self._say("Stopped: " + why)

    def _say(self, text):
        self.said = self.said[-20:] + [text]
        print(text, flush=True)

    def frame(self, f):
        """Returns the tracker's report, with everyone's boxes."""
        people = self.finder.find(f["jpeg"])
        t, img = f["t"], None
        if people:
            img = Image.open(io.BytesIO(f["jpeg"])).convert("RGB")
        depth = None
        if f["depth"]:
            depth = np.asarray(Image.open(io.BytesIO(f["depth"]))).repeat(2, axis=0).repeat(2, axis=1)
        for p in people:
            p["ref"] = img.crop(p["box"])
        with self.lock:
            tr = self.track
            for (rnd, kind, tid), value in self.qwen.answers():
                if rnd != self.round:
                    continue
                if kind == "fit":
                    self.fits.setdefault(tid, []).append(value)
                else:
                    tr.answer(tid, value)
            out = tr.update(t, people, depth, f["scan"], f["pose"][2])
            if self.click:
                self._clicked(t, people)
                out = tr.report(t, f["pose"][2])
            elif self.who and not tr.chosen:
                self._choose(t)
                out = tr.report(t, f["pose"][2])
            if tr.chosen and out["state"] == "follow":
                self.held_t = t
            if tr.chosen and not tr.knows_others:
                if out["state"] in ("search", "check"):     # can't be told from a stranger: choose again
                    self._choose(t)
                    out = tr.report(t, f["pose"][2])
                else:
                    self.maybe = None
            if tr.chosen and tr.knows_others and not self.qwen.busy:
                k = tr.question(t)
                if k:
                    mine, others = tr.target.show(k.print, True), tr.others.show(k.print, False)
                    if not (mine and others and self.qwen.ask((self.round, "same", k.id), "compare", mine, others, k.ref)):
                        tr.asking = None
            for e in tr.events[self.shown if self.shown <= len(tr.events) else 0:]:
                self._say("  " + e[1])
            self.shown = len(tr.events)
            self.seen = (f, people, out, self.maybe)
        return out

    def _clicked(self, t, people):
        (x, y), self.click = self.click, None
        hit = [p for p in people if p["box"][0] <= x <= p["box"][2] and p["box"][1] <= y <= p["box"][3]]
        if hit:
            p = min(hit, key=lambda p: (p["box"][2] - p["box"][0]) * (p["box"][3] - p["box"][1]))
            m = self.maybe
            if self.track.choose(p["box"]):
                if not (m and self.track.holder == m.id):   # not who the words led to, so the words don't help
                    self.who, self.anyone = CLICKED, False
                self.maybe = None
                self._say("Following the person you clicked.")
                return
        self._say("Nobody I can see there. Click on a box.")

    def _choose(self, t):
        """Look at everyone every 0.3 s until one person clearly fits the words best."""
        tr = self.track
        here = [k for k in tr.tracks if k.seen_t == t and k.hits >= 6 and not k.touching]
        if tr.chosen and len(here) == 1 and self.held_t is not None and t - self.held_t < BACK_SOON_S:
            if tr.choose(here[0].box):
                self.maybe = None
                self._say("Back again, and nobody else has been about: following on.")
            return
        if self.anyone and here:                            # "whoever comes first": the nearest one
            k = min(here, key=lambda k: math.hypot(k.x, k.y))
            if tr.choose(k.box):
                self.maybe = None
                self._say("Following the first person I saw.")
            return
        if self.who == CLICKED:                             # no words to go by: ask
            self.maybe = here[0] if len(here) == 1 else None
            return
        if not self.todo and t - self.glance >= 0.3:
            self.glance = t
            self.todo = [k for k in tr.tracks if k.seen_t == t and k.hits >= 3 and not k.touching]
        while self.todo and not self.qwen.busy:
            k = self.todo.pop(0)
            self.qwen.ask((self.round, "fit", k.id), "matches", self.who, k.ref)
        here = sorted(((sum(self.fits[k.id][-5:]) / len(self.fits[k.id][-5:]), k) for k in tr.tracks
                       if k.seen_t == t and len(self.fits.get(k.id, [])) >= 3), key=lambda f: -f[0])
        everyone = sum(k.seen_t == t and k.hits >= 3 for k in tr.tracks)
        self.maybe = None
        if not here or len(here) < everyone or here[0][0] < MAYBE_FIT:
            return
        lead = here[0][0] - here[1][0] if len(here) > 1 else 0.0
        if lead < CLEAR_LEAD and (here[0][0] < SURE_FIT or (len(here) > 1 and lead < 0.4)):
            self.maybe = here[0][1]
        else:
            if tr.choose(here[0][1].box):
                self._say('"%s" fits track %d best (%s). Click on someone else if that is wrong.'
                          % (self.who, here[0][1].id, ", ".join("%.1f" % h[0] for h in here)))

    def picture(self):
        """The newest picture with boxes drawn on it, as JPEG."""
        with self.lock:
            if self.seen is None:
                return None
            f, people, out, maybe = self.seen
        img = Image.open(io.BytesIO(f["jpeg"])).convert("RGB")
        d = ImageDraw.Draw(img)
        for p in people:
            d.rectangle(p["box"], outline=(255, 255, 255), width=1)
        c, k = COLOURS[out["state"]], out["track"]
        if maybe:
            d.rectangle(maybe.box, outline=COLOURS["check"], width=5)
        if k and out["state"] in ("follow", "check"):
            d.rectangle(k.box, outline=c, width=5)
        if out["bearing"] is not None:
            x = max(8, min(632, 320 - 600 * math.tan(max(-1.2, min(1.2, out["bearing"])))))
            d.polygon([(x - 10, 478), (x + 10, 478), (x, 456)], fill=c)
        b = io.BytesIO()
        img.save(b, "JPEG", quality=80)
        return b.getvalue()


class BlackBox(object):
    """Saves the pictures, depth and lidar around every loss, 2 s before to 3 s after, to find out why it happened.
    The same when you click on somebody while it follows, from 15 s before: it may have had the wrong person.
    They show whoever was there: they stay in pi_reports/ on this Mac, the newest 30 only."""

    WHERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "pi_reports", "lost")

    def __init__(self):
        self.last, self.until, self.held, self.dir = [], None, False, None

    def add(self, f, people, out, clicked=False):
        row = dict(t=f["t"], state=out["state"], bearing=out["bearing"], dist=out["dist"], doing=f.get("doing"), did=f.get("did"),
                   pose=f["pose"], people=[dict(box=p["box"], conf=p["conf"], outline=p["outline"]) for p in people],
                   target=list(out["track"].box) if out["track"] else None)
        row["scan"] = f["scan"]
        self.last = [x for x in self.last if f["t"] - x[0]["t"] < 15.0] + [(row, f["jpeg"], f["depth"])]
        if clicked and self.held and self.until is None:
            self.until = f["t"] + 3.0
            self.dir = os.path.join(self.WHERE, time.strftime("%m%d-%H%M%S") + "-click")
            self.keep = list(self.last)
            return
        if out["state"] == "follow":
            self.held = True
        elif self.held and out["state"] == "search" and self.until is None:
            self.held, self.until = False, f["t"] + 3.0
            self.dir = os.path.join(self.WHERE, time.strftime("%m%d-%H%M%S"))
            self.keep = [x for x in self.last if f["t"] - x[0]["t"] < 2.0]
            return
        if self.until is not None:
            self.keep.append(self.last[-1])
            if f["t"] > self.until:
                threading.Thread(target=self._save, args=(self.dir, self.keep), daemon=True).start()
                self.until, self.keep = None, []

    def _save(self, where, rows):
        os.makedirs(where, exist_ok=True)
        for i, (_, jpeg, depth) in enumerate(rows):
            with open("%s/%03d.jpg" % (where, i), "wb") as o:
                o.write(jpeg)
            if depth:
                with open("%s/%03d-depth.png" % (where, i), "wb") as o:
                    o.write(depth)
        with open(where + "/what.json", "w") as o:
            json.dump([r[0] for r in rows], o)
        for old in sorted(os.listdir(self.WHERE))[:-30]:
            shutil.rmtree(os.path.join(self.WHERE, old), ignore_errors=True)


# ---- the page ----
# Stands between two pictures. Long, so that it never turns up inside one: the browser would cut that one short.
MARK = b"follow-picture-7c1e5a9d2b"
PAGE = """<!doctype html><meta charset=utf-8><title>Follow</title><meta name=viewport content="width=device-width">
<style>body{font:16px system-ui;margin:24px auto;max-width:680px;padding:0 16px;color:#222}img{width:100%;border-radius:8px;background:#222;aspect-ratio:4/3;cursor:pointer}
form{display:flex;gap:8px;margin:12px 0}input{flex:1;min-width:0;font:inherit;padding:8px 10px;border:1px solid #888;border-radius:6px}
button{font:inherit;padding:8px 14px;border:1px solid #888;border-radius:6px;background:#eee;color:#222}#s{font-weight:600;min-height:1.5em}#i{color:#555;margin-top:12px}#m{min-height:1.5em}
#b{display:flex;gap:12px;margin:12px 0}#b button{flex:1;padding:18px;font-size:22px;font-weight:700;color:#fff;border:0}#go{background:#187a3a}#go:disabled{background:#999}#stop{background:#c02222}
.r{display:flex;gap:12px;align-items:center;margin:8px 0}.r span{flex:1;text-align:center}.r button{width:110px}
@media(prefers-color-scheme:dark){body{background:#181818;color:#eee}input,button{background:#2a2a2a;color:#eee}#i{color:#aaa}#b button{color:#fff}#go{background:#187a3a}#stop{background:#c02222}#go:disabled{background:#555}}</style>
<img id=v src=/video alt="What the robot sees"><form id=f><input id=w aria-label="Who to follow" placeholder="Follow... e.g. the person in the striped top"><button>Follow</button><button type=button id=n>Nobody</button></form>
<div id=s role=status></div><div id=m></div>
<div id=b><button id=go>GO</button><button id=stop>Stop</button></div>
<div class=r><button id=c>Closer</button><span id=k></span><button id=u>Further</button></div>
<div class=r><button id=sl>Slower</button><span id=t></span><button id=fa>Faster</button></div><div id=i></div>
<script>const $=i=>document.getElementById(i),post=(p,b)=>fetch(p,{method:'POST',body:JSON.stringify(b)});
$('f').onsubmit=e=>{e.preventDefault();if($('w').value.trim())post('/follow',{who:$('w').value.trim()})};$('n').onclick=()=>post('/follow',{who:null});
$('v').onclick=e=>{const r=$('v').getBoundingClientRect();post('/pick',{x:(e.clientX-r.left)/r.width*640,y:(e.clientY-r.top)/r.height*480})};
const d=b=>post('/drive',b),stop=()=>d({go:false});$('go').onclick=()=>d({go:true});$('stop').onclick=stop;
$('c').onclick=()=>d({closer:-0.1});$('u').onclick=()=>d({closer:0.1});$('sl').onclick=()=>d({faster:-0.1});$('fa').onclick=()=>d({faster:0.1});
document.addEventListener('keydown',e=>{if((e.key===' '&&e.target!==$('w'))||e.key==='Escape'){e.preventDefault();stop()}});
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop()});
setInterval(()=>fetch('/status').then(r=>r.json()).then(s=>{$('s').textContent=s.text;$('m').textContent=s.move;$('i').textContent=s.info;$('go').disabled=!s.ready||s.go;$('go').textContent=s.go?'Going':'GO';
$('k').textContent='Keeps '+s.keep.toFixed(1)+' m away';$('t').textContent='Up to '+s.top.toFixed(1)+' m/s'}).catch(()=>{$('s').textContent='live.py is not running';$('go').disabled=true}),400);</script>"""

WORDS = dict(follow="Got them", carried="Lost sight, the lidar still has them", coast="Just lost them", check="That may be them, checking", search="Looking for them")


class Page(BaseHTTPRequestHandler):
    app = None

    def log_message(self, *a):
        pass

    def _mine(self):
        """Only this Mac's own browser page may use this, not some other website open in it."""
        host = "127.0.0.1:%d" % self.server.server_port
        ok = self.headers.get("Host") in (host, host.replace("127.0.0.1", "localhost"))
        o = self.headers.get("Origin")
        if not ok or (o and o.split("//")[-1] != self.headers.get("Host")):
            self.send_error(403)
            return False
        return True

    def _send(self, body, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if not self._mine():
            return
        if self.path == "/":
            self._send(PAGE.encode(), "text/html")
        elif self.path == "/status":
            self.app.watched = time.time()
            self._send(json.dumps(self.app.status()).encode(), "application/json")
        elif self.path == "/video":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=%s" % MARK.decode())
            self.end_headers()
            last = None
            try:
                while True:
                    s = self.app.session.seen
                    if s is not None and s is not last:
                        last, j = s, self.app.session.picture()
                        self.wfile.write(b"--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % (MARK, len(j)) + j + b"\r\n")
                    time.sleep(0.03)
            except OSError:
                pass
        else:
            self.send_error(404)

    def do_POST(self):
        if not self._mine():
            return
        try:
            b = json.loads(self.rfile.read(min(4096, int(self.headers.get("Content-Length", 0)))))
            if self.path == "/follow":
                self.app.session.follow(str(b["who"])[:200] if b["who"] else None)
            elif self.path == "/pick":
                self.app.session.pick(float(b["x"]), float(b["y"]))
            elif self.path == "/drive":
                self.app.session.drive(b)
            else:
                return self.send_error(404)
            self._send(b"{}", "application/json")
        except (ValueError, KeyError, TypeError):
            self.send_error(400)


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def server_bind(self):
        """Without the standard version's name lookup, which can take 15 s and more here."""
        socketserver.TCPServer.server_bind(self)
        self.server_name, self.server_port = self.server_address[:2]


class App(object):
    def __init__(self, args):
        self.feed, self.qwen = Feed(args.port), Qwen()
        self.session = Session(self.qwen, args.who)
        self.session.changed = self.tell_drive
        self.rows, self.out, self.at, self.info = [], None, 0.0, ""
        self.watched, self.robot, self.went, self.box = 0.0, {}, 0.0, BlackBox()

    def status(self):
        s, live = self.session, time.time() - self.at < 1.0
        if not live:
            text = "Waiting for the robot..."
        elif s.who and s.maybe:
            text = 'Is this "%s"? Click on them if so.' % s.who
        elif s.track.chosen and self.out and self.out["state"] in WORDS:
            text = WORDS[self.out["state"]] + (", %.1f m away" % self.out["dist"] if self.out["dist"] else "")
        elif s.who:
            text = 'Looking for "%s"...' % s.who if self.qwen.ready else "Qwen is still loading. You can also click on someone."
        else:
            text = "Type who to follow, or click on them."
        r = self.robot if live else {}
        move = "" if not live else "The wheels are locked." if not r.get("drives") else \
            "Moving: %s%s" % (r.get("doing"), " (%s)" % r["note"] if r.get("note") else "") if s.go else s.why or "Standing still."
        return {"text": text, "info": self.info, "move": move, "go": s.go, "ready": bool(live and s.track.chosen and r.get("drives")),
                "keep": s.keep, "top": s.top}

    def tell_drive(self):
        s = self.session
        self.feed.tell({"drive": {"go": s.go, "keep": s.keep, "top": s.top}})

    def run(self, seconds, log):
        t0 = shown = time.time()
        n, took = 0, []
        while not seconds or time.time() - t0 < seconds:
            f = self.feed.next()
            s = self.session
            if time.time() - self.watched > PAGE_S:
                s.halt("nobody has the page open.")
            if self.at and time.time() - self.at > QUIET_S and f is None:
                s.halt("the robot went quiet.")
            if f is not None:
                a = time.time()
                if a - self.at > QUIET_S and self.at:
                    s.halt("the robot went quiet.")
                if s.go and f.get("held") and self.robot.get("held"):
                    if a - self.went > 1.0:                 # the robot wants GO pressed again
                        s.halt("the connection dropped for a moment.")
                elif not s.go:
                    self.went = a
                self.robot = f
                clicked = s.click is not None
                out = s.frame(f)
                k = out["track"]
                self.feed.tell({"target": {"t": f["t"], "state": out["state"], "alone": self.session.track.alone(f["t"]), "dist": out["dist"] and round(out["dist"], 3),
                                           "bearing": None if out["bearing"] is None else round(out["bearing"], 4)}})
                self.tell_drive()
                self.box.add(f, s.seen[1], out, clicked)
                self.out, self.at = out, time.time()
                took.append(self.at - a)
                n += 1
                if log:
                    self.rows.append(dict(n=f.get("n"), t=f["t"], state=out["state"], box=list(k.box) if k else None,
                                          bearing=out["bearing"], dist=out["dist"], legs=bool(k.legs) if k else None))
            if time.time() - shown > 1.0:
                q, self.qwen.took = self.qwen.took, []
                self.info = "%d pictures/s, %.0f ms each%s | robot %s" % (
                    n, 1e3 * np.median(took) if took else 0, ", Qwen %d questions/s, %.2f s each" % (len(q), np.median(q)) if q else "",
                    "%.1f V" % f["volts"] if f and f.get("volts") else "")
                if n:
                    print("[mac] %s | %s" % (self.info, self.status()["text"]), flush=True)
                shown, n, took = time.time(), 0, []


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("who", nargs="?", help='who to follow, e.g. "the person in the striped top"')
    ap.add_argument("--port", type=int, default=6520, help="where the robot's link comes out on this Mac")
    ap.add_argument("--page", type=int, default=6530)
    ap.add_argument("--seconds", type=float, default=0)
    ap.add_argument("--log", help="save what it decided for every picture")
    args = ap.parse_args()
    Page.app = app = App(args)
    server = Server(("127.0.0.1", args.page), Page)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print("Open http://127.0.0.1:%d" % args.page, flush=True)
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    try:
        app.run(args.seconds, args.log)
    except KeyboardInterrupt:
        pass
    if args.log:
        json.dump(app.rows, open(args.log, "w"))


if __name__ == "__main__":
    main()
