"""The Mac's end of the live link (robot/link.py has the other), and what every page here shares."""
import json
import socket
import socketserver
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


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

    def tell(self, msg, wait=True):
        """wait False: leave it out when another message is still on its way, rather than send it late."""
        s = self.sock
        if s is not None and self.talking.acquire(wait):
            try:
                s.sendall((json.dumps(msg) + "\n").encode())
            except OSError:
                pass
            finally:
                self.talking.release()

    def next(self, timeout=0.5):
        with self.new:
            if self.frame is None:
                self.new.wait(timeout)
            f, self.frame = self.frame, None
            return f


class OwnPage(BaseHTTPRequestHandler):
    """A page for this Mac only."""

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


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def server_bind(self):
        """Without the standard version's name lookup, which can take 15 s and more here."""
        socketserver.TCPServer.server_bind(self)
        self.server_name, self.server_port = self.server_address[:2]
