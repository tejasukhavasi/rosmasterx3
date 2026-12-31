"""Python side of people_finder.swift: JPEG in, list of people out."""
import base64
import json
import os
import struct
import subprocess

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC, EXE = os.path.join(HERE, "people_finder.swift"), os.path.join(HERE, "people_finder")


class PeopleFinder(object):
    def __init__(self):
        if not os.path.exists(EXE) or os.path.getmtime(EXE) < os.path.getmtime(SRC):
            print("Building the person finder (first time only, about a minute)...", flush=True)
            subprocess.run(["swiftc", "-O", SRC, "-o", EXE], check=True)
        self.p = subprocess.Popen([EXE], stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def find(self, jpeg):
        self.p.stdin.write(struct.pack("<I", len(jpeg)) + jpeg)
        self.p.stdin.flush()
        line = self.p.stdout.readline()
        if not line:
            raise RuntimeError("the person finder stopped")
        people = json.loads(line)
        for d in people:
            d["print"] = np.frombuffer(base64.b64decode(d["print"]), np.float32)
        return people

    def close(self):
        self.p.stdin.close()
        self.p.wait(timeout=5)
