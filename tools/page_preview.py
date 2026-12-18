"""Shows the web page without a robot.

    python tools/page_preview.py            then open http://localhost:8080

Good for working on web/index.html. A toy robot sits behind the page: it wobbles, drives, takes START, STOP, PUSH and
the settings, and sends the same messages as the firmware (src/app/web_server.cpp, src/app/telemetry.h).

With http://localhost:8080/?robot=192.168.4.1 the page talks to the real robot at that address instead.

Needs the standard library only.
"""

import argparse
import base64
import hashlib
import json
import math
import os
import random
import re
import select
import socketserver
import struct
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PORT = 8080
STEP_S = 0.002                      # one control step of the robot
CHART_EVERY = 5                     # a chart point every 5th step
NO_VALUE = -32768                   # "not computed" in a chart point
IDLE, ARMED, BALANCING = 0, 1, 2
MODES = ("idle", "armed", "balancing")


def clamp(value, limit):
    return max(-limit, min(limit, value))


def read_params():
    """The table of settings from src/app/params.cpp, with the default values from src/config.h."""
    config = open(os.path.join(ROOT, "src", "config.h"), encoding="utf-8").read()
    defaults = {m.group(1): float(m.group(2)) for m in re.finditer(r"(DEFAULT_\w+)\s*=\s*([-0-9.]+)f", config)}
    rows = []
    source = open(os.path.join(ROOT, "src", "app", "params.cpp"), encoding="utf-8").read()
    pattern = (r'\{"(\w+)",\s*&Params::\w+,\s*([-0-9.f]+),\s*([-0-9.f]+),\s*(DEFAULT_\w+),\s*([-0-9.f]+),'
               r'\s*"([^"]*)",\s*"([^"]*)"\}')
    for key, low, high, default, step, group, label in re.findall(pattern, source):
        number = lambda text: float(text.rstrip("f"))
        rows.append({"k": key, "g": group, "l": label, "min": number(low), "max": number(high),
                     "def": defaults[default], "step": number(step), "val": defaults[default]})
    return rows


class ToyRobot:
    """Enough of a robot to try every part of the page."""

    def __init__(self):
        self.params = read_params()
        self.version = 0
        self.step = 0
        self.mode = IDLE
        self.selected = 0
        self.leader = 0
        self.theta = 0.5
        self.omega = 0.0
        self.v = 0.0
        self.v_target = 0.0
        self.x = 0.0
        self.x_hold = 0.0
        self.w = 0.0
        self.w_target = 0.0
        self.heading = 0.0
        self.turn_left = 0.0
        self.drive = (0.0, 0.0)
        self.drive_at = 0.0
        self.wait_zero = True
        self.deadman = 0
        self.kick = 0.0
        self.armed_at = 0.0
        self.cuts = 0
        self.cut = ""
        self.started = time.time()
        self.rng = random.Random(1)
        self.points = []
        self.u = [0.0, 0.0, 0.0]            # %: PID, LQR, network

    def value(self, key):
        return next(p["val"] for p in self.params if p["k"] == key)

    def command(self, line):
        """One line from the page. Returns True if the page wants the table of settings back."""
        words = line.split()
        if not words:
            return False
        if words[0] == "d" and len(words) == 3:
            self.drive = (float(words[1]), float(words[2]))
            self.drive_at = time.time()
        elif words[0] == "stop":
            self.mode = IDLE
        elif words[0] == "arm" and self.mode == IDLE:
            self.mode, self.armed_at, self.cut = ARMED, time.time(), ""
        elif words[0] == "kick" and self.mode == BALANCING:
            self.kick = 1.0
        elif words[0] == "turn" and len(words) == 2 and self.mode == BALANCING:
            self.turn_left = float(words[1])
        elif words[0] == "sel" and len(words) == 2:
            self.selected = int(float(words[1]))
        elif words[0] == "set" and len(words) == 3:
            for p in self.params:
                if p["k"] == words[1]:
                    p["val"] = max(p["min"], min(p["max"], float(words[2])))
                    self.version += 1
            return True
        elif words[0] == "defaults":
            for p in self.params:
                p["val"] = p["def"]
            self.version += 1
            return True
        elif words[0] == "params":
            return True
        return False

    def advance(self, steps):
        now = time.time()
        for _ in range(steps):
            self.step += 1
            if self.mode == ARMED and now - self.armed_at > 0.6:
                self.start_balancing()
            if self.mode == BALANCING:
                self.drive_step(*self.asked(now))
                self.balance_step()
            else:
                self.lie_still()
            if self.step % CHART_EVERY == 0:
                self.points.append(self.chart_point())

    def start_balancing(self):
        self.mode, self.wait_zero = BALANCING, True
        self.x = self.x_hold = self.heading = 0.0
        self.v = self.v_target = self.w = self.w_target = 0.0

    def lie_still(self):
        self.leader, self.v_target, self.w_target, self.turn_left = 0, 0.0, 0.0, 0.0
        self.theta += (0.5 - self.theta) * 0.01 + self.rng.uniform(-0.01, 0.01)
        self.v *= 0.98
        self.u = [0.0, 0.0, 0.0]

    def asked(self, now):
        """Speed (m/s) and turn rate (deg/s) that the driver wants. As on the robot, both are zero when the commands
        stop coming, and after that until the controls have been let go once."""
        age = now - self.drive_at
        if age >= self.value("drive_hold") / 1000 and any(self.drive):
            self.deadman += 1
            self.drive, self.wait_zero = (0.0, 0.0), True
        if self.wait_zero and age < 0.3 and not any(self.drive):
            self.wait_zero = False
            return 0.0, 0.0
        return (0.0, 0.0) if self.wait_zero else self.drive

    def drive_step(self, v_asked, w_asked):
        if self.turn_left:
            w_asked = math.copysign(min(self.value("w_max"), 40.0), self.turn_left)
            self.turn_left -= w_asked * STEP_S
            if abs(self.turn_left) < 0.5:
                self.turn_left = 0.0
        v_asked = clamp(v_asked, self.value("drive_v_max"))
        w_asked = clamp(w_asked, self.value("w_max"))
        self.v_target += clamp(v_asked - self.v_target, self.value("drive_acc") * STEP_S)
        self.w_target += clamp(w_asked - self.w_target, self.value("w_acc") * STEP_S)
        was_driving = abs(self.v) > 0.02
        self.v += (self.v_target - self.v) * 0.012 + self.rng.uniform(-0.002, 0.002)
        self.w += (self.w_target - self.w) * 0.05 + self.rng.uniform(-0.5, 0.5)
        self.x += self.v * STEP_S
        self.heading += self.w * STEP_S
        if was_driving and abs(self.v) <= 0.02 and not v_asked:
            self.x_hold = self.x

    def balance_step(self):
        """Wobbles around the balance angle, leans while the speed changes and dips after a test push."""
        self.leader = self.selected
        lean = -8.0 * (self.v_target - self.v)
        target = 0.3 + lean + 0.25 * math.sin(self.step * 0.011) - 3.0 * self.kick
        self.kick *= 0.992
        self.omega = (target - self.theta) * 30 + self.rng.uniform(-3, 3)
        self.theta += self.omega * STEP_S
        pid = 30 * (self.theta - 0.3 - lean) + 0.3 * self.omega + 60 * self.v
        lqr = pid * 0.9 + self.rng.uniform(-2, 2)
        self.u = [pid, lqr, lqr + self.rng.uniform(-0.3, 0.3)]
        if abs(self.theta) > self.value("fall"):
            self.mode, self.cuts, self.cut = IDLE, self.cuts + 1, "fell over"

    def chart_point(self):
        """One point as ChartSample in src/app/telemetry.h."""
        def units(value, per_unit):
            return int(clamp(round(value * per_unit), 32767))

        on = self.mode == BALANCING
        flags = self.mode | (self.leader << 2) | (0x10 if on else 0) | (0x20 if self.v_target else 0)
        return struct.pack("<I11hBB", self.step, units(self.theta, 100), units(0.3, 100), units(self.omega, 10),
                           units(self.u[self.leader], 100), *[units(u, 100) if on else NO_VALUE for u in self.u],
                           units(self.v, 1000), units(self.v_target, 1000), units(self.w, 10),
                           units(self.w_target, 10), flags, 0)

    def chart_frame(self):
        points, self.points = self.points[:16], self.points[16:]
        return bytes([1, len(points), 0, 0]) + b"".join(points)

    def status(self):
        """The message of statusMessage() in src/app/page_messages.cpp."""
        return json.dumps({
            "t": "s", "mode": MODES[self.mode], "on": int(self.mode == BALANCING), "cut": self.cut, "cuts": self.cuts,
            "wd": 0, "ref": "", "refs": 0, "fault": "", "th": round(self.theta, 2), "om": round(self.omega, 1),
            "v": round(self.v, 3), "x": round(self.x, 3), "bat": 11.6, "bias": 1, "sel": self.selected,
            "lead": self.leader, "lqr": 1, "nn": 1, "lqrfb": 0, "nnfb": 0, "nnwhy": "",
            "drv": int(abs(self.v_target) > 0), "turn": int(bool(self.turn_left)), "zero": int(self.wait_zero),
            "dead": self.deadman, "vref": round(self.v_target, 3), "wref": round(self.w_target, 1),
            "head": round(self.heading, 1), "xhold": round(self.x_hold, 3), "u": round(self.u[self.leader], 1),
            "uturn": 0.0, "n": self.step, "miss": 0, "bus": 0, "gap": 2004, "lat": 640, "pv": self.version,
            "unsaved": 0, "up": int(time.time() - self.started), "heap": 180000, "vmax": self.value("drive_v_max"),
            "wmax": self.value("w_max"), "arm": 1})

    def params_text(self):
        return json.dumps({"t": "p", "pv": self.version, "list": self.params})


ROBOT = ToyRobot()


def frame(payload, binary):
    """One WebSocket frame from the server to the page."""
    head = bytes([0x82 if binary else 0x81])
    n = len(payload)
    if n < 126:
        head += bytes([n])
    elif n < 65536:
        head += bytes([126]) + struct.pack(">H", n)
    else:
        head += bytes([127]) + struct.pack(">Q", n)
    return head + payload


def page_frames(data):
    """Splits what the page has sent. Returns the complete frames as pairs (opcode, text) and the bytes left over."""
    frames = []
    while len(data) >= 6:                   # 2 bytes of header, 4 of mask, then the text
        opcode, length = data[0] & 0x0F, data[1] & 0x7F
        if length > 125 or len(data) < 6 + length:
            break
        mask, payload = data[2:6], data[6:6 + length]
        data = data[6 + length:]
        frames.append((opcode, bytes(b ^ mask[i % 4] for i, b in enumerate(payload)).decode("utf-8", "replace")))
    return frames, data


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        request = b""
        while b"\r\n\r\n" not in request:
            chunk = self.request.recv(4096)
            if not chunk:
                return
            request += chunk
        head = request.decode("latin-1")
        path = head.split(" ")[1].split("?")[0]
        key = re.search(r"Sec-WebSocket-Key:\s*(\S+)", head, re.I)
        if path == "/ws" and key:
            self.accept_websocket(key.group(1))
            self.serve_websocket()
        elif path == "/":
            self.send_page()
        else:
            self.request.sendall(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")

    def send_page(self):
        page = open(os.path.join(ROOT, "web", "index.html"), "rb").read()
        self.request.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
                             b"Cache-Control: no-cache\r\nContent-Length: " + str(len(page)).encode()
                             + b"\r\nConnection: close\r\n\r\n" + page)

    def accept_websocket(self, key):
        # The fixed text comes from the WebSocket standard, RFC 6455.
        digest = hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()
        self.request.sendall(b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                             b"Sec-WebSocket-Accept: " + base64.b64encode(digest) + b"\r\n\r\n")

    def serve_websocket(self):
        """Chart points 20 times a second, the status 4 times a second, and the commands of the page as they come."""
        data = b""
        last, passes = time.time(), 0
        while True:
            readable, _, _ = select.select([self.request], [], [], 0.05)
            if readable:
                chunk = self.request.recv(4096)
                if not chunk:
                    return
                frames, data = page_frames(data + chunk)
                for opcode, text in frames:
                    if opcode == 8:                             # the page says goodbye
                        return
                    if opcode == 1 and ROBOT.command(text):
                        self.request.sendall(frame(ROBOT.params_text().encode(), False))
            now = time.time()
            if now - last < 0.05:
                continue
            ROBOT.advance(round((now - last) / STEP_S))
            last = now
            passes += 1
            try:
                self.request.sendall(frame(ROBOT.chart_frame(), True))
                if passes % 5 == 0:
                    self.request.sendall(frame(ROBOT.status().encode(), False))
            except OSError:
                return


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("port", nargs="?", type=int, default=PORT, help="default %(default)s")
    port = ap.parse_args().port
    print("the page with a toy robot behind it: http://localhost:%d" % port, flush=True)
    Server(("127.0.0.1", port), Handler).serve_forever()
