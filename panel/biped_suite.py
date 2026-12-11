"""Biped Suite: one panel for the SG90 biped's six servos and its MPU-6050, over USB serial.

Start it with "Biped Suite.bat" (or the desktop shortcut). It talks to the suite firmware
(../firmware/, flashed from the Board page) on either board the robot can have: the ESP32-S3 on its
own USB port (303A:1001, found on its own) or the ESP32-WROVER-B through its CH340 USB chip. The
3D printer has a CH340 too, so the panel never opens a USB serial chip on a guess: only one named
as the robot on the Board page (USB port...), and never the port Cura found the printer on. Only one program can hold the port, and Cura tries every new USB serial
port it sees for a few minutes, looking for printers.

The pages, in order:
    Board       USB, the firmware, the MPU's wires and chip, brownouts
    Legs        both legs: centre, trim, gain, direction test and confirm, sweeps; save to flash
    Gyro        2 s still, offsets saved
    Accel       the six sides
    Mounting    which way the MPU board faces in the robot (deck level, then tipped forward)
    Stand       all six at 0 on the desk: the IMU shows how far the trims leave it leaning,
                and levels it with the hip, knee or ankle trims
    Pose        drive all six, a live picture of the robot, saved poses, recordings for the sim
    Export      biped_calibration.json and the MuJoCo model in sim/

Esc, Space or the red STOP make every servo limp at once, and so does closing the window.
python biped_suite.py --demo runs it against a pretend board (fake_board.py).
"""
import argparse
import collections
import csv
import ctypes
import datetime
import hashlib
import json
import math
import os
import queue
import re
import select
import shutil
import socket
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, simpledialog

import serial
from serial.tools import list_ports

try:
    import walk_report        # the recordings compared (walk_report.py, next to this file)
except ImportError:           # numpy missing: the panel works without it
    walk_report = None

HERE = os.path.dirname(os.path.abspath(__file__))
FW_DIR = os.path.normpath(os.path.join(HERE, "..", "firmware"))   # the repository's firmware/
SIM_DIR = os.path.join(HERE, "sim")
CAL_FILE = os.path.join(HERE, "biped_calibration.json")
POSES_FILE = os.path.join(HERE, "poses.json")
STATE_FILE = os.path.join(HERE, "suite_state.json")
REC_DIR = os.path.join(HERE, "recordings")
PLAN_FILE = os.path.join(HERE, "walk_plan.json")   # a walk plan for the Walk page: one click a step (WalkPage)
# PlatformIO's own command: where its installer puts it (Windows, then macOS/Linux), else on the PATH.
PIO = next((p for p in (os.path.join(os.path.expanduser("~"), ".platformio", "penv", "Scripts", "pio.exe"),
                        os.path.join(os.path.expanduser("~"), ".platformio", "penv", "bin", "pio"))
            if os.path.exists(p)), None) or shutil.which("pio") or "pio"
BOARD_USB = (0x303A, 0x1001)          # ESP32-S3 on its own USB port
# USB serial chips a board like the ESP32-WROVER-DEV talks through. Printers and other gadgets
# use the same ones (the 3D printer is a CH340 too), so a port with one of these is only opened
# once you have said it is the robot, and never if Cura found the printer on it.
BRIDGES = {(0x1A86, 0x7523): "CH340", (0x1A86, 0x55D4): "CH9102", (0x1A86, 0x5523): "CH341",
           (0x10C4, 0xEA60): "CP210x", (0x0403, 0x6001): "FTDI", (0x0403, 0x6015): "FTDI"}
CURA_LOGS = os.path.join(os.environ.get("APPDATA", ""), "cura")
_printer = {"mtime": None, "port": None}


def printer_port():
    """The 3D printer's port: the last one UltiMaker Cura found a printer on (its log says "Detected baud
    rate ... on serial COMx"). Cura is the only thing that knows: the printer's CH340 looks exactly like
    the WROVER board's, and its COM number changes with the USB socket. Only the newest log line counts, and only Marlin answers Cura's probe, so the robot is
    never taken for the printer."""
    try:
        logs = [os.path.join(CURA_LOGS, d, "cura.log") for d in os.listdir(CURA_LOGS)]
        log = max((p for p in logs if os.path.exists(p)), key=os.path.getmtime)
        mtime = os.path.getmtime(log)
        if mtime != _printer["mtime"]:
            with open(log, "rb") as f:
                f.seek(max(0, os.path.getsize(log) - 512 * 1024))
                tail = f.read().decode("utf-8", "replace")
            found = re.findall(r"Detected baud rate \d+ on serial (COM\d+)", tail)
            _printer.update(mtime=mtime, port=found[-1] if found else _printer["port"])
    except (OSError, ValueError):
        pass
    return _printer["port"]


def not_robot_ports():
    """Ports the panel never opens or offers: the printer, whichever COM number it has today."""
    p = printer_port()
    return {p} if p else set()


BAUD = 460800                         # the WROVER-B's UART (board.h); the S3's own USB ignores it
STILL_S = 10                                      # the Walk page's gyro still test, seconds
FW_ENVS = {"s3": "suite", "bridge": "wrover"}   # firmware/platformio.ini environment for each
BOARD_ENVS = {"esp32-s3": "suite", "esp32-wrover": "wrover"}   # the same, from the board's @hello (over WiFi)

KEYS = ["lh", "lk", "la", "rh", "rk", "ra"]
PART = {"h": "Hip", "k": "Knee", "a": "Ankle"}
PINS = {"lh": 4, "lk": 5, "la": 6, "rh": 7, "rk": 15, "ra": 16}
LEGS = [("l", "Left leg"), ("r", "Right leg")]
FACES = ["X up", "X down", "Y up", "Y down", "Z up", "Z down"]
FACE_HOW = ["on its edge, X arrow to the ceiling", "on its edge, X arrow to the desk",
            "on its edge, Y arrow to the ceiling", "on its edge, Y arrow to the desk",
            "flat, chip side up", "flat, chip side down"]
SQUARE = 0.35
SOURCES = ["none", "built into the firmware", "saved on the board", "measured at power-up"]
POLL_PING_S = 0.5                     # the board stops a walk when it hears nothing for 2 s
WIFI_PORT, FIND_PORT = 3333, 3334     # the board's TCP port for the panel, and its UDP "biped?" answer
CONNECT_MODES = [("auto", "USB if it's plugged in, otherwise WiFi"), ("usb", "USB only"), ("wifi", "WiFi only")]
IP_RE = re.compile(r"\b(?:\d{1,3}\.){3}\d{1,3}\b")
IP_MASK, NAME_MASK = "•••.•••.•.•••", '"••••••••"'   # fixed lengths: a mask that tells nothing about what it hides
BENCH_MAX = 60

# Leg geometry for the picture of the robot, mm, from cad/params.py (robot frame: X forward,
# Y left, Z up, floor at 0, standing straight).
HIP_Z, KNEE_Z, ANKLE_Z = 76.0, 36.0, 21.0
LEG_Y = 14.8                          # hip and ankle-roll axes, each side of the centreline
FOOT_Y = (4.0, 45.0)                  # inner and outer edge of each foot
FOOT_X = (-40.0, 40.0)
DECK = (-40.0, 40.0, -46.0, 46.0, 84.0, 89.4)


# ---- small vector helpers --------------------------------------------------------

def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def norm(v):
    return math.sqrt(dot(v, v))


def unit(v):
    n = norm(v)
    return [c / n for c in v]


def angle(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, dot(unit(a), unit(b))))))


BOARD_AXES = [("the X arrow", (1, 0, 0)), ("against the X arrow", (-1, 0, 0)),
              ("the Y arrow", (0, 1, 0)), ("against the Y arrow", (0, -1, 0)),
              ("the chip side", (0, 0, 1)), ("the back of the board", (0, 0, -1))]


def nearest_axis(v):
    name, ax = min(BOARD_AXES, key=lambda na: angle(v, na[1]))
    return name, angle(v, ax)


def side_of(v):
    """Which of the six sides the board is sitting on, from a raw accel reading; None if not square."""
    k = max(range(3), key=lambda i: abs(v[i]))
    others = max(abs(v[i]) for i in range(3) if i != k)
    if abs(v[k]) < 0.5 or others > SQUARE * abs(v[k]):
        return None
    return 2 * k + (0 if v[k] > 0 else 1)


def mounting(up, lean):
    """Rows forward, left, up in board axes, from gravity with the deck level and tipped forward.

    Tipping forward swings "up" toward the robot's back, so what changed between the two
    readings, minus its share along up, points forward."""
    u = unit(up)
    d = [a - b for a, b in zip(u, unit(lean))]
    along = dot(d, u)
    f = unit([d[i] - along * u[i] for i in range(3)])
    return [f, cross(u, f), u]


def rot_y(deg, p):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [c * p[0] + s * p[2], p[1], -s * p[0] + c * p[2]]


def rot_x(deg, p):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [p[0], c * p[1] - s * p[2], s * p[1] + c * p[2]]


def leg_points(side, hip, knee, ankle):
    """Hip, knee, ankle and the four sole corners of one leg, robot frame, mm.

    The same joint conventions as cad/assembly.py: the thigh turns by -hip about Y, the shin by
    knee - hip, and the foot rolls about the leg's ankle axis (+X on the left, -X on the right)."""
    s = 1 if side == 0 else -1
    h = [0.0, s * LEG_Y, HIP_Z]
    k = [h[i] + d for i, d in enumerate(rot_y(-hip, [0, 0, KNEE_Z - HIP_Z]))]
    a = [k[i] + d for i, d in enumerate(rot_y(knee - hip, [0, 0, ANKLE_Z - KNEE_Z]))]
    sole = []
    for x, y in ((FOOT_X[0], FOOT_Y[0]), (FOOT_X[1], FOOT_Y[0]), (FOOT_X[1], FOOT_Y[1]), (FOOT_X[0], FOOT_Y[1])):
        p = [x, s * y - s * LEG_Y, -ANKLE_Z]
        p = rot_x(s * ankle, p)
        p = rot_y(knee - hip, p)
        sole.append([a[i] + p[i] for i in range(3)])
    return h, k, a, sole


# ---- the link to the board ---------------------------------------------------------

def port_kind(p):
    """"s3" for the ESP32-S3's own USB port, "bridge" for a USB serial chip, None for anything else."""
    if (p.vid, p.pid) == BOARD_USB:
        return "s3"
    return "bridge" if (p.vid, p.pid) in BRIDGES else None


def find_port(pinned=None, not_robot=()):
    """The robot's port and what kind it is, plus the USB serial chips nobody has named yet.

    A pinned port (you said it's the robot) is the only one used while it is plugged in.
    Otherwise the S3's own USB port is found on its own; a USB serial chip never is."""
    ports = list_ports.comports()
    printer = not_robot_ports()
    kinds = {p.device: port_kind(p) for p in ports}
    unknown = [(p.device, f"{p.description} ({BRIDGES[(p.vid, p.pid)]})") for p in ports
               if kinds[p.device] == "bridge" and p.device != pinned and p.device not in not_robot
               and p.device not in printer]
    if pinned and pinned in kinds and pinned not in printer:
        return pinned, kinds[pinned] or "bridge", unknown
    if not pinned:
        for p in ports:
            if kinds[p.device] == "s3":
                return p.device, "s3", unknown
    return None, None, unknown


def open_port(name):
    if name in not_robot_ports():
        raise serial.SerialException(f"{name} is the 3D printer (Cura found it there): never opened")
    s = serial.Serial()
    s.port, s.baudrate, s.timeout, s.write_timeout = name, BAUD, 0.02, 1
    s.dtr = s.rts = False             # toggling these resets the board or drops it into boot mode
    s.open()
    return s


class TcpPort:
    """The board over WiFi, looking like the serial port to Link.serve: read, in_waiting, write."""

    def __init__(self, ip, port=WIFI_PORT, timeout=1.5):
        self.sock = socket.create_connection((ip, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(1.0)
        self.buf = b""

    def _pull(self, wait):
        r, _, _ = select.select([self.sock], [], [], wait)
        if r:
            d = self.sock.recv(65536)
            if not d:
                raise OSError("the board closed the WiFi link")
            self.buf += d

    @property
    def in_waiting(self):
        self._pull(0)
        return len(self.buf)

    def read(self, n=1):
        if not self.buf:
            self._pull(0.02)          # like the serial port's 20 ms timeout
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def write(self, data):
        self.sock.sendall(data)

    def flush(self):
        pass

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


def find_boards(wait=0.8, also=()):
    """Asks the local networks "biped?" (UDP broadcast) and returns {ip: boot id} of every suite board
    that answers. Only boards that joined a network (Board page, Set up WiFi) answer."""
    targets = {"255.255.255.255", *also}
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            a = info[4][0].split(".")
            if a[0] != "127":
                targets.add(".".join(a[:3] + ["255"]))     # each adapter's /24 broadcast
    except OSError:
        pass
    found = {}
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        s.bind(("", 0))
        for t in targets:
            try:
                s.sendto(b"biped?\n", (t, FIND_PORT))
            except OSError:
                pass
        end = time.monotonic() + wait
        while time.monotonic() < end:
            r, _, _ = select.select([s], [], [], max(0.0, end - time.monotonic()))
            if not r:
                break
            data, (ip, _) = s.recvfrom(256)
            p = data.decode("ascii", "replace").split()
            if len(p) >= 2 and p[0] == "biped_suite":
                found[ip] = p[2] if len(p) > 2 else ""
    except OSError:
        pass
    finally:
        s.close()
    return found


class Link(threading.Thread):
    """Owns the link to the board: the USB port, or TCP over WiFi. Posts ("link", state, port),
    ("at", tag, args), ("line", text) and ("found", ip) when a WiFi search finds the board.

    States: missing, busy (another program has the port), connecting, ready, wrong (some other
    sketch: no @hello), silent, paused (closed for flashing). The port is "COM3" (say) or "WiFi <ip>"."""

    def __init__(self, demo=False):
        super().__init__(daemon=True)
        self.events = queue.Queue()
        self.out = collections.deque()
        self.lock = threading.Lock()
        self.quit = threading.Event()
        self.pause = threading.Event()
        self.switch = threading.Event()  # let go of the link (no x: the servos keep what they're doing)
        self.link = None
        self.demo = demo
        self.mode = "auto"               # CONNECT_MODES
        self.wifi_ip = None              # where the board was last seen on WiFi
        self.find_also = ()              # extra addresses to ask "biped?" (tests)
        self.search_next = False
        self.usb_port = None             # the port you named as the robot (a USB serial chip)
        self.not_robot = set()           # ports you said are not the robot: never asked about again
        self.kind = None                 # what the port in use is: "s3", "bridge" or None (WiFi, demo)
        self.unknown_seen = ()           # USB serial chips already asked about while unplugged/unnamed

    def send(self, cmd):
        with self.lock:
            self.out.append(cmd)

    def stop_now(self):
        """Cut the signal: goes ahead of, and throws away, anything still waiting."""
        with self.lock:
            self.out.clear()
            self.out.append("x")

    def set_link(self, state, port=""):
        if (state, port) != self.link:
            self.link = (state, port)
            self.events.put(("link", state, port))

    def run(self):
        while not self.quit.is_set():
            if self.pause.is_set():
                self.set_link("paused")
                self.quit.wait(0.3)
                continue
            self.switch.clear()
            port, opener = None, None
            self.kind = None
            if self.demo:
                import fake_board
                port, opener = "demo board", fake_board.FakeSerial
            elif self.mode != "wifi":
                port, self.kind, unknown = find_port(self.usb_port, self.not_robot)
                names = tuple(d for d, _ in unknown)
                if names != self.unknown_seen:
                    self.unknown_seen = names
                    if unknown and not port:
                        self.events.put(("pick_port", unknown))   # a note in the log; nothing opened
            if not port and not self.demo and self.mode != "usb":
                ip = self.wifi_target()
                if ip:
                    port, opener = f"WiFi {ip}", (lambda ip=ip: TcpPort(ip))
            if not port:
                self.set_link("missing")
                self.quit.wait(0.4)
                continue
            try:
                s = opener() if opener else open_port(port)
            except (serial.SerialException, OSError) as e:
                self.set_link("busy" if "denied" in str(e).lower() else "missing", port)
                if port.startswith("WiFi"):
                    self.search_next = True    # not where it was: ask the network next time
                self.quit.wait(0.6)
                continue
            try:
                self.serve(s, port)
            except (serial.SerialException, OSError):
                self.set_link("missing")
            finally:
                with self.lock:
                    self.out.clear()       # never replay old commands after a reconnect
                try:
                    s.close()
                except (serial.SerialException, OSError):
                    pass

    def wifi_target(self):
        """The board's WiFi address: where it was last, or, every other try, whatever answers a search."""
        if self.wifi_ip and not self.search_next:
            return self.wifi_ip
        self.search_next = False
        found = find_boards(also=self.find_also)
        if not found:
            return self.wifi_ip
        ip = self.wifi_ip if self.wifi_ip in found else sorted(found)[0]
        if ip != self.wifi_ip:
            self.wifi_ip = ip
            self.events.put(("found", ip))
        return ip

    def serve(self, s, port):
        buf = b""
        opened = heard = asked = pinged = time.monotonic()
        hello = False
        wifi = port.startswith("WiFi")
        with self.lock:
            self.out.clear()
        self.set_link("connecting", port)
        s.write(b"~\nui on\n")            # "~" spoils any half-typed line left on the board
        while True:
            if self.quit.is_set() or self.pause.is_set():
                s.write(b"x\nui off\n")    # never leave a servo powered with nobody watching
                s.flush()
                time.sleep(0.15)
                return
            if self.switch.is_set():
                self.set_link("switching", port)
                return                     # changing how we connect: the servos keep what they're doing
            if wifi and hello and time.monotonic() - heard > 8:
                raise OSError("no answer over WiFi")      # start again: maybe its address changed
            if wifi and not hello and time.monotonic() - opened > 6:
                self.search_next = True
                raise OSError("something on that address, but not the suite")
            with self.lock:
                cmds = list(self.out)
                self.out.clear()
            if cmds:
                s.write("".join(c + "\n" for c in cmds).encode())
            now = time.monotonic()
            if hello and now - pinged > POLL_PING_S:
                s.write(b"ping\n")
                pinged = now
            buf += s.read(s.in_waiting or 1)
            if not hello and now - asked > 2.5:
                s.write(b"ui on\n")
                asked = now
                if now - opened > 6:
                    self.set_link("wrong", port)
            if hello and now - heard > 4:
                self.set_link("silent", port)
                if now - asked > 2.5:      # a board that restarted is quiet until it hears "ui on" again
                    s.write(b"ui on\n")
                    asked = now
            while b"\n" in buf:
                one, buf = buf.split(b"\n", 1)
                line = one.decode("utf-8", "replace").rstrip()
                if not line.strip():
                    continue
                if "�" in line or any(ord(c) < 32 and c != "\t" for c in line):
                    continue                   # the WROVER's boot ROM talks at 115200: noise at our speed
                heard = time.monotonic()
                if line.startswith("@"):
                    parts = line[1:].split()
                    if not parts:
                        continue
                    if parts[0] == "hello":
                        hello = parts[1:2] == ["biped_suite"]
                    if hello:
                        self.set_link("ready", port)
                        self.events.put(("at", parts[0], parts[1:]))
                elif "~" not in line:
                    if hello and line.startswith("BIPED SUITE  "):
                        s.write(b"ui on\n")   # its start-up banner: it restarted, ask for the state again
                    self.events.put(("line", line))


# ---- the look ------------------------------------------------------------------------

BG, CARD, EDGE, TEXT, DIM = "#14181f", "#1d232d", "#2c3542", "#e8edf4", "#8d9bb0"
BTN, BTN_HI, BLUE, GREEN, AMBER, RED, RED_HI = "#2b3442", "#384456", "#4c9dff", "#3ecf8e", "#f2b84b", "#e5484d", "#f2686c"
GO, GO_HI, ORANGE = "#23456e", "#2d5688", "#f08a3c"
FONT, MONO = "Segoe UI", "Consolas"


def button(parent, text, cmd, bg=BTN, hi=BTN_HI, fg=TEXT, size=10, bold=False, **kw):
    b = tk.Button(parent, text=text, command=cmd, bg=bg, fg=fg, activebackground=hi, activeforeground=fg,
                  disabledforeground="#5a6678", relief="flat", bd=0, highlightthickness=0, takefocus=0, cursor="hand2",
                  font=(FONT, size, "bold" if bold else "normal"), **{"padx": 10, "pady": 5, **kw})
    b.bind("<Enter>", lambda e: b["state"] == "normal" and b.config(bg=b.hi))
    b.bind("<Leave>", lambda e: b.config(bg=b.base if b["state"] == "normal" else BTN))
    b.base, b.hi = bg, hi
    return b


def enable(b, on):
    if (b["state"] == "normal") != bool(on):
        b.config(state="normal" if on else "disabled", bg=b.base if on else BTN)


def recolour(b, bg, hi, fg=TEXT):
    if (b.base, b["fg"]) != (bg, fg):
        b.base, b.hi = bg, hi
        if b["state"] == "normal":
            b.config(bg=bg)
        b.config(fg=fg, activebackground=hi, activeforeground=fg)


def label(parent, text="", fg=TEXT, size=10, bold=False, bg=None, font=None, **kw):
    kw.setdefault("anchor", "w")
    return tk.Label(parent, text=text, fg=fg, bg=bg or parent["bg"], justify="left",
                    font=font or (FONT, size, "bold" if bold else "normal"), **kw)


def card(parent, **pack):
    c = tk.Frame(parent, bg=CARD, padx=14, pady=10, highlightthickness=1, highlightbackground=EDGE)
    c.pack(**{"fill": "x", "pady": (0, 10), **pack})
    return c


def deg(v):
    """+0.0° rather than -0.0° for a tiny negative."""
    return f"{round(v, 1) + 0.0:+.1f}°"


def mark(ok):
    return ("✔", GREEN) if ok is True else ("✖", RED) if ok is False else ("•", DIM)


class Eye(tk.Canvas):
    """The show/hide eye for the board's address and WiFi name: crossed out while they're hidden."""

    def __init__(self, parent, command, w=30, h=20):
        super().__init__(parent, width=w, height=h, bg=parent["bg"], highlightthickness=0, cursor="hand2")
        self.w, self.h = w, h
        self.bind("<Button-1>", lambda e: command())

    def draw(self, shown):
        self.delete("all")
        w, h = self.w, self.h
        col = AMBER if shown else DIM
        self.create_polygon(2, h / 2, w / 2, 1, w - 2, h / 2, w / 2, h - 1, smooth=True, outline=col, fill="", width=2)
        self.create_oval(w / 2 - 4, h / 2 - 4, w / 2 + 4, h / 2 + 4, fill=col, outline=col)
        if not shown:
            self.create_line(5, h - 2, w - 5, 2, fill=self["bg"], width=5)     # a gap either side of the slash
            self.create_line(5, h - 2, w - 5, 2, fill=col, width=2)


class Bar(tk.Canvas):
    """A plain progress bar, 0 to 1."""

    def __init__(self, parent, width=320, height=10, color=BLUE):
        super().__init__(parent, width=width, height=height, bg=EDGE, highlightthickness=0)
        self.w, self.h = width, height
        self.fill = self.create_rectangle(0, 0, 0, height, fill=color, width=0)

    def set(self, frac, color=None):
        self.coords(self.fill, 0, 0, max(0.0, min(1.0, frac)) * self.w, self.h)
        if color:
            self.itemconfig(self.fill, fill=color)


class Slider(tk.Canvas):
    """The blue handle is where the servo was told to go, the green line is where it is now."""
    H, PAD = 40, 14

    def __init__(self, parent, on_drag, bg=CARD):
        super().__init__(parent, height=self.H, bg=bg, highlightthickness=0, takefocus=0)
        self.on_drag = on_drag
        self.lo, self.hi, self.value, self.actual, self.enabled, self.dragging = -30, 30, 0.0, 0.0, False, False
        self.bind("<Button-1>", self.press)
        self.bind("<B1-Motion>", self.move)
        self.bind("<ButtonRelease-1>", lambda e: setattr(self, "dragging", False))
        self.bind("<Configure>", lambda e: self.draw())

    def x(self, v):
        w = self.winfo_width() - 2 * self.PAD
        return self.PAD + w * (min(max(v, self.lo), self.hi) - self.lo) / max(1e-6, self.hi - self.lo)

    def press(self, e):
        if self.enabled:
            self.dragging = True
            self.move(e)

    def move(self, e):
        if not (self.dragging and self.enabled):
            return
        w = max(1, self.winfo_width() - 2 * self.PAD)
        v = self.lo + (e.x - self.PAD) / w * (self.hi - self.lo)
        v = round(min(max(v, self.lo), self.hi) * 2) / 2
        if abs(v) < (self.hi - self.lo) / 80:
            v = 0.0                                   # easy to land on centre
        self.value = v
        self.on_drag(v)
        self.draw()

    def draw(self):
        self.delete("all")
        y = 14
        self.create_line(self.x(self.lo), y, self.x(self.hi), y, fill=EDGE, width=6, capstyle="round")
        self.create_line(self.x(0), y - 7, self.x(0), y + 7, fill=EDGE, width=2)
        if self.enabled:
            self.create_line(self.x(0), y, self.x(self.value), y, fill=BLUE, width=6, capstyle="round")
            h = self.x(self.value)
            self.create_oval(h - 8, y - 8, h + 8, y + 8, fill=BLUE, outline="")
            a = self.x(self.actual)
            self.create_line(a, y - 12, a, y + 12, fill=GREEN, width=3)
        w = self.winfo_width()
        self.create_text(2, self.H - 6, text=f"{self.lo:+.0f}°", fill=DIM, font=(FONT, 8), anchor="w")
        self.create_text(w - 2, self.H - 6, text=f"{self.hi:+.0f}°", fill=DIM, font=(FONT, 8), anchor="e")
        if 30 < self.x(0) < w - 30:
            self.create_text(self.x(0), self.H - 6, text="0", fill=DIM, font=(FONT, 8))


def dial(c, title, value, neg, pos, w=280, h=170, good=2.0):
    """A half-circle gauge, -60 to +60 degrees."""
    c.delete("all")
    cx, cy, r = w / 2, h - 34, min(w / 2 - 20, h - 50)
    c.create_arc(cx - r, cy - r, cx + r, cy + r, start=0, extent=180, style="arc", outline=EDGE, width=10)
    for deg in range(-60, 61, 15):
        a = math.radians(90 - deg * 1.5)
        c.create_line(cx + (r - 18) * math.cos(a), cy - (r - 18) * math.sin(a), cx + (r - 8) * math.cos(a),
                      cy - (r - 8) * math.sin(a), fill=DIM if deg else TEXT, width=2 if deg == 0 else 1)
    v = max(-60.0, min(60.0, value))
    a = math.radians(90 - v * 1.5)
    col = GREEN if abs(value) < good else BLUE
    c.create_line(cx, cy, cx + (r - 14) * math.cos(a), cy - (r - 14) * math.sin(a), fill=col, width=4, capstyle="round")
    c.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, fill=col, width=0)
    c.create_text(12, 14, text=title, fill=TEXT, font=(FONT, 11, "bold"), anchor="w")
    c.create_text(cx, cy + 20, text=f"{value:+.1f}°", fill=col, font=(FONT, 15, "bold"))
    c.create_text(cx - r, cy + 10, text=f"- {neg}", fill=DIM, font=(FONT, 9), anchor="w")
    c.create_text(cx + r, cy + 10, text=f"{pos} +", fill=DIM, font=(FONT, 9), anchor="e")


class Twin(tk.Canvas):
    """The robot as the board says it is: side view and front view, joint angles from the servos,
    the body tilted by the IMU's pitch and roll, the lowest point on the floor."""

    def __init__(self, parent, width=560, height=300, bg=CARD):
        super().__init__(parent, width=width, height=height, bg=bg, highlightthickness=1, highlightbackground=EDGE)
        self.w, self.h = width, height

    def draw(self, angles, on, pitch=0.0, roll=0.0, note=""):
        self.delete("all")
        legs = [leg_points(s, *angles[3 * s:3 * s + 3]) for s in (0, 1)]
        d = DECK
        deck = [[x, y, z] for x in d[0:2] for y in d[2:4] for z in d[4:6]]

        def tilt(p):
            return rot_y(pitch, rot_x(-roll, p))          # pitch + tips the top forward, roll + to the left

        pts = [tilt(p) for p in deck]
        legs = [(tilt(h), tilt(k), tilt(a), [tilt(p) for p in sole]) for h, k, a, sole in legs]
        floor = min(p[2] for leg in legs for p in leg[3])
        scale = min((self.w / 2 - 30) / 130, (self.h - 50) / 110)
        views = [("Side (front to the right)", 0, self.w * 0.25), ("Front (its left on your right)", 1, self.w * 0.75)]
        base = self.h - 26
        for title, axis, cx in views:
            def px(p, axis=axis, cx=cx):
                return cx + (p[0] if axis == 0 else -p[1]) * scale, base - (p[2] - floor) * scale
            self.create_text(cx, 14, text=title, fill=DIM, font=(FONT, 9))
            self.create_line(cx - 120 * scale / 1.6, base, cx + 120 * scale / 1.6, base, fill=EDGE, width=2)
            xs = [px(p) for p in pts]
            self.create_polygon(*[c for p in self._hull(xs) for c in p], fill="#33415a", outline=DIM)
            order = (1, 0) if axis == 0 else (0, 1)           # the near leg drawn last
            for s in order:
                h, k, a, sole = legs[s]
                col = BLUE if s == 0 else ORANGE
                powered = all(on[3 * s:3 * s + 3])
                wid = 5 if powered else 3
                c = col if powered else DIM
                for p0, p1 in ((h, k), (k, a)):
                    self.create_line(*px(p0), *px(p1), fill=c, width=wid, capstyle="round")
                foot = [px(p) for p in sole]
                self.create_polygon(*[v for p in self._hull(foot) for v in p], fill="", outline=c, width=2)
                for p in (h, k, a):
                    x, y = px(p)
                    self.create_oval(x - 4, y - 4, x + 4, y + 4, fill=c, outline="")
        self.create_text(10, self.h - 10, text="blue: left leg   orange: right leg   grey: limp", fill=DIM,
                         font=(FONT, 8), anchor="w")
        if note:
            self.create_text(self.w - 10, self.h - 10, text=note, fill=AMBER, font=(FONT, 8), anchor="e")

    @staticmethod
    def _hull(points):
        pts = sorted(set((round(x, 1), round(y, 1)) for x, y in points))
        if len(pts) < 3:
            return pts

        def turn(o, a, b):
            return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
        lower, upper = [], []
        for p in pts:
            while len(lower) >= 2 and turn(lower[-2], lower[-1], p) <= 0:
                lower.pop()
            lower.append(p)
        for p in reversed(pts):
            while len(upper) >= 2 and turn(upper[-2], upper[-1], p) <= 0:
                upper.pop()
            upper.append(p)
        return lower[:-1] + upper[:-1]


# ---- the pages -------------------------------------------------------------------------

class Page(tk.Frame):
    name = ""

    def __init__(self, app, title, intro):
        super().__init__(app.body, bg=BG)
        self.app = app
        label(self, title, size=17, bold=True).pack(anchor="w")
        label(self, intro, fg=DIM, size=10, wraplength=1040).pack(anchor="w", pady=(2, 10))

    def state(self):
        """("done" | "todo" | "warn", a few words) for the list on the left."""
        return "todo", ""

    def shown(self):
        """The page was opened: may ask the board for things."""

    def update_view(self):
        """Something on the board changed: redraw, never send."""
        self.shown()

    def at(self, tag, a):
        pass

    def live(self, v):
        pass

    def tick(self):
        pass


class BoardPage(Page):
    name = "Board"

    def __init__(self, app):
        super().__init__(app, "Board, firmware and wiring",
                         "Plug the ESP32-S3 into USB. The panel finds it on its own. If the board has something else on "
                         "it (another sketch, or nothing yet), flash the suite firmware from here: it drives both legs "
                         "and the MPU at once. Calibrations already saved on the board are kept. Set up WiFi once (over USB) and the panel reaches the robot with the cable off; "
                         "with the cable off, Flash sends the firmware over WiFi (the servos go limp first).")
        c = card(self)
        self.rows = {}
        for key, text in [("usb", "Board link"), ("fw", "Suite firmware"), ("sda", "MPU SDA wire"),
                          ("scl", "MPU SCL wire"), ("bus", "MPU-6050 on the bus"), ("id", "Chip ID"),
                          ("set", "MPU settings read back"), ("power", "Last restart"), ("servo", "Servo calibration"),
                          ("wifi", "WiFi")]:
            r = tk.Frame(c, bg=CARD)
            r.pack(fill="x", pady=3)
            m = label(r, "•", fg=DIM, size=13, bold=True, width=2)
            m.pack(side="left")
            name = label(r, text, size=11, width=22)
            name.pack(side="left")
            v = label(r, "", fg=DIM, size=10)
            v.pack(side="left", padx=(8, 0))
            self.rows[key] = (m, v)
            if key in ("sda", "scl"):
                setattr(self, f"{key}_name", name)   # the GPIO goes in once the board says which
        row = tk.Frame(self, bg=BG)
        row.pack(anchor="w", pady=(4, 0))
        self.b_check = button(row, "Check again", lambda: app.send("state"))
        self.b_check.pack(side="left")
        self.b_flash = button(row, "Flash the suite firmware", app.flash, bg=GO, hi=GO_HI, bold=True)
        self.b_flash.pack(side="left", padx=10)
        self.b_wifi = button(row, "Set up WiFi...", app.wifi_setup)
        self.b_wifi.pack(side="left", padx=(20, 0))
        self.b_wifi_forget = button(row, "Forget WiFi", app.wifi_forget)
        self.b_wifi_forget.pack(side="left", padx=8)
        row = tk.Frame(self, bg=BG)
        row.pack(anchor="w", pady=(10, 0))
        label(row, "Connect over", fg=DIM).pack(side="left", padx=(0, 8))
        self.mode = tk.StringVar(value=app.saved_state.get("connect", "auto"))
        for key, text in CONNECT_MODES:
            tk.Radiobutton(row, text=text, value=key, variable=self.mode, command=lambda: app.set_connect(self.mode.get()),
                           bg=BG, fg=TEXT, selectcolor=CARD, activebackground=BG, activeforeground=TEXT,
                           font=(FONT, 10), highlightthickness=0, takefocus=0).pack(side="left", padx=(0, 14))
        self.b_port = button(row, "USB port...", app.choose_port)
        self.b_port.pack(side="left", padx=(6, 0))
        self.note = label(self, "Servo power: the board can't see the 5 V servo supply. If servos twitch or the board "
                                "restarts when they move, the supply is sagging (a brownout shows above).",
                          fg=DIM, size=10, wraplength=1000)
        self.note.pack(anchor="w", pady=(12, 0))
        self.flash_note = label(self, "", fg=AMBER, size=10, wraplength=1000)
        self.flash_note.pack(anchor="w", pady=(6, 0))

    def put(self, key, ok, text):
        m, v = self.rows[key]
        sym, col = mark(ok)
        m.config(text=sym, fg=col)
        v.config(text=self.app.priv(text), fg=TEXT if ok is not False else RED)

    def tick(self):
        app, st = self.app, self.app.st
        link, port = app.link_state
        self.put("usb", link not in ("missing", "paused"),
                 (f"{port}  (no cable: the robot is free)" if port.startswith("WiFi") else
                  f"{port}  (USB, named as the robot)" if port == app.link.usb_port else f"{port}  (USB)") if port and
                 link not in ("missing", "paused") else "closed for flashing" if link == "paused" else "not found")
        self.put("fw", *{"ready": (True, "biped suite" + {"esp32-s3": " on the ESP32-S3", "esp32-wrover": " on the "
                                   "ESP32-WROVER"}.get(st.get("board"), "") + ", talking"),
                         "wrong": (False, "something else is on the board: flash the suite firmware"),
                         "busy": (False, "another program has the port. Cura tries every new USB port for a few minutes "
                                         "looking for printers: wait, or close Cura. Also serial monitors"),
                         "silent": (False, "stopped answering: press RST once (without BOOT)"),
                         "connecting": (None, "asking..."),
                         "switching": (None, "changing the link...")}.get(link, (None, "")))
        w, ch = st.get("wires"), st.get("chip")
        for key, i in (("sda", 0), ("scl", 1)):
            pin = st.get("wire_pins", [None, None])[i]
            getattr(self, f"{key}_name").config(text=f"MPU {key.upper()} wire" + (f" (GPIO {pin})" if pin is not None else ""))
            self.put(key, None if not w else w[i], "" if not w else "pulled up" if w[i] else "NOT pulled up: loose wire, or no 3V3/GND")
        if ch:
            found = ch["addr"] != 0
            self.put("bus", found, f"at 0x{ch['addr']:02X}" if found else "nothing answered at 0x68 or 0x69")
            gid = {0x68: "0x68, a genuine MPU-6050", 0x70: "0x70, an MPU-6500 (fine)", 0x71: "0x71, MPU-9250",
                   0x73: "0x73, MPU-9255"}.get(ch["id"], f"0x{ch['id']:02X}, probably a clone")
            self.put("id", found if found else None, gid if found else "")
            self.put("set", ch["set"] if found else None, "+/-4 g, +/-500 deg/s, 200 Hz" if ch["set"] else ("WRONG" if found else ""))
        else:
            for k in ("bus", "id", "set"):
                self.put(k, None, "")
        boot = st.get("boot")
        self.put("power", None if not boot else not boot["brownout"],
                 "" if not boot else "BROWNOUT: the supply sagged and the board restarted" if boot["brownout"] else
                 f"normal, up {boot['up'] / 60000:.0f} min")
        sv = st.get("servo")
        self.put("servo", None if not sv else True if sv["stored"] and not sv["dirty"] else None,
                 "" if not sv else "changed on the Legs page, not saved yet" if sv["dirty"] else
                 "saved on the board" if sv["stored"] else "defaults (nothing saved yet)")
        w = st.get("wifi")
        if not w:
            self.put("wifi", None, "" if link != "ready" else "this firmware has no WiFi: flash the suite firmware")
        elif w["state"] == "off":
            self.put("wifi", None, "not set up: Set up WiFi... (with the board on USB)")
        elif w["state"] == "up":
            self.put("wifi", True, f'on "{w["ssid"]}" at {w["ip"]}, signal {w["rssi"]} dBm'
                                   + ("  ·  the panel is on it now" if w["client"] else ""))
        elif w["state"] == "joining":
            self.put("wifi", None, f'joining "{w["ssid"]}"...')
        else:
            self.put("wifi", False, f'can\'t join "{w["ssid"]}" (still trying): is it 2.4 GHz, and the password right?')
        enable(self.b_check, link == "ready")
        enable(self.b_flash, link not in ("paused", "missing") and not app.flashing and not app.demo
               and (not app.over_wifi() or link == "ready"))   # over WiFi it needs the board talking
        enable(self.b_port, not app.demo and not app.flashing)
        enable(self.b_wifi, link == "ready" and not app.over_wifi() and w is not None)
        enable(self.b_wifi_forget, link == "ready" and w is not None and w["state"] != "off")

    def state(self):
        ch = self.app.st.get("chip")
        if self.app.link_state[0] != "ready":
            return "warn", {"missing": "not plugged in", "busy": "port busy", "paused": "flashing",
                            "wrong": "other firmware"}.get(self.app.link_state[0], "not ready")
        if ch and ch["addr"] and ch["set"]:
            return "done", f"MPU 0x{ch['addr']:02X}" + ("  demo" if self.app.demo else "")
        return "warn", "no MPU"


class JointCard(tk.Frame):
    def __init__(self, app, parent, key):
        super().__init__(parent, bg=CARD, padx=12, pady=8, highlightthickness=1, highlightbackground=EDGE)
        self.app, self.key, self.i = app, key, KEYS.index(key)
        self.label = PART[key[1]]
        self.cmd = None               # angle asked for and not reached yet
        self.cmd_at = 0.0
        self.pending = None           # dragged to, not sent yet
        self.moving = False

        top = tk.Frame(self, bg=CARD)
        top.pack(fill="x")
        label(top, self.label, size=14, bold=True).pack(side="left")
        self.pin_lbl = label(top, f"GPIO {PINS[key]}  ·  {key}", fg=DIM, size=9)
        self.pin_lbl.pack(side="left", padx=8, pady=(4, 0))
        self.status = label(top, "", fg=DIM, size=10, bold=True)
        self.status.pack(side="right")

        row = tk.Frame(self, bg=CARD)
        row.pack(fill="x")
        self.angle = label(row, "--", size=22, bold=True, width=6)
        self.angle.pack(side="left")
        self.pulse = label(row, "", fg=DIM, size=9)
        self.pulse.pack(side="right", anchor="s", pady=(0, 6))

        self.slider = Slider(self, self.drag)
        self.slider.pack(fill="x")

        row = tk.Frame(self, bg=CARD)
        row.pack(fill="x", pady=(2, 0))
        self.nudges = []
        for text, d in (("-5", -5), ("-1", -1), ("0", None), ("+1", 1), ("+5", 5)):
            b = button(row, text, (lambda d=d: self.nudge(d)) if d else lambda: self.go(0), bold=d is None, padx=2, pady=3)
            b.pack(side="left", expand=True, fill="x", padx=1)
            self.nudges.append(b)

        row = tk.Frame(self, bg=CARD)
        row.pack(fill="x", pady=(6, 0))
        label(row, "Trim", fg=DIM, size=9, width=6).pack(side="left")
        self.b_trim = [button(row, t, lambda d=d: self.trim(d), padx=5, pady=1, size=9)
                       for t, d in (("-10", -10), ("-1", -1))]
        for b in self.b_trim:
            b.pack(side="left", padx=1)
        self.trim_lbl = label(row, "", size=10, width=13, anchor="center")
        self.trim_lbl.pack(side="left")
        for t, d in (("+1", 1), ("+10", 10)):
            b = button(row, t, lambda d=d: self.trim(d), padx=5, pady=1, size=9)
            b.pack(side="left", padx=1)
            self.b_trim.append(b)
        self.b_test = button(row, "Test", lambda: app.act(f"test {key}"), padx=10, pady=1, size=9, bg=GO, hi=GO_HI)
        self.b_test.pack(side="right")

        row = tk.Frame(self, bg=CARD)
        row.pack(fill="x", pady=(4, 0))
        label(row, "Gain", fg=DIM, size=9, width=6).pack(side="left")
        self.b_gain = [button(row, "-0.1", lambda: self.gain(-0.1), padx=5, pady=1, size=9)]
        self.b_gain[0].pack(side="left", padx=1)
        self.gain_lbl = label(row, "", size=10, width=10, anchor="center")
        self.gain_lbl.pack(side="left")
        self.b_gain.append(button(row, "+0.1", lambda: self.gain(0.1), padx=5, pady=1, size=9))
        self.b_gain[1].pack(side="left", padx=1)

        row = tk.Frame(self, bg=CARD)
        row.pack(fill="x", pady=(4, 0))
        label(row, "Direction", fg=DIM, size=9, width=8).pack(side="left")
        self.b_ok = button(row, "It's right", self.confirm, size=9, padx=8, pady=1)
        self.b_ok.pack(side="left", padx=(0, 4))
        self.b_flip = button(row, "Reverse it", self.flip, size=9, padx=8, pady=1)
        self.b_flip.pack(side="left")
        self.b_zero = button(row, "Set as centre", self.zero, size=9, padx=8, pady=1, bg=GO, hi=GO_HI)
        self.b_zero.pack(side="right")
        self.note = label(self, "", fg=DIM, size=8)
        self.note.pack(fill="x", pady=(3, 0))
        self.all = [*self.nudges, *self.b_trim, *self.b_gain, self.b_test, self.b_ok, self.b_flip, self.b_zero]

    def j(self):
        js = self.app.st.get("joints")
        return js[self.i] if js else None

    # actions
    def go(self, v):
        self.cmd, self.cmd_at, self.pending = v, time.monotonic(), None
        self.app.send(f"{self.key} {v:g}", quiet=True)

    def drag(self, v):
        self.pending = v              # the app's tick sends it, so dragging cannot flood the board

    def nudge(self, d):
        j, lv = self.j(), self.app.lv
        if j and lv:
            base = self.cmd if self.cmd is not None else round(lv["angle"][self.i] * 2) / 2
            self.go(min(max(base + d, j["cur_lo"]), j["cur_hi"]))

    def trim(self, d):
        j = self.j()
        if j:
            v = max(-200, min(200, j["trim"] + d))
            j["trim"] = v
            self.app.send(f"trim {self.key} {v}", quiet=True)
            self.refresh()

    def gain(self, d):
        j = self.j()
        if j:
            v = round(max(7.0, min(13.0, j["gain"] + d)), 2)
            j["gain"] = v
            self.app.send(f"gain {self.key} {v:g}", quiet=True)
            self.refresh()

    def confirm(self):
        if self.app.ask("Direction", f"Press yes only if you watched Test on the {self.app.leg_name(self.key)} "
                                     f"{self.label.lower()} with the servo in the leg, and it moved the way the panel "
                                     f"said.\n\nThis unlocks the {self.label.lower()}'s full range."):
            self.app.act(f"ok {self.key}")

    def flip(self):
        self.app.act(f"flip {self.key}")

    def zero(self):
        lv = self.app.lv
        if not (lv and lv["on"][self.i]):
            return
        a = lv["angle"][self.i]
        if self.app.ask("Set as centre", f"Make where the {self.app.leg_name(self.key)} {self.label.lower()} is now "
                                         f"({a:+.1f}°) its centre?\n\nIt doesn't move: its trim takes the difference, so "
                                         f"it reads 0 here, and Centre all and Stand come back to this spot. Save to "
                                         f"board afterwards to keep it."):
            self.app.act(f"zero {self.key}")

    # display
    def refresh(self):
        j, lv, ready = self.j(), self.app.lv, self.app.ready()
        live = bool(ready and j and lv and lv["on"][self.i])
        for b in self.all:
            enable(b, ready and j is not None)
        sl = self.slider
        sl.enabled = live
        if not live:
            sl.dragging = False
        if not (ready and j and lv):
            self.status.config(text="", fg=DIM)
            self.angle.config(text="--", fg=DIM)
            self.pulse.config(text="")
            self.trim_lbl.config(text="")
            self.gain_lbl.config(text="")
            self.note.config(text="")
            enable(self.b_zero, False)
            sl.draw()
            return
        self.pin_lbl.config(text=f"GPIO {j['pin']}  ·  {self.key}")   # the pin the board itself drives
        a = lv["angle"][self.i]
        if self.cmd is not None and (abs(a - self.cmd) < 0.6 or time.monotonic() - self.cmd_at > 3.0):
            self.cmd = None
        self.status.config(text="limp" if not live else "moving" if self.moving else "holding",
                           fg=DIM if not live else AMBER if self.moving else GREEN)
        self.angle.config(text=deg(a) if live else "limp", fg=TEXT if live else DIM)
        us = 1500 + j["trim"] + j["dir"] * j["gain"] * a
        self.pulse.config(text=f"{us:.0f} µs   dir {j['dir']:+d}" if live else "0 powers it, at centre")
        # The trim in degrees, the joint's own way round (+ = hip forward, knee back, sole outward), so the same
        # correction reads the same on both legs even though their microseconds have opposite signs.
        self.trim_lbl.config(text=f"{j['trim']:+d} µs  {deg(j['trim'] / (j['dir'] * j['gain']))}")
        self.gain_lbl.config(text=f"{j['gain']:.2f} µs/°")
        enable(self.b_ok, ready and not j["ok"] and not self.app.bench())
        enable(self.b_zero, live and not self.app.bench())
        bench = self.app.bench()
        self.note.config(text="Bench mode: limits lifted, not for use in the leg" if bench else
                         f"Range {j['cur_lo']:+.0f} to {j['cur_hi']:+.0f} until its direction is confirmed" if not j["ok"] else
                         f"Direction confirmed, range {j['lo']:+.0f} to {j['hi']:+.0f}",
                         fg=AMBER if bench else GREEN if j["ok"] else DIM)
        sl.lo, sl.hi, sl.actual = j["cur_lo"], j["cur_hi"], a
        if not sl.dragging:
            sl.value = self.cmd if self.cmd is not None else lv["target"][self.i]
        sl.draw()


class LegsPage(Page):
    name = "Legs"

    def __init__(self, app):
        super().__init__(app, "Both legs: centre, trim, direction",
                         "Centre all, then line every joint up straight, both legs alike: with the trim buttons, or move "
                         "it there and press Set as centre. Save keeps only the centres (the trims), never where the "
                         "joints are, so anything lined up by moving must be Set as centre first. Test: It's right if it "
                         "went the way the message said, otherwise Reverse it and test again. Leave gain at 10 unless a "
                         "joint over- or under-shoots.")
        bar = tk.Frame(self, bg=BG)
        bar.pack(fill="x")
        self.b_all = [button(bar, "Centre all", lambda: app.act("c"), bold=True),
                      button(bar, "Hold here", lambda: app.act("s"))]
        self.b_zero = button(bar, "Set all as centre", self.zero_all, bg=GO, hi=GO_HI)
        self.b_undo = button(bar, "Undo centre", self.undo_centre)
        for b in (*self.b_all, self.b_zero, self.b_undo):
            b.pack(side="left", padx=(0, 6))
        label(bar, "Speed", fg=DIM).pack(side="left", padx=(12, 4))
        self.speed = tk.Scale(bar, from_=10, to=120, orient="horizontal", showvalue=False, length=110, bg=BLUE,
                              troughcolor=EDGE, activebackground=BLUE, highlightthickness=0, bd=0, sliderrelief="flat",
                              width=12, takefocus=0, command=lambda v: self.speed_lbl.config(text=f"{int(float(v))}°/s"))
        self.speed.set(60)
        self.speed.pack(side="left")
        self.speed_lbl = label(bar, "60°/s", width=7)
        self.speed_lbl.pack(side="left")
        label(bar, "Sweep ±", fg=DIM).pack(side="left", padx=(8, 2))
        self.amount = tk.Spinbox(bar, from_=5, to=BENCH_MAX, increment=5, width=4, font=(FONT, 10), bg=CARD, fg=TEXT,
                                 relief="flat", buttonbackground=BTN, insertbackground=TEXT, justify="center",
                                 highlightthickness=1, highlightbackground=EDGE, highlightcolor=BLUE)
        self.amount.delete(0, "end")
        self.amount.insert(0, "20")
        self.amount.pack(side="left")
        label(bar, "°", fg=DIM).pack(side="left")
        self.b_forget = button(bar, "Forget saved", self.forget)
        self.b_forget.pack(side="right")
        self.b_save = button(bar, "Save to board", self.save, bg=GO, hi=GO_HI, bold=True)
        self.b_save.pack(side="right", padx=6)
        self.b_bench = button(bar, "Bench: off", self.toggle_bench)
        self.b_bench.pack(side="right", padx=6)
        self.b_all += [self.b_forget, self.b_save, self.b_bench]
        self.doing = label(self, "", fg=AMBER, size=11, bold=True)
        self.doing.pack(anchor="w", pady=(6, 0))

        self.cards = {}
        for leg, title in LEGS:
            head = tk.Frame(self, bg=BG)
            head.pack(fill="x", pady=(6, 4))
            label(head, title, size=13, bold=True, fg=BLUE if leg == "l" else ORANGE).pack(side="left")
            for text, cmd in (("Centre", f"c {leg}"), ("Test leg", f"test {leg}"), ("Sweep leg", None),
                              ("Step in the air", f"leg {leg}")):
                b = button(head, text, (lambda c=cmd: app.act(c)) if cmd else (lambda l=leg: self.sweep(l)), size=9,
                           padx=8, pady=2)
                b.pack(side="left", padx=(10 if text == "Centre" else 4, 0))
                self.b_all.append(b)
            grid = tk.Frame(self, bg=BG)
            grid.pack(fill="x")
            for col, part in enumerate("hka"):
                key = leg + part
                c = self.cards[key] = JointCard(app, grid, key)
                c.grid(row=0, column=col, sticky="nsew", padx=(0, 8))
                grid.columnconfigure(col, weight=1, uniform="card")
        self.speed_sent = None

    def sweep(self, which):
        try:
            v = float(self.amount.get())
        except ValueError:
            v = 0
        if not 1 <= v <= BENCH_MAX:
            self.app.say(f"The sweep size has to be a number from 1 to {BENCH_MAX}.")
            return
        self.app.act(f"sweep {which} {v:g}")

    def off_centre(self):
        """The powered joints that aren't at 0, as {key: angle}."""
        lv = self.app.lv
        if not lv:
            return {}
        return {k: lv["angle"][i] for i, k in enumerate(KEYS) if lv["on"][i] and abs(lv["angle"][i]) >= 0.3}

    def zero_all(self):
        lv = self.app.lv
        if not (lv and any(lv["on"])):
            self.app.say("Nothing is powered, so there's no position to make the centre: Centre all first.", "bad")
            return
        off = self.off_centre()
        where = ", ".join(f"{k} {a:+.1f}°" for k, a in off.items()) or "every powered joint is already at 0"
        limp = [k for i, k in enumerate(KEYS) if not lv["on"][i]]
        if self.app.ask("Set all as centre", f"Make where every powered joint is now its centre?\n\nNow: {where}."
                                             + (f"\nLimp, left as they are: {', '.join(limp)}." if limp else "")
                                             + "\n\nNothing moves: each trim takes the difference, so every joint reads "
                                               "0 here, and Centre all and Stand come back to exactly this. Save to "
                                               "board afterwards to keep it."):
            self.app.act("zero")

    def undo_centre(self):
        back = self.app.before_centre
        if not back:
            return
        self.app.before_centre = None
        for k, a in back.items():
            self.app.act(f"{k} {a:g}")
        self.shown()

    def save(self):
        off = self.off_centre()
        if not off:
            self.app.send("save")
            return
        where = ", ".join(f"{k} {a:+.1f}°" for k, a in off.items())
        r = messagebox.askyesnocancel(
            "Save to board", f"These joints aren't at their centre: {where}.\n\nSave keeps the centres (the trims), "
                             f"not where the joints are now, so Centre all or Stand would move them back.\n\n"
                             f"Yes: make where they are now the centre, then save.\nNo: save the centres as they "
                             f"are.\nCancel: don't save.", icon="warning", default="yes")
        if r is None:
            return
        if r:
            self.app.act("zero")
        self.app.send("save")

    def toggle_bench(self):
        if self.app.bench():
            self.app.act("bench off")
        elif self.app.ask("Bench mode", "Are all six servos LOOSE, out of the legs?\n\nBench mode lifts the limits to 60 "
                                        "degrees each way and turns off the guards. In the legs that drives the servos "
                                        "into the printed stops."):
            self.app.act("bench on")

    def forget(self):
        if self.app.ask("Forget the servo calibration", "Put every direction, trim and gain back to the defaults and "
                                                       "clear them from the board's flash?\n\nThe IMU calibration is not "
                                                       "touched."):
            self.app.act("forget")

    def at(self, tag, a):
        if tag == "doing":
            self.doing.config(text=" ".join(a[1:]), fg=AMBER)
        elif tag == "done":
            what, how = (a + ["", ""])[:2]
            self.doing.config(text=("Test finished. In the legs: It's right for each joint that went the way it said, "
                                    "Reverse it for any that didn't." if what == "test" and how == "finished" else
                                    f"{what} {how}"), fg=GREEN if how == "finished" else DIM)
        elif tag == "saved":
            self.doing.config(text="Saved on the board: it loads at every power-up." if a[0] == "ok" else "SAVING FAILED",
                              fg=GREEN if a[0] == "ok" else RED)

    def live(self, v):
        if self.app.current is not self:
            return
        prev = getattr(self, "_prev", None)
        for c in self.cards.values():
            c.moving = bool(prev) and abs(v["angle"][c.i] - prev["angle"][c.i]) > 0.15
            c.refresh()
        self._prev = v

    def tick(self):
        if not self.app.ready():
            return
        now = time.monotonic()
        if now - getattr(self, "sent_drag", 0) > 0.06:
            for c in self.cards.values():
                if c.pending is not None and self.app.lv and self.app.lv["on"][c.i]:
                    c.go(c.pending)
                    self.sent_drag = now
        v = int(self.speed.get())
        sv = self.app.st.get("servo")
        if sv and self.speed_sent is None:
            self.speed.set(int(sv["speed"]))     # take the board's speed once after connecting
            self.speed_sent = int(sv["speed"])
        elif v != self.speed_sent and self.speed_sent is not None:
            self.speed_sent = v
            self.app.send(f"speed {v}", quiet=True)

    def shown(self):
        ready, sv = self.app.ready(), self.app.st.get("servo")
        for b in self.b_all:
            enable(b, ready)
        enable(self.b_zero, ready and not self.app.bench())
        back = self.app.before_centre
        enable(self.b_undo, ready and bool(back))
        self.b_undo.config(text="Undo centre" + (f"  ({len(back)})" if back else ""))
        if sv:
            bench = sv["bench"]
            self.b_bench.config(text=f"Bench: {'ON' if bench else 'off'}")
            recolour(self.b_bench, AMBER if bench else BTN, "#ffca66" if bench else BTN_HI, "#1a1400" if bench else TEXT)
            self.b_save.config(text="Save to board  (changed)" if sv["dirty"] else "Saved on the board" if sv["stored"] else
                               "Save to board")
            recolour(self.b_save, ORANGE if sv["dirty"] else GO, "#ffa45c" if sv["dirty"] else GO_HI)
        for c in self.cards.values():
            c.refresh()

    def state(self):
        js, sv = self.app.st.get("joints"), self.app.st.get("servo")
        if not js:
            return "todo", ""
        n = sum(j["ok"] for j in js)
        if sv and sv["dirty"]:
            return "warn", f"{n} of 6 confirmed, not saved"
        return ("done" if n == 6 and sv and sv["stored"] else "todo"), f"{n} of 6 confirmed"


class GyroPage(Page):
    name = "Gyro"

    def __init__(self, app):
        super().__init__(app, "The gyro",
                         "The gyro reads a little even when it isn't turning. Two seconds of it lying still measure that, "
                         "so it can be taken off. The board does this by itself at every power-up; the offsets found here "
                         "are also saved, for power-ups where the robot is being held or moved.")
        c = card(self)
        label(c, "Set the robot down and keep your hands off the desk for two seconds. Servos may stay on.", size=11).pack(anchor="w")
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w", pady=(10, 4))
        self.b_go = button(row, "Calibrate the gyro", lambda: app.send("cal"), bg=GO, hi=GO_HI, bold=True, size=11)
        self.b_go.pack(side="left")
        self.turning = label(row, "", fg=DIM)
        self.turning.pack(side="left", padx=14)
        self.bar = Bar(c, width=420)
        self.bar.pack(anchor="w", pady=(8, 4))
        self.result = label(c, "", size=11, wraplength=900)
        self.result.pack(anchor="w", pady=(6, 0))
        self.started = None

    def at(self, tag, a):
        if tag == "cal":
            kind = a[0] if a else ""
            if kind == "start":
                self.started = time.monotonic()
                self.bar.set(0, BLUE)
                self.result.config(text="Measuring... hands off.", fg=AMBER)
                return
            self.started = None
            if kind == "ok":
                bx, by, bz, noise = map(float, a[1:5])
                self.bar.set(1, GREEN)
                self.result.config(text=f"Offsets  x {bx:+.2f}   y {by:+.2f}   z {bz:+.2f} deg/s     noise {noise:.3f} deg/s."
                                        "  Saving on the board...", fg=TEXT)
                self.app.send("cal save")
            elif kind == "moved":
                self.bar.set(1, RED)
                self.result.config(text=f"It moved for {float(a[1]):.1f} of the 2 seconds. Let it settle and try again.", fg=RED)
            elif kind == "stuck":
                self.bar.set(1, RED)
                self.result.config(text="The gyro gave the same number every time: check the chip on the Board page.", fg=RED)
            elif kind == "fail":
                self.bar.set(1, RED)
                self.result.config(text="Too few reads came back from the chip: a loose wire, or the MPU lost power.", fg=RED)
            elif kind == "stopped":
                self.bar.set(0)
                self.result.config(text="Stopped.", fg=DIM)
        elif tag == "calsave":
            ok = a and a[0] == "ok"
            self.result.config(text=self.result["text"].replace("Saving on the board...", "Saved on the board.") if ok else
                               "Measured, but saving on the board failed.", fg=GREEN if ok else RED)

    def tick(self):
        if self.started:
            self.bar.set((time.monotonic() - self.started) / 2.0, BLUE)

    def live(self, v):
        t = v["turn"]
        self.turning.config(text=f"turning now: {t:.1f} deg/s" + ("   (still)" if t < 1.0 else "   (moving)"),
                            fg=GREEN if t < 1.0 else AMBER)

    def shown(self):
        g = self.app.st.get("gyro")
        if g and g["saved"] and not self.result["text"]:
            s = g["store"]
            self.result.config(text=f"Saved on the board: x {s[0]:+.2f}  y {s[1]:+.2f}  z {s[2]:+.2f} deg/s. "
                                    "Run it again any time.", fg=GREEN)
        enable(self.b_go, self.app.ready())

    def state(self):
        g = self.app.st.get("gyro")
        return ("done", "saved") if g and g["saved"] else ("todo", "")


def face_pose(c, f, cx, cy, col):
    """A little drawing of the board sitting on side f: flat for Z, on its edge for X and Y."""
    c.create_line(cx - 70, cy + 22, cx + 70, cy + 22, fill=EDGE, width=2)
    if f >= 4:
        board_y, chip_y = (cy + 12, cy + 5) if f == 4 else (cy + 5, cy + 14)
        c.create_rectangle(cx - 50, board_y, cx + 50, board_y + 9, outline=col, width=2, fill=BG)
        c.create_rectangle(cx - 9, chip_y, cx + 9, chip_y + 7, fill=col, width=0)
        c.create_text(cx, cy - 12, text="chip up" if f == 4 else "chip down", fill=DIM, font=(FONT, 8))
    else:
        c.create_rectangle(cx - 6, cy - 34, cx + 4, cy + 21, outline=col, width=2, fill=BG)
        up = f % 2 == 0
        y0, y1 = (cy + 14, cy - 36) if up else (cy - 30, cy + 18)
        c.create_line(cx + 26, y0, cx + 26, y1, fill=col, width=3, arrow="last", arrowshape=(10, 12, 5))
        c.create_text(cx + 40, cy - 8, text="X" if f < 2 else "Y", fill=col, font=(FONT, 13, "bold"))


class AccelPage(Page):
    name = "Accel"

    def __init__(self, app):
        super().__init__(app, "The accelerometer, six sides",
                         "Each axis reads a little off and a little too big or small. Gravity is exactly 1 g, so setting "
                         "the MPU on each of its six sides measures both. Any order; it takes each side once it sits "
                         "still for a second. If the MPU is fixed in the robot, turn the whole robot: Start cuts the "
                         "servos first so nothing moves in your hands. Already done on 2026-12-05 (PASS), so only redo it "
                         "if the MPU changed.")
        grid = tk.Frame(self, bg=BG)
        grid.pack(anchor="w")
        self.tiles = []
        for f in range(6):
            t = tk.Canvas(grid, width=200, height=132, bg=CARD, highlightthickness=2, highlightbackground=EDGE)
            t.grid(row=f % 2, column=f // 2, padx=(0, 10), pady=(0, 10))
            self.tiles.append(t)
        row = tk.Frame(self, bg=BG)
        row.pack(anchor="w", fill="x", pady=(2, 0))
        self.b_go = button(row, "Start", self.go, bg=GO, hi=GO_HI, bold=True, size=11)
        self.b_go.pack(side="left")
        self.b_stop = button(row, "Stop", lambda: app.send("stop"))
        self.b_stop.pack(side="left", padx=10)
        self.now = label(row, "", size=11)
        self.now.pack(side="left", padx=10)
        self.hold = Bar(self, width=420, color=AMBER)
        self.hold.pack(anchor="w", pady=(8, 2))
        self.msg = label(self, "", fg=DIM, wraplength=1000)
        self.msg.pack(anchor="w", pady=(4, 0))
        self.res = tk.Frame(self, bg=BG)
        self.res.pack(anchor="w", fill="x", pady=(8, 0))
        self.running, self.have, self.current, self.result = False, {}, None, None
        self.draw()

    def go(self):
        self.app.stop(quiet=True)
        self.app.send("acal")

    def draw(self):
        for f, t in enumerate(self.tiles):
            t.delete("all")
            done, cur = f in self.have, self.running and f == self.current and f not in self.have
            t.config(highlightbackground=GREEN if done else AMBER if cur else EDGE)
            col = GREEN if done else AMBER if cur else TEXT
            t.create_text(12, 14, text=FACES[f], fill=col, font=(FONT, 12, "bold"), anchor="w")
            t.create_text(12, 33, text=FACE_HOW[f], fill=DIM, font=(FONT, 8), anchor="w")
            face_pose(t, f, 100, 95, col)
            if done:
                v = self.have[f]
                t.create_text(188, 14, text="✔", fill=GREEN, font=(FONT, 13, "bold"), anchor="e")
                t.create_text(100, 123, text=f"{v[0]:+.3f}  {v[1]:+.3f}  {v[2]:+.3f} g", fill=DIM, font=(MONO, 8))

    def at(self, tag, a):
        if tag != "acal":
            return
        kind = a[0]
        if kind == "start":
            self.running, self.have, self.result = True, {}, None
            self.msg.config(text="Set it on any side and leave it still.", fg=DIM)
            for w in self.res.winfo_children():
                w.destroy()
        elif kind == "stop":
            self.running = False
            self.hold.set(0)
            self.msg.config(text="Stopped. Nothing changed on the board.", fg=AMBER)
        elif kind == "hold":
            self.hold.set(int(a[1]) / 200)
        elif kind == "got":
            f = int(a[1])
            self.have[f] = [float(x) for x in a[2:5]]
            self.hold.set(1)
            left = [FACES[i] for i in range(6) if i not in self.have]
            self.msg.config(text=f"Got {FACES[f]}.  " + ("Next: " + ", ".join(left) + "." if left else ""), fg=GREEN)
        elif kind == "dup":
            self.msg.config(text=f"Already have {FACES[int(a[1])]}: turn it onto another side.", fg=AMBER)
        elif kind == "square":
            v = [float(x) for x in a[1:4]]
            self.msg.config(text=f"Not square on a side (x {v[0]:+.2f}  y {v[1]:+.2f}  z {v[2]:+.2f} g). "
                                 "Set it flat, or prop the edge straighter.", fg=AMBER)
        elif kind == "done":
            self.running = False
            self.hold.set(0)
            self.result = a[1:]
            self.show_result()
            self.app.send("state")
        self.draw()

    def show_result(self):
        for w in self.res.winfo_children():
            w.destroy()
        verdict = self.result[0]
        o = [float(x) for x in self.result[1:4]]
        s = [float(x) for x in self.result[4:7]]
        worst, saved = float(self.result[7]), self.result[8] == "1"
        c = card(self.res)
        col = {"PASS": GREEN, "FAIR": AMBER}.get(verdict, RED)
        head = {"PASS": "PASS: every side sat square.",
                "FAIR": f"FAIR: one side sat {worst:.3f} g off square, so its axis reads a touch low. Start again with it "
                        "propped squarer if you want it better.",
                "FAIL": "FAIL: those numbers aren't an MPU-6050's. Nothing was saved; start again."}[verdict]
        label(c, head, fg=col, size=11, bold=True, wraplength=900).pack(anchor="w")
        lines = [f"offset   x {o[0]:+.4f}   y {o[1]:+.4f}   z {o[2]:+.4f} g",
                 f"scale    x {s[0]:.4f}    y {s[1]:.4f}    z {s[2]:.4f}"]
        if verdict != "FAIL":
            lines.append("saved on the board" if saved else "SAVING ON THE BOARD FAILED")
        for ln in lines:
            label(c, ln, font=(MONO, 10)).pack(anchor="w")

    def live(self, v):
        f = side_of(v["raw"])
        self.current = f
        if self.running:
            where = FACES[f] if f is not None else "not square on a side"
            self.now.config(text=f"Sitting: {where}     turning {v['turn']:.1f} deg/s",
                            fg=AMBER if f is None or v["turn"] > 3 else TEXT)
        else:
            self.now.config(text="")
        key = (self.running, self.current, tuple(sorted(self.have)))
        if key != getattr(self, "_drawn", None):
            self._drawn = key
            self.draw()

    def shown(self):
        enable(self.b_go, self.app.ready())
        enable(self.b_stop, self.app.ready())
        if not self.running and self.result is None:
            for w in self.res.winfo_children():
                w.destroy()
            acc = self.app.st.get("accel")
            if acc and acc["on"]:
                o, s = acc["off"], acc["scale"]
                label(self.res, f"In use ({SOURCES[acc['from']]}):  offset  x {o[0]:+.3f}  y {o[1]:+.3f}  z {o[2]:+.3f} g     "
                                f"scale  x {s[0]:.3f}  y {s[1]:.3f}  z {s[2]:.3f}",
                      fg=GREEN if acc["from"] == 2 else AMBER).pack(anchor="w")

    def state(self):
        if self.running:
            return "warn", f"{len(self.have)} of 6"
        if self.result and self.result[0] in ("PASS", "FAIR"):
            return "done", self.result[0].lower()
        acc = self.app.st.get("accel")
        return ("done", "saved") if acc and acc["from"] == 2 else ("todo", "built-in numbers" if acc and acc["on"] else "")


class MountPage(Page):
    name = "Mounting"

    def __init__(self, app):
        super().__init__(app, "How the MPU sits in the robot",
                         "Two readings tell the firmware which way is forward and what level is, so pitch is leaning "
                         "forward or back and roll is leaning left or right however the board is screwed in. Capture "
                         "level with the DECK level, not standing on its feet: that way the Stand page can see what the "
                         "leg trims do to the body. Rest the robot on a box under the deck with the legs hanging free, "
                         "or hold it with a level (a phone level app works) on the deck.")
        self.warn = label(self, "", fg=AMBER, wraplength=1000)
        self.warn.pack(anchor="w")
        self.caps = {}
        for key, title, text in [
                ("up", "1.  Deck level",
                 "Deck level and still, legs free. Press Capture and keep it still for a second."),
                ("lean", "2.  Tipped forward",
                 "Tip the whole robot nose down, about 20 to 30 degrees, and hold it there. Press Capture.")]:
            c = card(self)
            top = tk.Frame(c, bg=CARD)
            top.pack(fill="x")
            label(top, title, size=12, bold=True).pack(side="left")
            b = button(top, "Capture", lambda k=key: self.capture(k), bg=GO, hi=GO_HI, bold=True)
            b.pack(side="right")
            label(c, text, fg=DIM, wraplength=900).pack(anchor="w", pady=(4, 2))
            v = label(c, "")
            v.pack(anchor="w")
            self.caps[key] = {"btn": b, "val": v, "vec": None}
        c = card(self)
        self.desc = label(c, "", size=11, wraplength=900)
        self.desc.pack(anchor="w")
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w", pady=(10, 0))
        self.b_save = button(row, "Save the mounting on the board", self.save, bg=GO, hi=GO_HI, bold=True)
        self.b_save.pack(side="left")
        self.b_clear = button(row, "Forget it (back to the board's own axes)", lambda: app.send("mount clear"))
        self.b_clear.pack(side="left", padx=10)
        self.waiting, self.m = None, None

    def capture(self, key):
        self.waiting = key
        self.caps[key]["val"].config(text="Hold it still...", fg=AMBER)
        self.app.send("avg")

    def at(self, tag, a):
        if tag == "avg" and self.waiting:
            key, self.waiting = self.waiting, None
            v = self.caps[key]["val"]
            if a[0] == "fail":
                v.config(text="The board didn't answer; check the Board page.", fg=RED)
                return
            g, turned = [float(x) for x in a[0:3]], float(a[3])
            if turned > 5:
                v.config(text=f"It moved (turned at up to {turned:.0f} deg/s). Hold it still and capture again.", fg=RED)
                return
            if not 0.85 < norm(g) < 1.15:
                v.config(text=f"Gravity read {norm(g):.2f} g: do the accelerometer page first.", fg=RED)
                return
            self.caps[key]["vec"] = g
            v.config(text=f"gravity in board axes  x {g[0]:+.3f}  y {g[1]:+.3f}  z {g[2]:+.3f} g", fg=GREEN)
            self.work_out()
        elif tag == "mount":
            if a[0] == "bad":
                self.desc.config(text="The board refused that mounting. Capture both again.", fg=RED)
            self.show_saved()

    def work_out(self):
        up, lean = self.caps["up"]["vec"], self.caps["lean"]["vec"]
        self.m = None
        enable(self.b_save, False)
        if not up or not lean:
            self.desc.config(text="Capture both to work it out.", fg=DIM)
            return
        tipped = angle(up, lean)
        if not 10 <= tipped <= 60:
            self.desc.config(text=f"It tipped {tipped:.0f} degrees between the two. Tip it 20 to 30 degrees and capture "
                                  "step 2 again.", fg=RED)
            return
        self.m = mounting(up, lean)
        f_name, f_off = nearest_axis(self.m[0])
        u_name, u_off = nearest_axis(self.m[2])
        self.desc.config(fg=TEXT, text=(f"Tipped {tipped:.0f} degrees between the two.\n"
                                        f"Robot forward is {f_name} ({f_off:.0f} degrees off it).\n"
                                        f"Robot up is {u_name} ({u_off:.0f} degrees off it).\n"
                                        "Deck level will read 0 pitch and 0 roll. Save it to put it on the board."))
        enable(self.b_save, self.app.ready())

    def save(self):
        if self.m:
            self.app.send("mount set " + " ".join(f"{x:.6f}" for row in self.m for x in row))

    def show_saved(self):
        mt = self.app.st.get("mount")
        if not mt:
            return
        if mt["on"] and self.m:
            self.desc.config(text=self.desc["text"].replace("Save it to put it on the board.", "Saved on the board."), fg=GREEN)
        elif mt["on"]:
            f_name, f_off = nearest_axis(mt["m"][0])
            u_name, u_off = nearest_axis(mt["m"][2])
            self.desc.config(fg=GREEN if mt["from"] == 2 else AMBER,
                             text=f"In use ({SOURCES[mt['from']]}): forward is {f_name} ({f_off:.0f} deg off), up is "
                                  f"{u_name} ({u_off:.0f} deg off). If it was captured standing on its feet rather than "
                                  "with the deck level, capture both again.")
        else:
            self.desc.config(fg=DIM, text="No mounting: pitch and roll use the board's own axes (forward = the X arrow, "
                                          "left = the Y arrow, up = the chip side).")

    def shown(self):
        acc = self.app.st.get("accel")
        self.warn.config(text="" if acc and acc["on"] else "Do the accelerometer first: this is measured with it.")
        for c in self.caps.values():
            enable(c["btn"], self.app.ready())
        enable(self.b_clear, self.app.ready())
        enable(self.b_save, self.app.ready() and self.m is not None)
        self.show_saved()

    def state(self):
        mt = self.app.st.get("mount")
        if mt and mt["on"] and self.m:
            return "done", "captured here"
        return ("done", "saved") if mt and mt["from"] == 2 else ("todo", "")


class StandPage(Page):
    name = "Stand"

    def __init__(self, app):
        super().__init__(app, "Stand it up and level it",
                         "With every joint at 0 the legs should be straight and lined up with each other, and the robot "
                         "should stand straight. If one leg isn't lined up with the other at 0, fix that on the Legs page "
                         "first (line them up, Set all as centre, Save): Stand sends every joint to 0, so anything lined "
                         "up only by moving the joints is undone here. Then put the robot on its feet on a flat desk, "
                         "press Stand, let go, and read the lean. The level buttons move BOTH legs by the same angle, so "
                         "they stay lined up (hips or knees for forward or back, the ankles for side to side); press one, "
                         "watch it settle, repeat. Then save on the Legs page and capture the stance for the sim. Needs "
                         "the mounting captured with the deck level.")
        top = tk.Frame(self, bg=BG)
        top.pack(fill="x")
        left = tk.Frame(top, bg=BG)
        left.pack(side="left", anchor="n")
        row = tk.Frame(left, bg=BG)
        row.pack(anchor="w")
        self.b_stand = button(row, "Stand  (all six to 0, slowly)", self.stand, bg=GO, hi=GO_HI, bold=True, size=11)
        self.b_stand.pack(side="left")
        self.b_hold = button(row, "Hold here", lambda: app.act("s"))
        self.b_hold.pack(side="left", padx=8)
        dials = tk.Frame(left, bg=BG)
        dials.pack(anchor="w", pady=(10, 0))
        self.d_pitch = tk.Canvas(dials, width=280, height=170, bg=CARD, highlightthickness=1, highlightbackground=EDGE)
        self.d_pitch.pack(side="left", padx=(0, 10))
        self.d_roll = tk.Canvas(dials, width=280, height=170, bg=CARD, highlightthickness=1, highlightbackground=EDGE)
        self.d_roll.pack(side="left")
        self.twin = Twin(top, width=520, height=300)
        self.twin.pack(side="right", anchor="n")

        c = card(self, pady=(10, 0))
        self.ready_lbl = label(c, "", size=11, wraplength=1000)
        self.ready_lbl.pack(anchor="w")
        self.advice = label(c, "", size=11, wraplength=1000)
        self.advice.pack(anchor="w", pady=(6, 0))
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w", pady=(8, 0))
        self.b_hips = button(row, "Level pitch with the hips", lambda: self.level("hips"), bg=GO, hi=GO_HI)
        self.b_knees = button(row, "... with the knees", lambda: self.level("knees"))
        self.b_ankles = button(row, "Level roll with the ankles", lambda: self.level("ankles"), bg=GO, hi=GO_HI)
        for b in (self.b_hips, self.b_knees, self.b_ankles):
            b.pack(side="left", padx=(0, 8))
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w", pady=(10, 0))
        self.b_capture = button(row, "Capture this stance for the sim", self.capture, bg=GO, hi=GO_HI, bold=True)
        self.b_capture.pack(side="left")
        self.captured = label(row, "", fg=DIM)
        self.captured.pack(side="left", padx=12)
        self.hist = collections.deque(maxlen=25)   # about a second of @live

    def stand(self):
        self.app.send("speed 30")
        self.app.act("c")

    def standing(self):
        """True when all six are powered, at 0, and not moving."""
        lv = self.app.lv
        if not lv or not all(lv["on"]) or lv["busy"]:
            return False
        return all(abs(a) < 0.6 and abs(t) < 0.01 for a, t in zip(lv["angle"], lv["target"]))

    def avg(self):
        if len(self.hist) < 10:
            return None
        p = sum(h[0] for h in self.hist) / len(self.hist)
        r = sum(h[1] for h in self.hist) / len(self.hist)
        spread = max(max(abs(h[0] - p), abs(h[1] - r)) for h in self.hist)
        return p, r, spread

    def level(self, how):
        js, m = self.app.st.get("joints"), self.avg()
        if not js or not m or m[2] > 1.5 or not self.standing():
            return                        # only from a still, settled stance
        p, r, _ = m
        # Standing on flat feet: body pitch forward = hip - knee, body roll left = (left ankle - right ankle) / 2.
        # A trim of +x us moves a joint's real angle by x / (dir * gain) degrees.
        moves = {}
        if how == "hips":
            moves = {"lh": -p, "rh": -p}
        elif how == "knees":
            moves = {"lk": p, "rk": p}
        else:
            moves = {"la": -r, "ra": r}
        for key, deg in moves.items():
            j = js[KEYS.index(key)]
            t = max(-200, min(200, round(j["trim"] + deg * j["dir"] * j["gain"])))
            self.app.send(f"trim {key} {t}")
        self.hist.clear()

    def capture(self):
        m = self.avg()
        if not m or m[2] > 1.5 or not self.standing():
            return
        p, r, _ = m
        self.app.saved_state["stand"] = {"pitch_deg": round(p, 2), "roll_deg": round(r, 2),
                                         "date": datetime.datetime.now().strftime("%Y-%m-%d %H:%M"),
                                         "trims_us": {j["name"]: j["trim"] for j in self.app.st.get("joints", [])}}
        self.app.save_state()
        self.shown()

    def live(self, v):
        if self.app.current is not self:
            return
        self.hist.append((v["pitch"], v["roll"]))
        dial(self.d_pitch, "Pitch", v["pitch"], "back", "forward", good=1.0)
        dial(self.d_roll, "Roll", v["roll"], "right", "left", good=1.0)
        self.twin.draw(v["angle"], v["on"], v["pitch"], v["roll"],
                       note="the angles sent: true to the robot once 0 is straight")
        standing, m = self.standing(), self.avg()
        mt = self.app.st.get("mount")
        if not mt or not mt["on"]:
            self.ready_lbl.config(text="No mounting on the board: do the Mounting page first.", fg=AMBER)
        elif not standing:
            self.ready_lbl.config(text="Waiting for all six to hold at 0: press Stand.", fg=DIM)
        elif m and m[2] > 1.5 or v["turn"] > 3:
            self.ready_lbl.config(text="It's moving: let go of it and wait a second.", fg=AMBER)
        else:
            self.ready_lbl.config(text="Standing at 0 and still.", fg=GREEN)
        ok = bool(standing and m and m[2] <= 1.5 and v["turn"] <= 3)
        if ok:
            p, r, _ = m
            js = self.app.st.get("joints")
            pt = "level front to back" if abs(p) < 0.7 else f"leaning {'forward' if p > 0 else 'back'} {abs(p):.1f}°"
            rt = "level side to side" if abs(r) < 0.7 else f"leaning {'left' if r > 0 else 'right'} {abs(r):.1f}°"
            text = f"Body {pt}, {rt}."
            if js and abs(p) >= 0.7:
                text += (f"  Hips: both thighs {'back' if p > 0 else 'forward'} {abs(p):.1f}° would stand it up (trims "
                         f"{js[0]['trim'] - p * js[0]['dir'] * js[0]['gain']:+.0f} / "
                         f"{js[3]['trim'] - p * js[3]['dir'] * js[3]['gain']:+.0f} µs: the left and right servos face "
                         f"opposite ways, so the same move has opposite microseconds). Check the thighs look straight; "
                         f"if they already do, use the knees.")
            if abs(r) >= 0.7:
                text += (f"  Ankles: the left sole rolls {'in' if r > 0 else 'out'} and the right {'out' if r > 0 else 'in'} "
                         f"by {abs(r):.1f}°, which tilts the body back over; then check both soles sit flat.")
            self.advice.config(text=text, fg=GREEN if abs(p) < 0.7 and abs(r) < 0.7 else TEXT)
        else:
            self.advice.config(text="")
        enable(self.b_hips, ok and abs(m[0]) >= 0.3 if ok else False)
        enable(self.b_knees, ok and abs(m[0]) >= 0.3 if ok else False)
        enable(self.b_ankles, ok and abs(m[1]) >= 0.3 if ok else False)
        enable(self.b_capture, ok)

    def shown(self):
        enable(self.b_stand, self.app.ready())
        enable(self.b_hold, self.app.ready())
        s = self.app.saved_state.get("stand")
        self.captured.config(text=f"Captured {s['date']}: pitch {s['pitch_deg']:+.1f}°, roll {s['roll_deg']:+.1f}°"
                             if s else "Not captured yet.", fg=GREEN if s else DIM)
        if not self.app.lv:
            dial(self.d_pitch, "Pitch", 0, "back", "forward")
            dial(self.d_roll, "Roll", 0, "right", "left")
            self.twin.draw([0] * 6, [False] * 6)

    def state(self):
        s = self.app.saved_state.get("stand")
        return ("done", f"{s['pitch_deg']:+.1f}° / {s['roll_deg']:+.1f}°") if s else ("todo", "")


class PosePage(Page):
    name = "Pose"

    def __init__(self, app):
        super().__init__(app, "Pose, watch and record",
                         "Drive all six at once (this powers every joint), keep poses by name for the sim and the "
                         "gaits, and record what the robot does: joint angles, targets and the IMU, 25 times a second, "
                         "to a CSV the sim can replay and compare against.")
        top = tk.Frame(self, bg=BG)
        top.pack(fill="x")
        left = tk.Frame(top, bg=BG)
        left.pack(side="left", fill="y", anchor="n")
        c = card(left)
        self.sliders = {}
        for key in KEYS:
            row = tk.Frame(c, bg=CARD)
            row.pack(fill="x")
            label(row, f"{'Left' if key[0] == 'l' else 'Right'} {PART[key[1]].lower()}", width=12,
                  fg=BLUE if key[0] == "l" else ORANGE).pack(side="left")
            s = Slider(row, lambda v, k=key: self.drag(k, v))
            s.config(width=300)
            s.pack(side="left")
            self.sliders[key] = s
        row = tk.Frame(c, bg=CARD)
        row.pack(fill="x", pady=(6, 0))
        self.b_poses = []
        for text, pose in (("Stand", [0] * 6), ("Crouch", [20, 20, 0, 20, 20, 0]), ("Lean left", [0, 0, 8, 0, 0, -8]),
                           ("Lean right", [0, 0, -8, 0, 0, 8])):
            b = button(row, text, lambda p=pose: self.go(p), size=9, padx=8)
            b.pack(side="left", padx=(0, 4))
            self.b_poses.append(b)
        self.twin = Twin(top, width=560, height=300)
        self.twin.pack(side="right", anchor="n")

        mid = tk.Frame(self, bg=BG)
        mid.pack(fill="x")
        c = card(mid, side="left", padx=(0, 10))
        label(c, "Saved poses", size=12, bold=True).pack(anchor="w")
        self.lst = tk.Listbox(c, height=6, width=48, bg=BG, fg=TEXT, selectbackground=GO, relief="flat",
                              highlightthickness=1, highlightbackground=EDGE, font=(MONO, 10), activestyle="none")
        self.lst.pack(anchor="w", pady=(4, 4))
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w")
        self.b_keep = button(row, "Keep this pose...", self.keep, bg=GO, hi=GO_HI)
        self.b_go = button(row, "Go to it", self.go_selected)
        self.b_del = button(row, "Delete", self.delete)
        for b in (self.b_keep, self.b_go, self.b_del):
            b.pack(side="left", padx=(0, 6))
        c = card(mid, side="left")
        label(c, "Record", size=12, bold=True).pack(anchor="w")
        self.rec_lbl = label(c, "Not recording.", fg=DIM, wraplength=420)
        self.rec_lbl.pack(anchor="w", pady=(4, 6))
        self.b_rec = button(c, "Start recording", self.toggle_rec, bg=RED, hi=RED_HI, fg="white", bold=True)
        self.b_rec.pack(anchor="w")
        self.pending, self.sent_at = {}, 0.0
        self.poses = self.load_poses()
        self.fill_list()

    def load_poses(self):
        try:
            with open(POSES_FILE, encoding="utf-8") as f:
                return json.load(f).get("poses", {})
        except (OSError, ValueError):
            return {}

    def save_poses(self):
        with open(POSES_FILE, "w", encoding="utf-8") as f:
            json.dump({"order": KEYS, "units": "degrees, the firmware's joint angles", "poses": self.poses}, f, indent=2)

    def fill_list(self):
        self.lst.delete(0, "end")
        for name, p in self.poses.items():
            self.lst.insert("end", f"{name:<14}" + " ".join(f"{x:+5.1f}" for x in p))

    def drag(self, key, v):
        self.pending[key] = v

    def go(self, pose):
        self.pending = {}
        self.app.act("pose " + " ".join(f"{x:g}" for x in pose))

    def keep(self):
        lv = self.app.lv
        if not lv:
            return
        name = simpledialog.askstring("Keep this pose", "Name for this pose:", parent=self)
        if name:
            name = name.strip().replace(" ", "_")[:20]
            self.poses[name] = [round(t, 1) for t in lv["target"]]
            self.save_poses()
            self.fill_list()

    def selected(self):
        sel = self.lst.curselection()
        return list(self.poses)[sel[0]] if sel else None

    def go_selected(self):
        n = self.selected()
        if n:
            self.go(self.poses[n])

    def delete(self):
        n = self.selected()
        if n and self.app.ask("Delete pose", f"Delete the pose {n}?"):
            del self.poses[n]
            self.save_poses()
            self.fill_list()

    def toggle_rec(self):
        if self.app.recorder:
            self.app.stop_recording()
        else:
            self.app.start_recording()
        self.shown()

    def tick(self):
        if not self.pending or not self.app.ready() or not self.app.lv:
            return
        now = time.monotonic()
        if now - self.sent_at < 0.07:
            return
        self.sent_at = now
        pose = [self.pending.get(k, self.app.lv["target"][i]) for i, k in enumerate(KEYS)]
        self.app.send("pose " + " ".join(f"{x:.1f}" for x in pose), quiet=True)
        self.pending = {}

    def live(self, v):
        if self.app.current is not self:
            return
        js = self.app.st.get("joints")
        for i, k in enumerate(KEYS):
            s = self.sliders[k]
            s.enabled = self.app.ready()
            if js:
                s.lo, s.hi = js[i]["cur_lo"], js[i]["cur_hi"]
            s.actual = v["angle"][i]
            if not s.dragging and k not in self.pending:
                s.value = v["target"][i]
            s.draw()
        rec = self.app.recorder
        self.twin.draw(v["angle"], v["on"], v["pitch"], v["roll"], note=f"REC {rec['rows']} rows" if rec else "")
        if rec:
            self.rec_lbl.config(text=f"Recording to recordings/{os.path.basename(rec['path'])}: {rec['rows']} rows, "
                                     f"{rec['rows'] / 25:.0f} s", fg=RED)

    def shown(self):
        ready = self.app.ready()
        for b in (*self.b_poses, self.b_go, self.b_keep, self.b_del, self.b_rec):
            enable(b, ready)
        rec = self.app.recorder
        self.b_rec.config(text="Stop recording" if rec else "Start recording")
        if not rec:
            last = self.app.saved_state.get("last_recording")
            self.rec_lbl.config(text=f"Last: recordings/{last}" if last else "Not recording.", fg=DIM)
        if not self.app.lv:
            self.twin.draw([0] * 6, [False] * 6)

    def state(self):
        return ("done", f"{len(self.poses)} poses") if self.poses else ("todo", "")


class ExportPage(Page):
    name = "Export"

    def __init__(self, app):
        super().__init__(app, "Export to the sim",
                         "Writes everything the board knows, plus the stance from the Stand page, to "
                         "biped_calibration.json, then builds the MuJoCo model (sim/biped.xml) from the CAD's masses and "
                         "sizes with your joint limits. The sim uses the same joint angles as the firmware, and the "
                         "calibration turns them into pulses, so a gait learned in the sim runs on this robot.")
        self.text = tk.Text(self, height=20, bg=CARD, fg=TEXT, insertbackground=TEXT, relief="flat", font=(MONO, 10),
                            highlightthickness=1, highlightbackground=EDGE, padx=12, pady=10, wrap="none")
        self.text.pack(fill="x")
        row = tk.Frame(self, bg=BG)
        row.pack(anchor="w", pady=(10, 0))
        self.b_write = button(row, "Write biped_calibration.json", self.write, bg=GO, hi=GO_HI, bold=True)
        self.b_write.pack(side="left")
        self.b_build = button(row, "Build the sim model", self.build, bg=GO, hi=GO_HI)
        self.b_build.pack(side="left", padx=8)
        self.b_view = button(row, "Open it in MuJoCo", self.view)
        self.b_view.pack(side="left")
        self.note = label(self, "", fg=DIM, wraplength=1000)
        self.note.pack(anchor="w", pady=(8, 0))

    def data(self):
        st, when = self.app.st, datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
        js, g, acc, mt = st.get("joints"), st.get("gyro"), st.get("accel"), st.get("mount")
        if not js:
            return None
        return {
            "version": 1,
            "date": when,
            "source": "Biped Suite, read from the board" + (" (DEMO BOARD, not the robot)" if self.app.demo else ""),
            "conventions": {
                "frame": "X forward, Y left, Z up, mm in the CAD, m in the sim",
                "angles": "degrees, 0 = standing straight; hip + thigh forward, knee + shin folds back, "
                          "ankle + sole rolls outward",
                "pulse_us": "1500 + trim_us + dir * gain_us_per_deg * angle_deg",
                "imu": "pitch + leaning forward, roll + leaning left; robot = mount_rows * board",
            },
            "joints": [{"name": j["name"], "pin": j["pin"], "dir": j["dir"], "trim_us": j["trim"],
                        "gain_us_per_deg": round(j["gain"], 3), "lo_deg": j["lo"], "hi_deg": j["hi"],
                        "confirmed": bool(j["ok"])} for j in js],
            "servo_saved_on_board": bool(st.get("servo", {}).get("stored")) and not st.get("servo", {}).get("dirty"),
            "imu": {
                "accel_offset_g": acc["off"] if acc else None,
                "accel_scale": acc["scale"] if acc else None,
                "accel_from": SOURCES[acc["from"]] if acc else None,
                "gyro_bias_dps": (g["store"] if g["saved"] else g["b"]) if g else None,
                "mount_rows_forward_left_up": mt["m"] if mt else None,
                "mount_from": SOURCES[mt["from"]] if mt else None,
            },
            "stand": self.app.saved_state.get("stand"),
            "poses": self.app.pages[6].poses,
        }

    def fill(self):
        d = self.data()
        lines = []
        if not d:
            lines.append("Connect the board: the calibration is read from it.")
        else:
            lines.append(f"{'joint':<6}{'pin':>4}{'dir':>5}{'trim':>7}{'gain':>7}{'range':>14}   direction")
            for j in d["joints"]:
                lines.append(f"{j['name']:<6}{j['pin']:>4}{j['dir']:>+5d}{j['trim_us']:>+7d}{j['gain_us_per_deg']:>7.2f}"
                             f"{j['lo_deg']:>+7.0f} {j['hi_deg']:>+5.0f}    {'confirmed' if j['confirmed'] else 'NOT CONFIRMED'}")
            lines.append("")
            lines.append("servo calibration " + ("saved on the board" if d["servo_saved_on_board"] else
                                                  "NOT SAVED on the board (Legs page: Save to board)"))
            imu = d["imu"]
            if imu["accel_offset_g"]:
                lines.append("accel   offset {:+.4f} {:+.4f} {:+.4f} g, scale {:.4f} {:.4f} {:.4f}   ({})".format(
                    *imu["accel_offset_g"], *imu["accel_scale"], imu["accel_from"]))
            if imu["gyro_bias_dps"]:
                lines.append("gyro    {:+.3f} {:+.3f} {:+.3f} deg/s".format(*imu["gyro_bias_dps"]))
            if imu["mount_rows_forward_left_up"]:
                m = imu["mount_rows_forward_left_up"]
                lines.append(f"mount   forward is {nearest_axis(m[0])[0]}, up is {nearest_axis(m[2])[0]}   ({imu['mount_from']})")
            s = d["stand"]
            lines.append("stand   " + (f"pitch {s['pitch_deg']:+.2f}, roll {s['roll_deg']:+.2f} deg ({s['date']})" if s else
                                       "not captured (Stand page)"))
            lines.append("poses   " + (", ".join(d["poses"]) if d["poses"] else "none kept (Pose page)"))
        if os.path.exists(CAL_FILE):
            lines.append("")
            lines.append(f"last written {datetime.datetime.fromtimestamp(os.path.getmtime(CAL_FILE)):%Y-%m-%d %H:%M}: {CAL_FILE}")
        self.text.config(state="normal")
        self.text.delete("1.0", "end")
        self.text.insert("end", "\n".join(lines) + "\n")
        self.text.config(state="disabled")

    def write(self):
        d = self.data()
        if not d:
            return
        if self.app.demo and not self.app.ask("Demo board", "This is the demo board, not the robot. Write its made-up "
                                                            "calibration over biped_calibration.json anyway?"):
            return
        with open(CAL_FILE, "w", encoding="utf-8") as f:
            json.dump(d, f, indent=2)
        self.note.config(text=f"Written to {CAL_FILE}", fg=GREEN)
        self.fill()

    def run_py(self, args, what):
        self.note.config(text=f"{what}...", fg=AMBER)

        def go():
            try:
                p = subprocess.run([sys.executable, *args], capture_output=True, text=True, cwd=SIM_DIR, timeout=300,
                                   creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
                out = (p.stdout + p.stderr).strip().splitlines()
                self.app.link.events.put(("note", p.returncode == 0, "\n".join(out[-10:]) or what))
            except (OSError, subprocess.TimeoutExpired) as e:
                self.app.link.events.put(("note", False, str(e)))
        threading.Thread(target=go, daemon=True).start()

    def build(self):
        self.run_py([os.path.join(SIM_DIR, "build_model.py"), "--calibration", CAL_FILE], "Building sim/biped.xml")

    def view(self):
        at = f"{self.app.winfo_rootx() + 60},{self.app.winfo_rooty() + 60}"   # over the panel, on its screen
        subprocess.Popen([sys.executable, os.path.join(SIM_DIR, "sim_check.py"), "--view", "--at", at], cwd=SIM_DIR,
                         creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        self.note.config(text="Opening the MuJoCo viewer (needs the mujoco package: see sim/README.md).", fg=DIM)

    def shown(self):
        self.fill()
        enable(self.b_write, self.app.st.get("joints") is not None)

    def state(self):
        return ("done", "written") if os.path.exists(CAL_FILE) else ("todo", "")


class WalkPage(Page):
    name = "Walk"
    # the board's two gaits (firmware/src/walk.h): "walk" is the shuffle, "rock" the rock
    SHUFFLE = [("steps", "Steps", 1, 40, 1, 6), ("lean", "Lean °", 3, 18, 1, 12), ("swing", "Swing °", 4, 40, 2, 20),
               ("hold", "Hold ms", 0, 1000, 50, 150)]
    ROCK = [("rsteps", "Steps", 1, 40, 1, 10), ("rswing", "Swing °", 0, 40, 2, 30), ("tilt", "Tilt °", 4, 14, 0.5, 9),
            ("freq", "Rocks/s", 0.6, 2.0, 0.1, 1.3), ("lift", "Lift °", 0, 25, 1, 0)]
    INTS = ("steps", "hold", "rsteps")

    def __init__(self, app):
        super().__init__(app, "Walk it, untethered",
                         "Shuffle: lean over one foot with both ankles and swing the legs, soles flat. Rock: the robot "
                         "rocks side to side and swings its legs with it, each rock sized from the lean the MPU measured. "
                         "Heading hold: the gyro steers both (the robot stands still half a second first, to measure it). "
                         "Flat floor, room ahead, a hand ready; WiFi and no cable for true readings. Stand, then Walk. "
                         "Stop walking stands it; STOP makes it limp, so it drops. Every walk is recorded for the sim to "
                         "replay.")
        self.badge = label(self, "", size=11, bold=True)
        self.badge.pack(anchor="w")
        top = tk.Frame(self, bg=BG)
        top.pack(fill="x", pady=(8, 0))
        left = tk.Frame(top, bg=BG)
        left.pack(side="left", anchor="n")

        saved = app.saved_state.get("walk", {})
        c = card(left, fill="x")
        row = self.gait_head = tk.Frame(c, bg=CARD)
        row.pack(anchor="w", pady=(0, 8))
        self.gait = tk.StringVar(value=saved.get("gait", "shuffle"))
        for value, text in (("shuffle", "Shuffle"), ("rock", "Rock")):
            tk.Radiobutton(row, text=text, value=value, variable=self.gait, command=self.show_gait, font=(FONT, 10),
                           bg=CARD, fg=TEXT, selectcolor=BG, activebackground=CARD, activeforeground=TEXT,
                           highlightthickness=0, takefocus=0).pack(side="left", padx=(0, 10))
        # steering: the gyro's heading hold, none, or a fixed steer through one lever or both (a test of what
        # turns the robot: walk.cpp "heading fixed <steer> [both|ankles|hips|time]"; "time" lingers on one foot)
        label(row, "Steering", fg=DIM, size=9, bg=CARD).pack(side="left", padx=(16, 6))
        mode = saved.get("steer_mode") or ("hold" if saved.get("heading", True) else "off")
        self.steer_mode = tk.StringVar(value=mode)
        for value, text in (("hold", "Heading hold"), ("off", "Off"), ("fixed", "Fixed")):
            tk.Radiobutton(row, text=text, value=value, variable=self.steer_mode, command=self.show_steer,
                           font=(FONT, 10), bg=CARD, fg=TEXT, selectcolor=BG, activebackground=CARD,
                           activeforeground=TEXT, highlightthickness=0, takefocus=0).pack(side="left", padx=(0, 6))
        fixed = saved.get("fixed") or {}
        self.fixed_sb = tk.Spinbox(row, from_=-2, to=2, increment=0.25, width=5, font=(FONT, 10), bg=BG, fg=TEXT,
                                   relief="flat", buttonbackground=BTN, insertbackground=TEXT, justify="center",
                                   highlightthickness=1, highlightbackground=EDGE, highlightcolor=BLUE)
        self.fixed_sb.delete(0, "end")
        self.fixed_sb.insert(0, f"{fixed.get('steer', 1.0):g}")
        self.fixed_sb.pack(side="left")
        self.lever = tk.StringVar(value=fixed.get("lever", "both"))
        self.lever_menu = tk.OptionMenu(row, self.lever, "both", "ankles", "hips", "time")
        self.lever_menu.config(font=(FONT, 9), bg=BTN, fg=TEXT, activebackground=BTN_HI, activeforeground=TEXT,
                               highlightthickness=0, relief="flat", bd=0, width=6)
        self.lever_menu["menu"].config(font=(FONT, 9), bg=CARD, fg=TEXT)
        self.lever_menu.pack(side="left", padx=(4, 0))
        self.vals = {}
        self.rows = {}
        for gait, fields in (("shuffle", self.SHUFFLE), ("rock", self.ROCK)):
            row = self.rows[gait] = tk.Frame(c, bg=CARD)
            for key, text, lo, hi, inc, default in fields:
                label(row, text, fg=DIM, size=9).pack(side="left", padx=(0, 4))
                sb = tk.Spinbox(row, from_=lo, to=hi, increment=inc, width=5, font=(FONT, 10), bg=BG, fg=TEXT,
                                relief="flat", buttonbackground=BTN, insertbackground=TEXT, justify="center",
                                highlightthickness=1, highlightbackground=EDGE, highlightcolor=BLUE)
                sb.delete(0, "end")
                sb.insert(0, f"{saved.get(key, default):g}")
                sb.pack(side="left", padx=(0, 14))
                self.vals[key] = (sb, lo, hi)
        self.show_gait()
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w", pady=(8, 0))
        label(row, "Speed", fg=DIM, size=9).pack(side="left", padx=(0, 4))
        self.speed = tk.Scale(row, from_=20, to=120, orient="horizontal", showvalue=False, length=220, bg=BLUE,
                              troughcolor=EDGE, activebackground=BLUE, highlightthickness=0, bd=0, sliderrelief="flat",
                              width=12, takefocus=0, command=lambda v: self.speed_lbl.config(text=f"{int(float(v))}°/s"))
        self.speed.set(app.saved_state.get("walk", {}).get("speed", 60))
        self.speed.pack(side="left")
        self.speed_lbl = label(row, f"{int(self.speed.get())}°/s", width=7, bg=CARD)
        self.speed_lbl.pack(side="left")
        self.speed_note = label(row, "", fg=DIM, size=9, bg=CARD)
        self.speed_note.pack(side="left", padx=(6, 0))
        # each walk starts with the steer the last walk of its gait ended on (@learned); Forget sends heading reset
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w", pady=(8, 0))
        self.learned_lbl = label(row, "", fg=DIM, size=9, bg=CARD)
        self.learned_lbl.pack(side="left")
        self.b_forget = button(row, "Forget it", lambda: app.send("heading reset"), size=9)
        self.fixed_lbl = label(c, "", fg=AMBER, size=9, bg=CARD)   # @fixed: a fixed steer set on the board
        self.fixed_lbl.pack(anchor="w")
        # a note for the walks: what's different (the floor, the feet, the battery). It goes into each walk's
        # recording and Compare today's walks groups by it; it stays until it's changed
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w", pady=(8, 0))
        label(row, "Note", fg=DIM, size=9, bg=CARD).pack(side="left", padx=(0, 6))
        self.note = tk.Entry(row, width=34, bg=BG, fg=TEXT, insertbackground=TEXT, relief="flat", font=(FONT, 10),
                             highlightthickness=1, highlightbackground=EDGE, highlightcolor=BLUE)
        self.note.insert(0, app.saved_state.get("walk", {}).get("note", ""))
        self.note.pack(side="left")
        label(row, "what's different: carpet, new feet, fresh battery... (kept for the next walks)", fg=DIM, size=9,
              bg=CARD).pack(side="left", padx=(6, 0))
        self.show_gait()
        self.show_steer()

        row = tk.Frame(left, bg=BG)
        row.pack(anchor="w", pady=(10, 0))
        self.b_stand = button(row, "Stand", self.stand, size=11)
        self.b_stand.pack(side="left")
        self.b_walk = button(row, "Walk", self.walk, bg=GO, hi=GO_HI, bold=True, size=12, padx=26)
        self.b_walk.pack(side="left", padx=8)
        self.b_halt = button(row, "Stop walking (stand)", lambda: app.act("c"), size=11)
        self.b_halt.pack(side="left")
        # walk.cpp "heading still": the robot stands still while the gyro's heading is watched, so a walk's
        # drift can be told from the gyro's own creep
        self.b_still = button(row, f"Gyro still test ({STILL_S} s)", self.still_test, size=11)
        self.b_still.pack(side="left", padx=(8, 0))
        self.stilling = False
        self.doing = label(left, "", fg=AMBER, size=11, bold=True)
        self.doing.pack(anchor="w", pady=(8, 0))
        self.steer_lbl = label(left, "", fg=DIM, font=(MONO, 9))   # the board's @step lines: heading and steer
        self.steer_lbl.pack(anchor="w", pady=(2, 0))
        self.hint_lbl = label(left, "", fg=DIM, size=9, wraplength=700)   # after a walk: what it means
        self.hint_lbl.pack(anchor="w", pady=(2, 0))
        dials = tk.Frame(left, bg=BG)
        dials.pack(anchor="w", pady=(6, 0))
        self.d_pitch = tk.Canvas(dials, width=250, height=160, bg=CARD, highlightthickness=1, highlightbackground=EDGE)
        self.d_pitch.pack(side="left", padx=(0, 10))
        self.d_roll = tk.Canvas(dials, width=250, height=160, bg=CARD, highlightthickness=1, highlightbackground=EDGE)
        self.d_roll.pack(side="left")
        right = tk.Frame(top, bg=BG)
        right.pack(side="right", anchor="n")
        self.twin = Twin(right, width=480, height=230)   # the width sets its scale: 230 high loses nothing
        self.twin.pack(anchor="n")
        self.build_plan(right)

        c = card(self, pady=(10, 0))
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w")
        self.b_first = button(row, "Walk it in the sim first", self.sim_walk)
        self.b_first.pack(side="left")
        self.b_compare = button(row, "Compare the last walk with the sim", self.compare, bg=GO, hi=GO_HI)
        self.b_compare.pack(side="left", padx=8)
        self.b_watch = button(row, "Watch the sim replay it", self.watch)
        self.b_watch.pack(side="left")
        self.b_walks = button(row, "Compare today's walks", self.compare_walks)
        self.b_walks.pack(side="left", padx=(8, 0))
        self.last = label(c, "", fg=DIM, size=10)
        self.last.pack(anchor="w", pady=(8, 0))
        self.result = label(c, "", fg=DIM, font=(MONO, 9))
        self.result.pack(anchor="w", pady=(4, 0))
        self.walking = None            # {"n": steps, "done": feet put down} while a walk runs
        self.stop_rec_at = None
        self.asked = False
        self.plan_load()

    # settings
    def show_gait(self):
        for gait, row in self.rows.items():
            if gait == self.gait.get():
                row.pack(anchor="w", after=self.gait_head)
            else:
                row.pack_forget()
        if hasattr(self, "speed_note"):     # the rock runs its servos at a fixed rate (walk.cpp ROCK_DPS)
            rock = self.gait.get() == "rock"
            self.speed.config(state="disabled" if rock else "normal", bg=EDGE if rock else BLUE)
            self.speed_note.config(text="the rock sets its own pace: Speed only matters for standing up" if rock else "")

    def show_steer(self):
        on = self.steer_mode.get() == "fixed"
        self.fixed_sb.config(state="normal" if on else "disabled")
        self.lever_menu.config(state="normal" if on else "disabled")

    def settings(self):
        out = {}
        for key, (sb, lo, hi) in self.vals.items():
            try:
                v = float(sb.get())
            except ValueError:
                v = None
            if v is None or not lo <= v <= hi:
                self.app.say(f"{key} has to be a number from {lo:g} to {hi:g}.", "bad")
                return None
            out[key] = int(v) if key in self.INTS else v
        out["speed"] = int(self.speed.get())
        out["gait"] = self.gait.get()
        mode = self.steer_mode.get()
        out["steer_mode"] = mode
        out["heading"] = mode == "hold"
        if mode == "fixed":
            try:
                v = float(self.fixed_sb.get())
            except ValueError:
                v = None
            if v is None or not -2 <= v <= 2:
                self.app.say("The fixed steer has to be a number from -2 to 2 (1 is full steer, + turns right).", "bad")
                return None
            out["fixed"] = {"steer": v, "lever": self.lever.get()}
        note = " ".join(self.note.get().split())[:80]
        if note:
            out["note"] = note
        self.app.saved_state["walk"] = out
        self.app.save_state()
        return out

    @staticmethod
    def describe(p):
        """One line for a walk's settings, either gait (older records are all shuffles)."""
        if p.get("gait") == "rock":
            text = (f"rock, {p['rsteps']} steps, swing {p['rswing']:g}, tilt {p['tilt']:g}, {p['freq']:g}/s"
                    + (f", lift {p['lift']:g}" if p.get("lift") else ""))
        else:
            text = f"{p['steps']} steps, lean {p['lean']:g}, swing {p['swing']:g}, {p['speed']}°/s"
        if p.get("fixed"):
            f = p["fixed"]
            lv = f.get("lever", "both")
            text += f", fixed steer {f['steer']:+g}" + ("" if lv == "both" else " (time on each foot)" if lv == "time"
                                                         else f" ({lv} only)")
        elif "heading" in p:
            text += ", heading hold " + ("on" if p["heading"] else "off")
        if p.get("note"):
            text += f', "{p["note"]}"'
        return text

    def last_csv(self):
        w = self.app.saved_state.get("last_walk")
        p = w and os.path.join(REC_DIR, w["csv"])
        return p if p and os.path.exists(p) else None

    # actions
    def stand(self):
        self.app.send("speed 30")
        self.app.act("c")

    def walk(self, plan=None):
        """Starts a walk with the page's settings; plan: {"name", "step", "of"} when the walk plan runs it.
        True if it started."""
        s = self.settings()
        if not s or not self.app.pages[5].standing():
            return False
        if not self.asked:
            if not self.app.ask("Walk", "Is the robot standing on a flat floor with room ahead of it, and is a hand "
                                        "ready to catch it?" + ("" if self.app.over_wifi() else
                                                                 "\n\nIt's still on the USB cable: the cable pulls on it "
                                                                 "and spoils the readings. Walk anyway?")):
                return False
            self.asked = True
        self.app.stop_recording()
        path = self.app.start_recording({"walk": s, **({"plan": plan} if plan else {})})
        rock = s["gait"] == "rock"
        self.walking = {"n": s["rsteps"] if rock else s["steps"], "done": 0, "params": s, "path": path, "plan": plan}
        self.stop_rec_at = None
        if s.get("fixed"):
            self.app.send(f"heading fixed {s['fixed']['steer']:g} {s['fixed']['lever']}")
        else:
            self.app.send(f"heading {'on' if s['heading'] else 'off'}")   # also ends a fixed steer
        self.app.send(f"speed {s['speed']}")
        if rock:
            self.app.act(f"rock {s['rsteps']} {s['rswing']:g} {s['tilt']:g} {s['freq']:g} {s['lift']:g}")
        else:
            self.app.act(f"walk {s['steps']} {s['lean']:g} {s['swing']:g} {s['hold']}")
        self.doing.config(text="Rocking..." if rock else "Walking...", fg=AMBER)
        self.steer_lbl.config(text="")
        self.hint_lbl.config(text="")
        return True

    def sim_args(self, extra):
        return [sys.executable, os.path.join(SIM_DIR, "sim_check.py"), *extra]

    def run_sim(self, args, what):
        self.result.config(text=f"{what}...", fg=AMBER)

        def go():
            try:
                p = subprocess.run(args, capture_output=True, text=True, cwd=SIM_DIR, timeout=600,
                                   creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
                out = (p.stdout + p.stderr).strip().splitlines()
                self.app.link.events.put(("walknote", p.returncode == 0, "\n".join(out[-6:]) or what))
            except (OSError, subprocess.TimeoutExpired) as e:
                self.app.link.events.put(("walknote", False, str(e)))
        threading.Thread(target=go, daemon=True).start()

    def at_panel(self):
        return f"{self.app.winfo_rootx() + 60},{self.app.winfo_rooty() + 60}"   # over the panel, on its screen

    def sim_walk(self):
        s = self.settings()
        if not s:
            return
        if s["gait"] == "rock":
            args = ["--gait", "--rock", "--steps", str(s["rsteps"]), "--swing", f"{s['rswing']:g}", "--tilt",
                    f"{s['tilt']:g}", "--freq", f"{s['freq']:g}", "--lift", f"{s['lift']:g}", "--speed", str(s["speed"])]
        else:
            args = ["--gait", "--steps", str(s["steps"]), "--speed", str(s["speed"]), "--lean", f"{s['lean']:g}",
                    "--swing", f"{s['swing']:g}", "--hold", str(s["hold"])]
        if s.get("fixed"):
            args += ["--fixed", f"{s['fixed']['steer']:g}", "--lever", s["fixed"]["lever"]]
        elif not s["heading"]:
            args.append("--noheading")
        self.run_sim(self.sim_args(args + ["--view", "--at", self.at_panel()]),
                     "The sim is walking it (close the MuJoCo window when you've seen it)")

    def compare(self):
        p = self.last_csv()
        if p:
            self.run_sim(self.sim_args(["--replay", p]), "Replaying the walk in the sim")

    def watch(self):
        p = self.last_csv()
        if p:
            self.run_sim(self.sim_args(["--replay", p, "--view", "--at", self.at_panel()]),
                         "The sim is replaying the walk (close the MuJoCo window when you've seen it)")

    def sim_result(self, ok, text):
        self.result.config(text=text, fg=GREEN if ok else RED)

    def still_test(self, secs=None):
        if not self.app.ready():
            return False
        secs = secs or STILL_S
        self.stilling = True
        self.hint_lbl.config(text="")
        self.doing.config(text=f"Gyro still test: keep the robot still, don't touch it or the table ({secs + 0.5:g} s)...",
                          fg=AMBER)
        self.app.send(f"heading still {secs}")
        self.buttons()
        return True

    def still_result(self, a):
        """@still run <s> | @still stopped | @still <seconds> <crept> <raw>"""
        if a[0] == "run":
            self.stilling = True
            return
        self.stilling = False
        if a[0] == "stopped":
            self.doing.config(text="Gyro still test stopped: the robot moved (the board's log says what). Try again "
                                   "with it standing on its own.", fg=AMBER)
            self.plan_still_done(None)
            return
        try:
            secs, crept, raw = map(float, a[:3])
        except ValueError:
            return
        self.plan_still_done(f"crept {crept:+.2f}° in {secs:.0f} s ({raw:+.2f}° before the drift correction)")
        rate = crept / secs if secs else 0.0
        self.doing.config(text=f"Gyro still test: in {secs:.0f} s standing still the heading crept {crept:+.2f}°, "
                               f"after the correction every walk makes ({raw:+.2f}° before it).",
                          fg=GREEN if abs(rate) < 0.1 else AMBER)
        self.hint_lbl.config(text="A 10-step rock takes about 4 s and a 10-step shuffle about 10 s, so the gyro alone "
                                  f"adds about {abs(rate) * 4:.2f}° and {abs(rate) * 10:.2f}° to them. A walk's drift well "
                                  "above that is the robot turning, not the gyro." if abs(rate) < 0.3 else
                                  "That's a lot of creep: calibrate the gyro (Gyro page) with the robot still, then test "
                                  "again. Until then the walks' headings drift with it.", fg=DIM if abs(rate) < 0.3 else AMBER)
        try:
            os.makedirs(REC_DIR, exist_ok=True)
            path = os.path.join(REC_DIR, "gyro_still.csv")
            new = not os.path.exists(path)
            with open(path, "a", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["when", "seconds", "crept_deg", "raw_deg", "board"])
                w.writerow([datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), f"{secs:.1f}", f"{crept:.3f}",
                            f"{raw:.3f}", "demo" if self.app.demo else self.app.st.get("board", "")])
        except OSError:
            pass

    def compare_walks(self, plan=None):
        """walk_report.py over the newest day's recordings, or one walk plan's (plan: its name and sig; a plan can
        be testing new firmware, so the day's other walks stay out): a table and a chart, in a window over the panel."""
        if not walk_report:
            self.result.config(text="walk_report.py (or numpy) is missing, so the walks can't be compared.", fg=RED)
            return
        self.result.config(text="Comparing the walks...", fg=AMBER)

        def go():
            try:
                runs = walk_report.load(REC_DIR, plan=plan["sig"] if plan else None)
                text = walk_report.report(runs)
                if plan:
                    text = f"Walk plan: {plan['name']}. " + text
                png = walk_report.chart(runs, os.path.join(REC_DIR, f"walk_report_{runs[-1]['day']}"
                                                           f"{'_' + plan['sig'] if plan else ''}.png"),
                                        dpi=100) if runs else None
                self.app.link.events.put(("walkreport", text, png))
            except Exception as e:      # a bad recording must not take the panel down
                self.app.link.events.put(("walknote", False, f"Comparing the walks failed: {e}"))
        threading.Thread(target=go, daemon=True).start()

    def show_report(self, text, png):
        self.result.config(text="The walks are compared in their own window. The chart is saved in recordings/.",
                           fg=GREEN)
        old = getattr(self, "report_win", None)
        if old is not None and old.winfo_exists():
            old.destroy()
        win = self.report_win = tk.Toplevel(self.app, bg=BG)
        win.title("Walks compared")
        if png and os.path.exists(png):
            win.img = tk.PhotoImage(file=png)
            tk.Label(win, image=win.img, bg="white", bd=0).pack(padx=10, pady=(10, 6))
        t = tk.Text(win, height=min(14, text.count(chr(10)) + 2), width=150, bg=CARD, fg=TEXT, relief="flat",
                    font=(MONO, 9), wrap="none", highlightthickness=0, padx=8, pady=6)
        t.insert("1.0", text)
        t.config(state="disabled")
        t.pack(fill="x", padx=10, pady=(0, 10))
        win.geometry(f"+{self.app.winfo_rootx() + 30}+{self.app.winfo_rooty() + 30}")   # over the panel, its screen

    # the walk plan (walk_plan.json, next to this file): a list of steps, each a walk with its exact settings, a
    # gyro still test, or a restart of the board (does the learned steer stay in flash?). One click a step, so
    # between walks all you do is put the robot back. A walk that doesn't finish stays the current step until
    # it's walked again or skipped. Where the plan is goes into suite_state.json ("plan"), so closing the panel
    # loses nothing; a plan with different steps starts at step 1. Plan walks carry "plan" in their recording.
    #   {"name": "...", "before": "said before every walk", "base": {walk settings, as the page saves them},
    #    "steps": [{"why": "...", <settings that differ from base>}, {"do": "still", "seconds": 10},
    #              {"do": "restart"}, ...]}
    PLAN_W = 456

    def build_plan(self, parent):
        c = self.plan_card = tk.Frame(parent, bg=CARD, padx=12, pady=10, highlightthickness=1,
                                      highlightbackground=EDGE)        # packed once there's a plan
        head = tk.Frame(c, bg=CARD)
        head.pack(fill="x")
        self.plan_title = label(head, "", size=11, bold=True, bg=CARD)
        self.plan_title.pack(side="left")
        self.plan_count = label(head, "", fg=DIM, size=10, bg=CARD)
        self.plan_count.pack(side="right")
        self.plan_bar = Bar(c, width=self.PLAN_W, height=6)
        self.plan_bar.pack(anchor="w", pady=(6, 6))
        self.plan_what = label(c, "", size=10, bg=CARD, wraplength=self.PLAN_W)
        self.plan_what.pack(anchor="w")
        self.plan_why = label(c, "", fg=DIM, size=9, bg=CARD, wraplength=self.PLAN_W)
        self.plan_why.pack(anchor="w", pady=(2, 0))
        self.plan_before = label(c, "", fg=AMBER, size=10, bg=CARD, wraplength=self.PLAN_W)
        self.plan_before.pack(anchor="w", pady=(6, 0))
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w", pady=(8, 0))
        self.b_plan = button(row, "", self.plan_go, bg=GO, hi=GO_HI, bold=True, size=12, padx=18)
        self.b_plan.pack(side="left")
        self.b_plan_skip = button(row, "Skip", lambda: self.plan_move(1), size=9)
        self.b_plan_skip.pack(side="left", padx=(8, 0))
        self.b_plan_back = button(row, "Back", lambda: self.plan_move(-1), size=9)
        self.b_plan_back.pack(side="left", padx=(6, 0))
        self.b_plan_over = button(row, "Start over", self.plan_over, size=9)
        self.b_plan_over.pack(side="left", padx=(6, 0))
        self.plan_last = label(c, "", fg=DIM, size=9, bg=CARD, wraplength=self.PLAN_W)
        self.plan_last.pack(anchor="w", pady=(8, 0))
        self.plan = None             # {"name", "steps", "st"} once walk_plan.json is read
        self.plan_mtime = -1.0
        self.plan_err = None
        self.plan_checked = 0.0
        self.plan_now = None         # the plan's still test, while it runs: {"step"}
        self.plan_wait = None        # a restart step: {"i", "boot", "before"}
        self.learned_now = None      # the board's last @learned: (shuffle, rock)
        self.plan_btn = None         # what the big button says now, and whether it's on

    def plan_steps(self, d):
        """The plan's steps, checked: every walk complete (base + its own settings) and inside the page's limits."""
        base, before = d.get("base") or {}, d.get("before", "")
        limits = {k: (lo, hi) for k, _, lo, hi, _, _ in self.SHUFFLE + self.ROCK}
        limits["speed"] = (20, 120)
        need = {"shuffle": [f[0] for f in self.SHUFFLE], "rock": [f[0] for f in self.ROCK]}
        out = []
        for n, e in enumerate(d["steps"], 1):
            do = e.get("do", "walk")
            step = {"do": do, "why": e.get("why", ""), "before": e.get("before", before if do == "walk" else "")}
            if do == "walk":
                w = {**base, **{k: v for k, v in e.items() if k not in ("do", "why", "before")}}
                if w.get("gait") not in need:
                    raise ValueError(f"step {n}: gait has to be shuffle or rock")
                for k in need[w["gait"]] + ["speed"]:
                    lo, hi = limits[k]
                    if not isinstance(w.get(k), (int, float)) or not lo <= w[k] <= hi:
                        raise ValueError(f"step {n}: {k} has to be a number from {lo:g} to {hi:g}")
                w["steer_mode"] = w.get("steer_mode", "hold")
                if w["steer_mode"] not in ("hold", "off", "fixed"):
                    raise ValueError(f"step {n}: steer_mode has to be hold, off or fixed")
                if w["steer_mode"] == "fixed":
                    f = w.get("fixed") or {}
                    if not isinstance(f.get("steer"), (int, float)) or not -2 <= f["steer"] <= 2 \
                            or f.get("lever", "both") not in ("both", "ankles", "hips", "time"):
                        raise ValueError(f"step {n}: fixed needs a steer from -2 to 2 and a lever")
                step["walk"] = w
            elif do == "still":
                step["seconds"] = e.get("seconds", STILL_S)
                if not isinstance(step["seconds"], int) or not 1 <= step["seconds"] <= 120:
                    raise ValueError(f"step {n}: seconds has to be a whole number from 1 to 120")
            elif do != "restart":
                raise ValueError(f"step {n}: do has to be walk, still or restart")
            out.append(step)
        if not out:
            raise ValueError("it has no steps")
        return out

    def plan_load(self):
        """Reads walk_plan.json whenever it changes (checked every second): a new plan shows up by itself."""
        try:
            mtime = os.path.getmtime(PLAN_FILE)
        except OSError:
            mtime = None
        if mtime == self.plan_mtime:
            return
        self.plan_mtime = mtime
        self.plan, self.plan_err = None, None
        if mtime is not None:
            try:
                with open(PLAN_FILE, encoding="utf-8") as f:
                    d = json.load(f)
                steps = self.plan_steps(d)
                sig = hashlib.md5(json.dumps(steps, sort_keys=True).encode()).hexdigest()[:12]
                st = self.app.saved_state.get("plan") or {}
                if st.get("sig") != sig:
                    st = {"sig": sig, "name": d.get("name") or "Walk plan", "at": 0, "log": []}
                    self.app.saved_state["plan"] = st
                    self.app.save_state()
                self.plan = {"name": d.get("name") or "Walk plan", "steps": steps, "st": st}
            except (OSError, ValueError, TypeError, KeyError, AttributeError) as e:
                self.plan_err = f"walk_plan.json can't be used: {e}"
                self.plan_mtime = -1.0                       # maybe caught half written: read it again
        self.plan_wait = None
        self.plan_show()
        step = self.plan_step()
        if step and step["do"] == "walk" and not self.walking:
            self.plan_apply(step["walk"])

    def plan_step(self):
        p = self.plan
        return p["steps"][p["st"]["at"]] if p and p["st"]["at"] < len(p["steps"]) else None

    @staticmethod
    def plan_params(w):
        """A plan walk as the page's settings() would have it (for describe())."""
        p = {**w, "heading": w["steer_mode"] == "hold"}
        if w["steer_mode"] != "fixed":
            p.pop("fixed", None)
        return p

    def plan_show(self):
        p = self.plan
        if not p and not self.plan_err:
            self.plan_card.pack_forget()
            return
        if not self.plan_card.winfo_manager():
            self.plan_card.pack(anchor="n", fill="x", pady=(10, 0))
        if not p:
            self.plan_title.config(text="Walk plan")
            self.plan_count.config(text="")
            self.plan_bar.set(0)
            self.plan_what.config(text=self.plan_err, fg=RED)
            for w in (self.plan_why, self.plan_before, self.plan_last):
                w.config(text="")
            self.plan_buttons()
            return
        at, n = p["st"]["at"], len(p["steps"])
        step = self.plan_step()
        self.plan_title.config(text=p["name"])
        self.plan_count.config(text=f"step {at + 1} of {n}" if step else f"all {n} done")
        self.plan_bar.set(at / n, GREEN if not step else BLUE)
        if step is None:
            what = f"All {n} steps done. Compare this plan's walks puts them side by side."
        elif step["do"] == "walk":
            w = step["walk"]
            what = ("Rock: " if w["gait"] == "rock" else "Shuffle: ") + self.describe(self.plan_params(w))
        elif step["do"] == "still":
            what = (f"Gyro still test, {step['seconds']} s: the robot stands on its own and nobody touches it or the "
                    "table.")
        else:
            what = ("Restart the board: switch the robot off and on again (and pull the USB cable if it's in). The "
                    "panel reconnects and checks the learned steer is still there.")
        self.plan_what.config(text=what, fg=TEXT)
        self.plan_why.config(text=step["why"] if step else "")
        self.plan_before.config(text=step["before"] if step else "")
        log = p["st"]["log"]
        ok = log[-1]["ok"] if log else None
        self.plan_last.config(text=log[-1]["text"] if log else "", fg=GREEN if ok else DIM if ok is None else AMBER)
        if step and step["do"] == "restart":
            if not self.plan_wait or self.plan_wait["i"] != at:
                self.plan_wait = {"i": at, "boot": self.app.boot_id, "before": self.learned_now}
        else:
            self.plan_wait = None
        self.plan_buttons()

    def plan_busy(self):
        return bool(self.walking or self.stilling or self.plan_now or (self.app.lv and self.app.lv["busy"]))

    def plan_buttons(self):
        p, step = self.plan, self.plan_step()
        busy, ready = self.plan_busy(), self.app.ready()
        at = p["st"]["at"] if p else 0
        if not p:
            want = ("No plan", False)
        elif step is None:
            want = ("Compare this plan's walks", not busy)
        elif self.walking and self.walking.get("plan") and not self.walking.get("ended"):
            want = (f"Walking step {self.walking['plan']['step']}...", False)
        elif self.plan_now:
            want = ("Still test running...", False)
        elif step["do"] == "restart":
            want = ("Waiting for the restart...", False)
        elif not ready:
            want = ("Waiting for the board...", False)
        elif step["do"] == "still":
            want = (f"Gyro still test: step {at + 1}", not busy)
        elif not self.app.pages[5].standing():
            want = ("Stand it up first", not busy and not self.app.bench())
        else:
            log = p["st"]["log"]
            again = bool(log) and log[-1]["step"] == at + 1 and log[-1]["do"] == "walk" and not log[-1]["ok"]
            verb = "Rock" if step["walk"]["gait"] == "rock" else "Walk"
            want = (f"{'Again: ' if again else ''}{verb} step {at + 1}", not busy and not self.app.bench())
        if want != self.plan_btn:
            self.plan_btn = want
            self.b_plan.config(text=want[0])
            enable(self.b_plan, want[1])
        nav = bool(p) and not busy
        enable(self.b_plan_skip, nav and step is not None)
        enable(self.b_plan_back, nav and at > 0)
        enable(self.b_plan_over, nav and at > 0)

    def plan_apply(self, w):
        """A plan walk's settings into the page's controls: what the page shows is what it walks."""
        self.gait.set(w["gait"])
        for key, (sb, lo, hi) in self.vals.items():
            if key in w:
                sb.delete(0, "end")
                sb.insert(0, f"{w[key]:g}")
        self.speed.config(state="normal")             # a disabled Scale ignores set()
        self.speed.set(w["speed"])
        self.steer_mode.set(w["steer_mode"])
        f = w.get("fixed") or {}
        if f:
            self.fixed_sb.config(state="normal")      # and so does a disabled Spinbox
            self.fixed_sb.delete(0, "end")
            self.fixed_sb.insert(0, f"{f['steer']:g}")
            self.lever.set(f.get("lever", "both"))
        if "note" in w:
            self.note.delete(0, "end")
            self.note.insert(0, w["note"])
        self.show_gait()
        self.show_steer()

    def plan_go(self):
        p, step = self.plan, self.plan_step()
        if not p or self.plan_busy():
            return
        if step is None:
            self.compare_walks({"name": p["name"], "sig": p["st"]["sig"]})
            return
        if not self.app.ready():
            return
        at = p["st"]["at"]
        if step["do"] == "walk":
            if not self.app.pages[5].standing():
                self.stand()                  # limp, or it fell: up first, then the same button walks
                return
            self.plan_apply(step["walk"])
            self.walk({"name": p["name"], "step": at + 1, "of": len(p["steps"]), "sig": p["st"]["sig"]})
        elif step["do"] == "still":
            if self.still_test(step["seconds"]):
                self.plan_now = {"step": at + 1}
        self.plan_buttons()

    def plan_log(self, step, do, text, ok, **extra):
        self.plan["st"]["log"].append({"step": step, "do": do, "ok": ok, "text": text,
                                       "when": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), **extra})
        self.app.save_state()

    def plan_advance(self):
        st = self.plan["st"]
        st["at"] = min(st["at"] + 1, len(self.plan["steps"]))
        self.app.save_state()
        self.plan_show()
        step = self.plan_step()
        if step and step["do"] == "walk":
            self.plan_apply(step["walk"])     # the page shows the next walk already
        if step is None:                      # once the last walk's recording is closed
            mine = {"name": self.plan["name"], "sig": st["sig"]}
            self.app.after(2500, lambda: self.compare_walks(mine))

    def plan_move(self, d):
        p = self.plan
        if not p or self.plan_busy():
            return
        st = p["st"]
        if d > 0 and st["at"] < len(p["steps"]):
            self.plan_log(st["at"] + 1, "skip", f"Step {st['at'] + 1}: skipped.", False)
        elif d < 0 and st["at"] > 0:
            self.plan_log(st["at"], "back", f"Back to step {st['at']}.", None)
        st["at"] = max(0, min(len(p["steps"]), st["at"] + d))
        self.app.save_state()
        self.plan_show()
        step = self.plan_step()
        if step and step["do"] == "walk":
            self.plan_apply(step["walk"])

    def plan_over(self):
        if not self.plan or self.plan_busy() or not self.app.ask(
                "Start the plan over", "Go back to step 1? The walks done so far stay recorded."):
            return
        self.plan["st"]["at"] = 0
        self.app.save_state()
        self.plan_show()
        step = self.plan_step()
        if step["do"] == "walk":
            self.plan_apply(step["walk"])

    def plan_walk_done(self, w, how, summary):
        """A plan walk ended: a finished one moves the plan on, anything else stays the step to walk again."""
        info, p = w["plan"], self.plan
        if not p or info.get("sig") != p["st"]["sig"]:
            return                            # the plan changed while it walked
        ok = how == "finished"
        said = {"finished": "finished", "fell": "it fell", "lost": "the link dropped"}.get(how, "stopped")
        text = f"Step {info['step']}: {said}" + (f". {summary}" if summary else ".")
        if not ok:
            text += " Put it back and walk it again, or Skip it."
        self.plan_log(info["step"], "walk", text, ok, csv=os.path.basename(w.get("path") or ""), ended=how)
        if ok and p["st"]["at"] == info["step"] - 1:
            self.plan_advance()
        else:
            self.plan_show()

    def plan_still_done(self, result):
        now, self.plan_now = self.plan_now, None
        if not now or not self.plan:
            return
        if result is None:
            self.plan_log(now["step"], "still", f"Step {now['step']}: the still test stopped (the robot moved). "
                                                "Press it again.", False)
            self.plan_show()
            return
        self.plan_log(now["step"], "still", f"Step {now['step']}: gyro {result}.", True)
        if self.plan["st"]["at"] == now["step"] - 1:
            self.plan_advance()
        else:
            self.plan_show()

    def plan_restart_check(self):
        """At the end of every state dump: during a restart step, a new boot id means the board restarted, and
        its @learned (said earlier in the same dump) is what it kept in flash."""
        w = self.plan_wait
        if not w or not self.plan:
            return
        boot = self.app.boot_id
        if w["boot"] is None or boot is None or boot == w["boot"]:
            w["boot"], w["before"] = boot, self.learned_now     # the same run of the board (or first seen)
            return
        before, after = w["before"], self.learned_now
        if after is None:
            text, ok = "The board restarted, but its firmware doesn't say its learned steer.", False
        elif before is None:
            text, ok = (f"The board restarted. Its learned steer now: shuffle {after[0]:+.2f}, rock {after[1]:+.2f} "
                        "(what it was before isn't known: the panel started after the walks)."), True
        elif all(abs(x) < 0.005 for x in before):
            text, ok = ("The board restarted, but no steer had been learned yet (both 0), so this shows nothing: "
                        "walk a shuffle with heading hold before the restart."), False
        elif all(abs(x - y) < 0.01 for x, y in zip(before, after)):
            text, ok = (f"The board restarted and kept its learned steer: shuffle {after[0]:+.2f}, rock "
                        f"{after[1]:+.2f}, the same as before."), True
        else:
            text, ok = (f"The learned steer was LOST in the restart: shuffle {before[0]:+.2f} and rock "
                        f"{before[1]:+.2f} before it, {after[0]:+.2f} and {after[1]:+.2f} after."), False
        self.plan_wait = None
        self.plan_log(w["i"] + 1, "restart", f"Step {w['i'] + 1}: {text}", ok)
        if self.plan["st"]["at"] == w["i"]:
            self.plan_advance()

    # board
    def at(self, tag, a):
        if tag == "learned" and len(a) >= 4:
            # @learned shuffle_integ shuffle_sign rock_integ rock_sign: where the next walk's steer starts
            try:
                sh, rk = float(a[0]) * int(a[1]), float(a[2]) * int(a[3])
            except ValueError:
                return
            self.learned_lbl.config(text=f"Next walk starts steering at: shuffle {sh:+.2f}, rock {rk:+.2f} "
                                         f"(+ right; learned on earlier walks)")
            if sh or rk:
                self.b_forget.pack(side="left", padx=(10, 0))
            else:
                self.b_forget.pack_forget()
            self.learned_now = (sh, rk)
            if self.plan_wait and not self.app.dumping:   # a walk just ended: what the restart has to keep
                self.plan_wait["before"] = (sh, rk)
            return
        if tag == "stateend":
            self.plan_restart_check()
            return
        if tag == "fixed" and a:
            # @fixed <steer> <lever> | @fixed off: a fixed steer set on the board (the next Walk sets it from here)
            self.fixed_lbl.config(text="" if a[0] == "off" else
                                  f"The board has a fixed steer set: {a[0]} through {a[1] if len(a) > 1 else 'both'} "
                                  "(a test; no heading hold). Walk sets steering from this page again.")
            return
        if tag == "hello":
            self.stilling = False          # a restarted board has no test running
            self.plan_now = None
        if tag == "still" and a:
            self.still_result(a)
            self.buttons()
            return
        if tag == "step" and self.walking and len(a) >= 7:
            # @step n side lean ankle heading steer sign [stride] [lever]: one step done, where the gyro says it
            # points, and (newer boards) the mean of this step and the last, which is what it steers on, and the
            # lever the steer went through (the rock's hold steers with time since 2026-12-09)
            try:
                n, side, got, ank, head, steer, sign = int(a[0]), a[1], *map(float, a[2:6]), int(a[6])
                stride = float(a[7]) if len(a) > 7 else None
            except ValueError:
                return
            lever = a[8] if len(a) > 8 else None
            self.walking["done"] = n
            self.walking["steps_seen"] = True
            self.walking["heading"] = head
            self.walking.setdefault("step_log", []).append(
                {"n": n, "side": side, "lean": got, "ankle": ank, "heading": head, "steer": steer, "sign": sign,
                 "stride": stride, **({"lever": lever} if lever else {})})
            self.steer_lbl.config(text=f"step {n} {side}: lean {got:4.1f}°  ankle {ank:4.1f}°   heading {head:+5.1f}° "
                                       + (f"(pair {stride:+5.1f}°) " if stride is not None else "")
                                       + f"(+ left)   steer {steer:+.2f}"
                                       + (f" {lever}" if lever and lever != "both" else "")
                                       + ("   reversed" if sign < 0 else ""),
                                  fg=TEXT)
            return
        if not self.walking or not a or a[0] != "walk":
            return
        if tag == "doing":
            text = " ".join(a[1:])
            if text.endswith("foot down") and not self.walking.get("steps_seen"):
                self.walking["done"] += 1      # a board without @step lines
            self.doing.config(text=f"Step {min(self.walking['done'] + 1, self.walking['n'])} of {self.walking['n']}: "
                                   f"{text}", fg=AMBER)
        elif tag == "done":
            how = a[1] if len(a) > 1 else ""
            self.walking["how"] = how
            head = self.walking.get("heading")
            text, hints = "", []
            if walk_report and self.walking.get("step_log"):
                try:   # the two-step heading, not the last step's: that one swings with the side it ended on
                    text, hints = walk_report.summary(self.walking["step_log"], self.walking.get("params"))
                except (ValueError, TypeError, KeyError):
                    pass
            self.doing.config(text=f"Walked {self.walking['done']} of {self.walking['n']} steps"
                                   + {"finished": ".", "lost": ", then the link dropped: the board stops a walk on its "
                                                             "own within 2 s and stands.",
                                      "fell": ", then it fell over: the board let all six go limp."}.get(how, ": stopped.")
                                   + (f" {text}" if text else
                                      f" Last heading {head:+.1f}° from where it started." if head is not None else ""),
                              fg=GREEN if how == "finished" else AMBER)
            self.hint_lbl.config(text="  ".join(hints), fg=AMBER)
            self.stop_rec_at = time.monotonic() + 1.0     # a second more, to catch it settling
            self.walking["ended"] = True
            if self.walking.get("plan"):
                self.plan_walk_done(self.walking, how, text)

    @staticmethod
    def save_steps(path, w):
        """The board's own @step lines go into the recording's .json ("steps"), with how the walk ended: its
        heading per step is the gyro summed on the board, sharper than the 25 a second in the .csv."""
        meta = path[:-4] + ".json"
        try:
            with open(meta, encoding="utf-8") as f:
                d = json.load(f)
            d["steps"] = w.get("step_log", [])
            d["ended"] = w.get("how") or "stopped"
            with open(meta, "w", encoding="utf-8") as f:
                json.dump(d, f, indent=2)
        except (OSError, ValueError):
            pass

    def tick(self):
        if time.monotonic() - self.plan_checked > 1.0:
            self.plan_checked = time.monotonic()
            self.plan_load()
        if self.stop_rec_at and time.monotonic() > self.stop_rec_at:
            self.stop_rec_at = None
            w = self.walking or {}
            path = self.app.stop_recording() or w.get("path")   # a link that dropped already closed it
            self.walking = None
            if path and os.path.exists(path):
                self.app.saved_state["last_walk"] = {"csv": os.path.basename(path), "params": w.get("params")}
                self.app.save_state()
                self.save_steps(path, w)
            self.update_view()
        if self.walking and not self.walking.get("ended") and self.app.recorder is None:
            self.at("done", ["walk", "lost"])             # the link went: its recording ended with it
        if self.walking and not self.walking.get("ended") and self.app.lv and not self.app.lv["busy"] \
                and self.walking.get("seen_busy"):
            self.at("done", ["walk", "stopped"])          # ended without a word: a STOP
        if self.walking and self.app.lv and self.app.lv["busy"]:
            self.walking["seen_busy"] = True

    def live(self, v):
        if self.app.current is not self:
            return
        dial(self.d_pitch, "Pitch", v["pitch"], "back", "forward", w=250, h=160, good=1.0)
        dial(self.d_roll, "Roll", v["roll"], "right", "left", w=250, h=160, good=1.0)
        self.twin.draw(v["angle"], v["on"], v["pitch"], v["roll"],
                       note=f"REC {self.app.recorder['rows']} rows" if self.app.recorder else "")
        self.buttons()

    def buttons(self):
        ready, lv = self.app.ready(), self.app.lv
        busy = bool(lv and lv["busy"])
        enable(self.b_stand, ready and not busy)
        enable(self.b_walk, ready and not busy and self.app.pages[5].standing() and not self.app.bench())
        enable(self.b_halt, ready and busy)
        enable(self.b_still, ready and not busy and not self.walking and not self.stilling)
        have = self.last_csv() is not None
        enable(self.b_compare, have)
        enable(self.b_watch, have)
        enable(self.b_first, os.path.exists(os.path.join(SIM_DIR, "biped.xml")))
        self.plan_buttons()

    def shown(self):
        wifi = self.app.over_wifi()
        ready = self.app.ready()
        self.badge.config(text="Over WiFi: no cable on the robot." if ready and wifi else
                          "Over USB: unplug the cable for true readings (set up WiFi on the Board page first)."
                          if ready else "Not connected.", fg=GREEN if ready and wifi else AMBER)
        w = self.app.saved_state.get("last_walk")
        self.last.config(text=(f"Last walk: {w['csv']}" + (f"  ({self.describe(w['params'])})" if w.get("params") else ""))
                         if w else "No walk recorded yet.", fg=TEXT if w else DIM)
        if not self.app.lv:
            dial(self.d_pitch, "Pitch", 0, "back", "forward", w=250, h=160)
            dial(self.d_roll, "Roll", 0, "right", "left", w=250, h=160)
            self.twin.draw([0] * 6, [False] * 6)
        self.buttons()

    def state(self):
        w = self.app.saved_state.get("last_walk")
        return ("done", "walked") if w else ("todo", "")


def ota_send(ip, port, token, path, say=print):
    """Sends a firmware to a board that said @ota <port> <token>: the header, the image, then the board's
    answer once it has checked the MD5 ("ok: ..." and it restarts). True if the board took it."""
    with open(path, "rb") as f:
        data = f.read()
    with socket.create_connection((ip, port), timeout=10) as s:
        s.sendall(f"biped-ota {token} {len(data)} {hashlib.md5(data).hexdigest()}\n".encode())
        f = s.makefile("rb")
        go = f.readline().decode(errors="replace").strip()
        if go != "go":
            say(go or "the board closed the connection")
            return False
        say(f"sending {len(data) // 1024} KB...")
        step, mark = max(len(data) // 4, 1), 0
        for i in range(0, len(data), 4096):
            s.sendall(data[i:i + 4096])
            if i + 4096 >= mark + step and i + 4096 < len(data):
                mark += step
                say(f"{100 * (i + 4096) // len(data)} %")
        s.settimeout(60)                       # the board checks the whole image before it answers
        answer = f.readline().decode(errors="replace").strip()
    say(answer or "no answer from the board")
    return answer.startswith("ok")


# ---- the window ------------------------------------------------------------------------

class App(tk.Tk):
    def __init__(self, at=None, demo=False, send_after=None):
        super().__init__()
        self.demo = demo
        self.title("Biped Suite" + ("  (demo board)" if demo else ""))
        self.configure(bg=BG)
        self.minsize(1280, 900)
        self.geometry("1400x960" + (f"+{at[0]}+{at[1]}" if at else ""))
        ico = os.path.join(HERE, "biped_suite.ico")
        if os.path.exists(ico):
            try:
                self.iconbitmap(ico)
            except tk.TclError:
                pass
        self.link = Link(demo)
        self.link_state = ("missing", "")
        self.st, self.lv = {}, None
        self.flashing = False
        self.ota = None                  # a flash over WiFi in progress: {"env", "ip", "bin", "armed"}
        self.recorder = None
        self.send_after = send_after
        self.current = None
        self.saved_state = self.load_state()
        self.history, self.hist_at = [], 0
        self.before_centre = None     # {key: angle} the last Centre took away, for Undo centre
        self.board_ms = None          # the board's clock in the last @live: it starts again from 0 when it restarts
        self.boot_id = None           # new at every start of the board (@boot), the surer sign of a restart
        self.unsaved = None           # [(dir, trim, gain, ok)] x 6 while the board has changes not saved yet
        self.dumping = False          # between @hello and @stateend
        self.was_connected = False    # a reconnect, not the first connection: say whether the board kept running
        self.reveal = False           # the board's address and WiFi name: hidden at every start (streaming)
        self.wifi_names = set()       # WiFi names seen, to hide wherever they show
        self.log_items = collections.deque(maxlen=400)   # (text, tag): the log redrawn when the eye changes
        self.conn_text = ("Looking for the board...", AMBER)
        self.link.mode = self.saved_state.get("connect", "auto")
        self.link.wifi_ip = self.saved_state.get("wifi_ip")
        self.link.usb_port = self.saved_state.get("usb_port")
        self.link.not_robot = set(self.saved_state.get("not_robot", []))
        self.build()
        self.protocol("WM_DELETE_WINDOW", self.close)
        self.bind("<Escape>", lambda e: self.stop())
        self.bind("<space>", lambda e: None if isinstance(e.widget, (tk.Entry, tk.Spinbox, tk.Text, tk.Listbox)) else self.stop())
        self.link.start()
        self.show(0)
        self.after(30, self.tick)

    ask = staticmethod(lambda title, text: messagebox.askyesno(title, text, icon="warning", default="no"))

    @staticmethod
    def leg_name(key):
        return "left" if key[0] == "l" else "right"

    def load_state(self):
        try:
            with open(STATE_FILE, encoding="utf-8") as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def save_state(self):
        with open(STATE_FILE, "w", encoding="utf-8") as f:
            json.dump(self.saved_state, f, indent=2)

    # -- layout
    def build(self):
        top = tk.Frame(self, bg=BG, padx=18, pady=10)
        top.pack(fill="x")
        self.b_stop = button(top, "STOP   all limp   (Esc)", self.stop, bg=RED, hi=RED_HI, fg="white", size=13, bold=True,
                             padx=22, pady=10)
        self.b_stop.pack(side="right")
        label(top, "Biped Suite", size=19, bold=True).pack(anchor="w")
        row = tk.Frame(top, bg=BG)
        row.pack(anchor="w", fill="x")
        self.conn = label(row, "Looking for the board...", fg=AMBER)
        self.conn.pack(side="left")
        self.eye = Eye(row, self.toggle_reveal)
        self.eye.pack(side="left", padx=(10, 0))
        self.eye.draw(self.reveal)
        self.livebox = label(row, "", fg=DIM, font=(MONO, 10))
        self.livebox.pack(side="left", padx=24)

        mid = tk.Frame(self, bg=BG)
        mid.pack(fill="both", expand=True)
        side = tk.Frame(mid, bg=BG, padx=14)
        side.pack(side="left", fill="y")
        self.body = tk.Frame(mid, bg=BG, padx=8)
        self.body.pack(side="left", fill="both", expand=True)

        self.pages = [BoardPage(self), LegsPage(self), GyroPage(self), AccelPage(self), MountPage(self), StandPage(self),
                      PosePage(self), ExportPage(self), WalkPage(self)]
        groups = {0: "SETUP", 1: "SERVOS", 2: "IMU", 5: "ROBOT", 8: "WALK"}
        self.navs = []
        for i, p in enumerate(self.pages):
            if i in groups:
                label(side, groups[i], fg=DIM, size=8, bold=True).pack(anchor="w", pady=(6 if i else 0, 2))
            b = tk.Frame(side, bg=CARD, padx=10, pady=6, cursor="hand2", highlightthickness=1, highlightbackground=EDGE)
            b.pack(fill="x", pady=(0, 6))
            top_row = tk.Frame(b, bg=CARD)
            top_row.pack(fill="x")
            dot_ = label(top_row, "●", fg=DIM, size=10, bg=CARD)
            dot_.pack(side="left")
            name = label(top_row, f" {i + 1}  {p.name}", size=11, bold=True, bg=CARD, width=12)
            name.pack(side="left")
            sub = label(b, "", fg=DIM, size=8, bg=CARD)
            sub.pack(anchor="w", padx=(18, 0))
            for w in (b, top_row, dot_, name, sub):
                w.bind("<Button-1>", lambda e, i=i: self.show(i))
            self.navs.append((b, dot_, name, sub))

        bottom = tk.Frame(self, bg=BG, padx=18, pady=6)
        bottom.pack(fill="x", side="bottom")
        self.log = tk.Text(bottom, height=4, bg="#0e1116", fg="#b9c4d4", relief="flat", font=(MONO, 9), highlightthickness=0,
                           padx=8, pady=4, state="disabled", wrap="none")
        self.log.pack(fill="x")
        for tag, col in (("you", BLUE), ("bad", "#ff8a8d"), ("note", AMBER)):
            self.log.tag_config(tag, foreground=col)
        entry_row = tk.Frame(bottom, bg=BG)
        entry_row.pack(fill="x", pady=(4, 0))
        label(entry_row, "Command", fg=DIM, size=9).pack(side="left", padx=(0, 8))
        self.entry = tk.Entry(entry_row, bg=CARD, fg=TEXT, insertbackground=TEXT, relief="flat", font=(MONO, 10),
                              highlightthickness=1, highlightbackground=EDGE, highlightcolor=BLUE)
        self.entry.pack(side="left", fill="x", expand=True, ipady=3)
        self.entry.bind("<Return>", lambda e: self.typed())
        self.entry.bind("<Up>", lambda e: self.recall(-1))
        self.entry.bind("<Down>", lambda e: self.recall(1))
        label(entry_row, "help lists them", fg=DIM, size=9).pack(side="left", padx=8)

    def show(self, i):
        i = max(0, min(len(self.pages) - 1, i))
        self.index = i
        if self.current is not None:
            self.current.pack_forget()
        self.current = self.pages[i]
        self.current.pack(fill="both", expand=True)
        self.current.shown()
        self.refresh_nav()

    def refresh_nav(self):
        if not getattr(self, "navs", None):
            return
        for p, (b, dot_, name, sub) in zip(self.pages, self.navs):
            kind, words = p.state()
            dot_.config(fg={"done": GREEN, "warn": AMBER}.get(kind, DIM))
            sub.config(text=words)
            b.config(highlightbackground=BLUE if p is self.current else EDGE)

    # -- the board
    def ready(self):
        return self.link_state[0] == "ready"

    def bench(self):
        return bool(self.st.get("servo", {}).get("bench"))

    def send(self, cmd, quiet=False):
        if self.ready():
            self.link.send(cmd)
            if not quiet:
                self.say("> " + cmd, "you")

    def act(self, cmd):
        """A command that changes what the servos are doing: forget any half-finished drag."""
        for c in self.pages[1].cards.values():
            c.cmd = c.pending = None
        self.pages[6].pending = {}
        p = cmd.split()
        if p and p[0] == "c" and self.ready() and self.lv:
            g = p[1] if len(p) > 1 else "all"
            keys = KEYS if g == "all" else [k for k in KEYS if k[0] == g] if g in ("l", "r") else [g]
            back = {k: round(self.lv["target"][i], 1) for i, k in enumerate(KEYS)
                    if k in keys and self.lv["on"][i] and abs(self.lv["target"][i]) >= 0.3}
            if back:
                self.before_centre = back
                self.say("Centring takes away " + ", ".join(f"{k} {a:+.1f}°" for k, a in back.items())
                         + ". Undo centre on the Legs page puts them back; Set as centre would have kept them.", "note")
                if self.current:
                    self.current.update_view()
        self.send(cmd)

    def stop(self, quiet=False):
        for c in self.pages[1].cards.values():
            c.cmd = c.pending = None
            c.slider.dragging = False
        self.pages[6].pending = {}
        self.link.stop_now()
        if not quiet:
            self.say("> x   (all limp)", "you")

    def typed(self):
        cmd = self.entry.get().strip()
        self.entry.delete(0, "end")
        if not cmd:
            return
        self.history.append(cmd)
        self.hist_at = len(self.history)
        if cmd == "x":
            self.stop()
        elif cmd.startswith("wifi set"):
            self.history.pop()            # never keep a password in the history
            self.wifi_setup()
        elif not self.ready():
            self.say("The board isn't connected, so that was not sent.", "bad")
        elif cmd.split()[0] == "bench" and cmd.split()[1:] == ["on"] and not self.bench():
            self.pages[1].toggle_bench()
        elif not cmd.isascii() or len(cmd) > 150:
            self.say("That isn't a command the board knows.", "bad")
        else:
            self.act(cmd)

    def recall(self, d):
        if self.history:
            self.hist_at = min(max(self.hist_at + d, 0), len(self.history))
            self.entry.delete(0, "end")
            if self.hist_at < len(self.history):
                self.entry.insert(0, self.history[self.hist_at])
        return "break"

    def say(self, text, tag=None):
        self.log_items.append((text, tag))
        self.log.config(state="normal")
        self.log.insert("end", self.priv(text) + "\n", tag or ())
        if int(self.log.index("end-1c").split(".")[0]) > 400:
            self.log.delete("1.0", "100.0")
        self.log.see("end")
        self.log.config(state="disabled")

    # -- streaming: the address and the WiFi name stay hidden until the eye shows them
    def priv(self, text):
        if self.reveal or not text:
            return text
        text = IP_RE.sub(IP_MASK, text)
        for name in self.wifi_names:
            text = text.replace(f'"{name}"', NAME_MASK)
        if text.startswith("wifi:"):                       # the board's WiFi lines quote only the network's name
            text = re.sub(r'"[^"]*"', NAME_MASK, text)
        return text

    def toggle_reveal(self):
        self.reveal = not self.reveal
        self.eye.draw(self.reveal)
        for eye, entry in getattr(self, "dialog_eyes", []):
            if eye.winfo_exists():
                eye.draw(self.reveal)
                entry.config(show="" if self.reveal else "•")
        self.conn.config(text=self.priv(self.conn_text[0]), fg=self.conn_text[1])
        self.log.config(state="normal")                   # the whole log again, so older lines follow too
        self.log.delete("1.0", "end")
        for text, tag in self.log_items:
            self.log.insert("end", self.priv(text) + "\n", tag or ())
        self.log.see("end")
        self.log.config(state="disabled")            # the Board page's rows follow on its next tick

    # -- WiFi
    def over_wifi(self):
        return self.link_state[1].startswith("WiFi")

    def set_connect(self, mode):
        self.saved_state["connect"] = mode
        self.save_state()
        self.link.mode = mode
        if self.ready() and (mode == "usb" and self.over_wifi() or mode == "wifi" and not self.over_wifi()):
            self.say(f"Changing the link to {dict(CONNECT_MODES)[mode]}: the servos keep what they're doing.", "note")
            self.link.switch.set()
        if self.current:
            self.current.update_view()

    def remember_wifi(self, ip):
        if ip and ip != self.saved_state.get("wifi_ip"):
            self.saved_state["wifi_ip"] = ip
            self.save_state()
        if ip:
            self.link.wifi_ip = ip

    def wifi_setup(self):
        """Asks for the network's name and password and sends them to the board over USB. The panel never
        shows, logs or keeps the password: it goes from the box to the board's flash."""
        if not self.ready() or self.over_wifi():
            self.say("Setting up WiFi needs the board on USB: plug it in first.", "bad")
            return
        w = self.st.get("wifi") or {}
        win = tk.Toplevel(self, bg=BG, padx=18, pady=14)
        win.title("Set up WiFi")
        win.transient(self)
        win.resizable(False, False)
        label(win, "The robot joins your WiFi, so the panel can reach it with the USB cable off.", wraplength=420
              ).pack(anchor="w")
        label(win, "2.4 GHz only (the ESP32-S3 has no 5 GHz). The password goes straight to the board's flash; "
                   "the panel doesn't show, log or keep it.", fg=DIM, size=9, wraplength=420).pack(anchor="w", pady=(4, 10))
        entries = []
        for text, show, value in (("Network name", "" if self.reveal else "•", w.get("ssid", "")), ("Password", "•", "")):
            label(win, text, fg=DIM, size=9).pack(anchor="w")
            row = tk.Frame(win, bg=BG)
            row.pack(anchor="w", fill="x", pady=(0, 8))
            e = tk.Entry(row, show=show, width=40, bg=CARD, fg=TEXT, insertbackground=TEXT, relief="flat", font=(FONT, 11),
                         highlightthickness=1, highlightbackground=EDGE, highlightcolor=BLUE)
            e.insert(0, value)
            e.pack(side="left", ipady=3)
            if not entries:                               # the name: shown or hidden with the panel's eye
                eye = Eye(row, self.toggle_reveal)
                eye.pack(side="left", padx=(8, 0))
                eye.draw(self.reveal)
                self.dialog_eyes = [(eye, e)]
            entries.append(e)
        msg = label(win, "", fg=RED, size=9)
        msg.pack(anchor="w")

        def join():
            name, pw = entries[0].get(), entries[1].get()
            nb, pb = name.encode("utf-8"), pw.encode("utf-8")
            if not 1 <= len(nb) <= 32:
                msg.config(text="The network name has to be 1 to 32 characters.")
                return
            if pb and not 8 <= len(pb) <= 63:
                msg.config(text="A WiFi password is 8 to 63 characters (or empty for an open network).")
                return
            entries[1].delete(0, "end")
            self.wifi_names.add(name)
            self.link.send(f"wifi set {nb.hex()} {pb.hex() or '-'}")   # not through say(): no log
            self.say(f'Sent the network "{name}" to the board. It joins in a few seconds; the Board page shows '
                     f'its address when it has one.', "note")
            win.destroy()

        row = tk.Frame(win, bg=BG)
        row.pack(anchor="e", pady=(6, 0))
        button(row, "Cancel", win.destroy).pack(side="right")
        button(row, "Join", join, bg=GO, hi=GO_HI, bold=True).pack(side="right", padx=8)
        win.bind("<Return>", lambda e: join())
        win.bind("<Escape>", lambda e: win.destroy())
        win.update_idletasks()
        win.geometry(f"+{self.winfo_rootx() + 300}+{self.winfo_rooty() + 200}")   # over the panel, on its screen
        (entries[1] if entries[0].get() else entries[0]).focus_set()
        win.grab_set()

    def wifi_forget(self):
        if self.ask("Forget the WiFi network", "Make the board forget the WiFi network and turn its WiFi off?\n\n"
                                               "It only works on USB then, until you set up WiFi again."):
            self.send("wifi forget")
            self.saved_state.pop("wifi_ip", None)
            self.save_state()
            self.link.wifi_ip = None

    # -- which USB port is the robot
    def set_usb_port(self, dev):
        """Name the robot's USB port (None: back to finding the ESP32-S3 on its own)."""
        self.link.usb_port = dev
        self.link.not_robot.discard(dev)
        if dev:
            self.saved_state["usb_port"] = dev
        else:
            self.saved_state.pop("usb_port", None)
        self.saved_state["not_robot"] = sorted(self.link.not_robot)
        self.save_state()
        self.link.unknown_seen = ()
        self.link.switch.set()           # let go of the port in use and look again
        self.say(f"The robot is on {dev} from now on." if dev else
                 "No port named: the panel finds the ESP32-S3 on its own, and asks about any other board.", "note")

    def choose_port(self):
        printer = not_robot_ports()
        win = tk.Toplevel(self, bg=BG, padx=18, pady=14)
        win.title("The robot's USB port")
        win.transient(self)
        win.resizable(False, False)
        label(win, "Which USB port is the robot?", size=12, bold=True).pack(anchor="w")
        label(win, "The ESP32-S3 is found on its own. A board that talks through a USB serial chip (the ESP32-WROVER) "
                   "has to be named, because the 3D printer has the same chip. The printer's port (the one Cura "
                   f"found it on{': ' + ', '.join(sorted(printer)) if printer else ''}) is never listed or opened.", fg=DIM, size=10, wraplength=520).pack(anchor="w", pady=(2, 8))
        ports = [p for p in list_ports.comports() if port_kind(p) and p.device not in printer]
        lb = tk.Listbox(win, bg=CARD, fg=TEXT, selectbackground=GO, highlightthickness=0, bd=0, font=(MONO, 10),
                        width=64, height=max(3, min(8, len(ports))), activestyle="none")
        lb.pack(fill="x")
        for p in ports:
            tags = ["the robot" if p.device == self.link.usb_port else "",
                    "said not the robot" if p.device in self.link.not_robot else "",
                    "ESP32-S3's own USB" if port_kind(p) == "s3" else ""]
            lb.insert("end", f"{p.device:<7} {p.description}" + "".join(f"   ({t})" for t in tags if t))
        if not ports:
            lb.insert("end", "No board plugged in (the 3D printer's port doesn't count).")
        msg = label(win, "", fg=AMBER, size=10)
        msg.pack(anchor="w", pady=(6, 0))

        def use():
            sel = lb.curselection()
            if not ports or not sel:
                msg.config(text="Pick a port in the list first.")
                return
            self.set_usb_port(ports[sel[0]].device)
            win.destroy()

        def auto():
            self.set_usb_port(None)
            win.destroy()

        row = tk.Frame(win, bg=BG)
        row.pack(fill="x", pady=(8, 0))
        button(row, "Cancel", win.destroy).pack(side="right")
        button(row, "This one is the robot", use, bg=GO, hi=GO_HI, bold=True).pack(side="right", padx=8)
        button(row, "None: find the ESP32-S3 on its own", auto).pack(side="left")
        win.bind("<Escape>", lambda e: win.destroy())
        win.update_idletasks()
        win.geometry(f"+{self.winfo_rootx() + 300}+{self.winfo_rooty() + 200}")   # over the panel, on its screen
        win.grab_set()

    def flash(self):
        if self.flashing:
            return
        if self.over_wifi():
            self.flash_wifi()
            return
        port, kind = self.link_state[1], self.link.kind
        if kind not in FW_ENVS or not port or port in not_robot_ports():
            self.say("No robot port to flash: plug the board in (an ESP32-WROVER's port has to be named first: "
                     "Board page, USB port...).", "bad")
            return
        what = "the ESP32-S3" if kind == "s3" else "the ESP32-WROVER (its own build: firmware env wrover)"
        if not self.ask("Flash the suite firmware", f"Flash the Biped Suite firmware for {what} onto the board on "
                                                   f"{port}?\n\nAny servo that is powered goes limp and the board "
                                                   "restarts. Calibrations saved on the board (IMU, servos) are kept."):
            return
        self.flash_to = (FW_ENVS[kind], port)
        self.flashing = True
        self.unsaved = self.board_ms = self.boot_id = self.before_centre = None
        self.was_connected = False
        self.say("flashing the suite firmware: closing the port first...", "note")
        self.link.pause.set()
        threading.Thread(target=self._flash, daemon=True).start()

    # -- flashing over WiFi (firmware/src/wifi_link.h): build, "ota arm", send it to the port and token
    # the board answers with (@ota), and the board checks it and restarts into it
    def flash_wifi(self):
        env = BOARD_ENVS.get(self.st.get("board"))
        if not env or not self.ready():
            self.say("Can't tell which board this is yet: wait until it's connected, or flash over USB.", "bad")
            return
        if not self.ask("Flash over WiFi", "Build the Biped Suite firmware and send it to the board over WiFi?\n\n"
                                           "All six servos go limp first, so hold the robot or lay it down. The board "
                                           "checks the whole image before it restarts into it; if anything goes wrong "
                                           "it keeps the firmware it has. Calibrations saved on the board are kept."):
            return
        self.flashing = True
        self.ota = {"env": env, "ip": self.link_state[1].split()[-1], "bin": None, "armed": False}
        self.say("flashing over WiFi: building the firmware first...", "note")
        threading.Thread(target=self._ota_build, args=(env,), daemon=True).start()

    def _ota_build(self, env):
        try:
            p = subprocess.run([PIO, "run", "-e", env, "-d", FW_DIR], capture_output=True, text=True, timeout=900,
                               creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            ok, tail = p.returncode == 0, (p.stdout + p.stderr).strip().splitlines()[-5:]
        except (OSError, subprocess.TimeoutExpired) as e:
            ok, tail = False, [str(e)]
        path = os.path.join(FW_DIR, ".pio", "build", env, "firmware.bin")
        if not ok or not os.path.exists(path):
            for line in tail:
                self.link.events.put(("line", "pio: " + line))
            self.link.events.put(("flashed", False))
            return
        self.link.events.put(("ota_built", path))

    def ota_built(self, path):
        if not self.ota or not self.ready():
            self.link.events.put(("flashed", False))
            return
        self.ota["bin"] = path
        self.say(f"built ({os.path.getsize(path) // 1024} KB): asking the board to open the door...", "note")
        self.send("ota arm")
        self.after(8000, self.ota_no_answer)

    def ota_no_answer(self):
        if self.ota and self.ota["bin"] and not self.ota["armed"]:
            self.say("The board didn't open the door for the firmware (the log says why: a walk running, or WiFi "
                     "down). Nothing was flashed.", "bad")
            self.link.events.put(("flashed", False))

    def ota_go(self, a):
        """@ota <port> <token> <env>: the board is limp and lets one firmware in."""
        if not self.ota or not self.ota["bin"] or self.ota["armed"] or len(a) < 3:
            return
        self.ota["armed"] = True
        if a[2] != self.ota["env"]:
            self.say(f"The board runs the {a[2]} build, not {self.ota['env']}: nothing sent. Flash it over USB.", "bad")
            self.link.events.put(("flashed", False))
            return
        self.unsaved = self.board_ms = self.boot_id = self.before_centre = None   # it restarts: not a crash
        self.was_connected = False
        threading.Thread(target=self._ota_push, args=(self.ota["ip"], int(a[0]), a[1], self.ota["bin"]),
                         daemon=True).start()

    def _ota_push(self, ip, port, token, path):
        ev = self.link.events
        ok = False
        try:
            ok = ota_send(ip, port, token, path, lambda text: ev.put(("line", "ota: " + text)))
        except (OSError, ValueError) as e:
            ev.put(("line", f"ota: failed ({e}); the board keeps the firmware it has"))
        ev.put(("flashed", ok))

    def _flash(self):
        time.sleep(1.0)
        try:
            env, port = self.flash_to
            p = subprocess.Popen([PIO, "run", "-e", env, "-t", "upload", "--upload-port", port, "-d", FW_DIR],
                                 stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, text=True, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            for line in p.stdout:
                line = line.rstrip()
                if line and not line.startswith(("Writing at", "Compiling", "Archiving", "Indexing")):
                    self.link.events.put(("line", "pio: " + line))
            ok = p.wait() == 0
        except OSError as e:
            ok = False
            self.link.events.put(("line", f"pio: could not start ({e})"))
        self.link.events.put(("flashed", ok))

    # -- recording
    def start_recording(self, extra=None):
        os.makedirs(REC_DIR, exist_ok=True)
        name = datetime.datetime.now().strftime("rec_%Y%m%d_%H%M%S.csv")
        path = os.path.join(REC_DIR, name)
        f = open(path, "w", newline="", encoding="utf-8")
        w = csv.writer(f)
        w.writerow(["host_s", "board_ms", "busy", *[f"{k}_deg" for k in KEYS], *[f"{k}_target" for k in KEYS],
                    "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "pitch_deg", "roll_deg"])
        with open(path[:-4] + ".json", "w", encoding="utf-8") as jf:
            json.dump({"started": name[4:19], "note": "accel and gyro are in board axes, calibrated; pitch/roll from the "
                                                     "board's fusion; joint columns are the firmware's angles",
                       "link": "wifi" if self.over_wifi() else "usb",
                       "calibration": self.pages[7].data(), **(extra or {})}, jf, indent=2)
        self.recorder = {"file": f, "csv": w, "path": path, "rows": 0, "t0": time.monotonic()}
        self.say(f"recording to {path}", "note")
        return path

    def stop_recording(self):
        r, self.recorder = self.recorder, None
        if r:
            r["file"].close()
            self.saved_state["last_recording"] = os.path.basename(r["path"])
            self.save_state()
            self.say(f"recorded {r['rows']} rows to {r['path']}", "note")
            return r["path"]
        return None

    def record(self, v):
        r = self.recorder
        if r:
            r["csv"].writerow([f"{time.monotonic() - r['t0']:.3f}", v["ms"], int(v["busy"]),
                               *[f"{a:.2f}" for a in v["angle"]], *[f"{t:.2f}" for t in v["target"]],
                               *[f"{x:.4f}" for x in v["acc"]], *[f"{x:.2f}" for x in v["gyro"]],
                               f"{v['pitch']:.2f}", f"{v['roll']:.2f}"])
            r["rows"] += 1

    # -- the loop
    def tick(self):
        try:
            while True:
                ev = self.link.events.get_nowait()
                if ev[0] == "link":
                    self.on_link(ev[1], ev[2])
                elif ev[0] == "line":
                    self.on_line(ev[1])
                elif ev[0] == "at":
                    self.on_at(ev[1], ev[2])
                elif ev[0] == "note":
                    self.pages[7].note.config(text=ev[2], fg=GREEN if ev[1] else RED)
                elif ev[0] == "walknote":
                    self.pages[8].sim_result(ev[1], ev[2])
                elif ev[0] == "walkreport":
                    self.pages[8].show_report(ev[1], ev[2])
                elif ev[0] == "pick_port":   # a note, never a question: the robot is an S3, found on its own
                    self.say(", ".join(d for d, _ in ev[1]) + " (a USB serial chip) is plugged in. The panel leaves it "
                             "alone; if a board on one ever is the robot, name it with USB port... on the Board page.",
                             "note")
                elif ev[0] == "found":
                    self.remember_wifi(ev[1])
                    self.say(f"Found the board on WiFi at {ev[1]}.", "note")
                elif ev[0] == "ota_built":
                    self.ota_built(ev[1])
                elif ev[0] == "flashed":
                    self.flashing = False
                    self.ota = None
                    self.say("flashed: the board is restarting" if ev[1] else "FLASHING FAILED (see above)",
                             "note" if ev[1] else "bad")
                    self.pages[0].flash_note.config(text="" if ev[1] else "Flashing failed: see the log below.")
                    self.link.pause.clear()
        except queue.Empty:
            pass
        for p in self.pages:
            p.tick()
        if getattr(self, "_nav_at", 0) + 0.5 < time.monotonic():
            self._nav_at = time.monotonic()
            self.refresh_nav()
        self.after(30, self.tick)

    def on_line(self, line):
        bad = line.startswith(("WARNING", "unknown", "usage", "line too long", "SAVE FAILED")) or "NO PULSES" in line
        note = line.startswith(("BENCH", "imu:", "gyro cal")) or "held to" in line or "stopping at" in line
        self.say(line, "bad" if bad else "note" if note else None)

    def on_link(self, state, port):
        was = self.link_state[0]
        self.link_state = (state, port)
        text, col = {"missing": ({"usb": "Board not found on USB: plug it in",
                                  "wifi": "Board not found on WiFi: is it on, and set up (Board page)?"}.get(
                                      self.link.mode, "Board not found: plug it in, or set up its WiFi (Board page)"),
                                 AMBER),
                     "busy": (f"{port} is in use by another program (Cura looking for printers, or a serial "
                              "monitor?)", RED),
                     "connecting": (f"Connecting on {port}...", AMBER),
                     "ready": (f"Connected on {port}", GREEN),
                     "wrong": ("The board has different firmware: flash the suite firmware (Board page)", RED),
                     "silent": ("The board stopped answering", RED),
                     "paused": ("Port closed for flashing", AMBER),
                     "switching": ("Changing the link...", AMBER)}.get(state, (state, DIM))
        self.conn_text = (text, col)
        self.conn.config(text=self.priv(text), fg=col)
        if was == "ready" and state != "ready":
            if state != "switching":       # a change asked for already said so
                self.say("Lost the link to the board. If it lost power or restarted, the servos are limp."
                         + {"usb": "", "wifi": " Looking for it on WiFi..."}.get(self.link.mode,
                                                                                  " Looking on USB and WiFi..."), "bad")
            self.lv = None
            self.before_centre = None
            self.stop_recording()
        if state == "ready" and was != "ready":
            if not self.was_connected:     # a reconnect: the state dump says whether the board kept running
                self.say("Connected. Nothing moves until you press something.")
            if self.send_after:
                for c in self.send_after:
                    self.link.send(c)
                self.send_after = None
        if self.current:
            self.current.update_view()
        self.refresh_nav()

    def on_at(self, tag, a):
        try:
            if tag == "live":
                n = [float(x) for x in a]
                on_bits = int(n[2])
                v = {"ms": int(n[0]), "busy": n[1] != 0, "on": [bool(on_bits & (1 << i)) for i in range(6)],
                     "angle": n[3:9], "target": n[9:15], "raw": n[15:18], "acc": n[18:21], "gyro": n[21:24],
                     "pitch": n[24], "roll": n[25], "imu_ok": n[26] != 0}
                v["turn"], v["g"] = norm(v["gyro"]), norm(v["acc"])
                self.lv = v
                self.board_ms = v["ms"]
                self.livebox.config(text=f"pitch {v['pitch']:+5.1f}°   roll {v['roll']:+5.1f}°   |a| {v['g']:.2f} g   "
                                         f"turning {v['turn']:5.1f}°/s" if v["imu_ok"] else "MPU not found")
                self.record(v)
                for p in self.pages:
                    p.live(v)
                return
            if tag == "joint":
                i = int(a[0])
                js = self.st.setdefault("joints", [None] * 6)
                js[i] = {"name": a[1], "pin": int(a[2]), "dir": int(a[3]), "trim": int(a[4]), "gain": float(a[5]),
                         "lo": float(a[6]), "hi": float(a[7]), "cur_lo": float(a[8]), "cur_hi": float(a[9]),
                         "ok": a[10] == "1", "want": a[11] == "1", "on": a[12] == "1"}
                if any(j is None for j in js):
                    return
            elif tag == "servo":
                self.st["servo"] = {"bench": a[0] == "1", "speed": float(a[1]), "dirty": a[2] == "1", "stored": a[3] == "1"}
                if not self.dumping:
                    self.note_unsaved()
            elif tag == "ota":
                self.ota_go(a)
            elif tag == "hello":
                self.dumping = True
                self.st["board"] = a[2] if len(a) > 2 else "esp32-s3"   # firmware before 2026-12-07: S3 only
            elif tag == "stateend":
                self.dumping = False
                self.after_dump()
            elif tag == "wires":
                self.st["wires"] = [a[0] == "1", a[1] == "1"]
                self.st["wire_pins"] = [int(a[2]), int(a[3])] if len(a) > 3 else [8, 9]   # older firmware: the S3's
            elif tag == "chip":
                self.st["chip"] = {"addr": int(a[0], 16), "id": int(a[1], 16), "set": a[2] == "1"}
            elif tag == "gyro":
                b = [float(x) for x in a[1:4]]
                self.st["gyro"] = {"done": a[0] == "1", "b": b, "noise": float(a[4]), "saved": a[5] == "1",
                                   "store": [float(x) for x in a[6:9]], "from": int(a[9]) if len(a) > 9 else 0}
            elif tag == "accel":
                self.st["accel"] = {"on": a[0] == "1", "off": [float(x) for x in a[1:4]],
                                    "scale": [float(x) for x in a[4:7]], "from": int(a[7]) if len(a) > 7 else 2}
            elif tag == "mount" and a[0] in ("0", "1"):
                v = [float(x) for x in a[1:10]]
                self.st["mount"] = {"on": a[0] == "1", "m": [v[0:3], v[3:6], v[6:9]], "from": int(a[10]) if len(a) > 10 else 2}
            elif tag == "boot":
                self.st["boot"] = {"brownout": a[0] == "1", "up": int(a[1]), "id": a[2] if len(a) > 2 else None}
            elif tag == "wifi":
                ssid = "" if a[4] == "-" else bytes.fromhex(a[4]).decode("utf-8", "replace")
                if ssid:
                    self.wifi_names.add(ssid)
                self.st["wifi"] = {"state": a[0], "ip": None if a[1] == "-" else a[1], "rssi": int(a[2]),
                                   "client": a[3] == "1", "ssid": ssid}
                if a[0] == "up":
                    self.remember_wifi(self.st["wifi"]["ip"])
            elif tag == "cal" and a and a[0] == "ok":
                g = self.st.setdefault("gyro", {"saved": False, "store": [0.0, 0.0, 0.0], "from": 3})
                g.update(done=True, b=[float(x) for x in a[1:4]], noise=float(a[4]))
            elif tag == "calsave" and a and a[0] == "ok" and "gyro" in self.st:
                self.st["gyro"]["saved"] = True
                self.st["gyro"]["store"] = list(self.st["gyro"]["b"])
            for p in self.pages:
                p.at(tag, a)
            if tag in ("stateend", "servo", "mount", "calsave", "saved", "wifi") and self.current:
                self.current.update_view()
        except (ValueError, IndexError):
            self.say("(could not read: @" + tag + " " + " ".join(a) + ")", "bad")

    def note_unsaved(self):
        js, sv = self.st.get("joints"), self.st.get("servo")
        if js and sv and all(js):
            self.unsaved = [(j["dir"], j["trim"], j["gain"], j["ok"]) for j in js] if sv["dirty"] else None

    def after_dump(self):
        """A full state from the board (it says one after every "ui on"). If its boot id changed (older firmware:
        if its clock went back) it restarted, a brownout most likely, and anything not saved is gone from it:
        send those changes again."""
        boot = self.st.get("boot")
        restarted = False
        if boot:
            if boot["id"] is not None and self.boot_id is not None:
                restarted = boot["id"] != self.boot_id
            else:
                restarted = self.board_ms is not None and boot["up"] < self.board_ms
            self.boot_id, self.board_ms = boot["id"], boot["up"]
        js = self.st.get("joints")
        again, self.was_connected = self.was_connected, True
        if again and boot and not restarted:
            self.say(f"Back on {self.link_state[1]}: the same run of the board, no restart, so the servos kept what "
                     f"they were doing.", "note")
        if not restarted or not self.unsaved or not js or not all(js):
            self.note_unsaved()
            if restarted:
                self.say("The board restarted" + (" (a brownout: the servos pulled its supply down)" if boot["brownout"]
                         else "") + ". Every servo is limp.", "bad")
            return
        cmds = []
        for k, j, (d, trim, gain, ok) in zip(KEYS, js, self.unsaved):
            if j["dir"] != d:
                cmds.append(f"flip {k}")          # flip also takes its confirmation away
            if j["trim"] != trim:
                cmds.append(f"trim {k} {trim}")
            if abs(j["gain"] - gain) > 0.004:
                cmds.append(f"gain {k} {gain:g}")
            if (j["ok"] and j["dir"] == d) != ok:
                cmds.append(f"{'ok' if ok else 'unok'} {k}")
        self.say("The board restarted" + (" (a brownout: the servos pulled its supply down)" if boot["brownout"] else "")
                 + ", so every servo is limp and the changes that weren't saved were gone from it. Put back: "
                 + ", ".join(cmds) + ". Save to board to keep them.", "bad")
        for c in cmds:                            # every servo is limp after a restart: none of these moves one
            self.link.send(c)
        self.pages[1].doing.config(text="The board restarted and lost the changes that weren't saved: the panel "
                                        "put them back. Save to board to keep them.", fg=AMBER)

    def close(self):
        self.stop_recording()
        self.link.quit.set()              # the link sends x and ui off before it lets go of the port
        self.after(300, self.destroy)

    def grab_window(self):
        """The window's own pixels (PrintWindow), whatever is on top of it on the screen."""
        from PIL import Image
        u, g = ctypes.windll.user32, ctypes.windll.gdi32
        hwnd = int(self.wm_frame(), 16)
        r = ctypes.wintypes.RECT()
        u.GetWindowRect(hwnd, ctypes.byref(r))
        w, h = r.right - r.left, r.bottom - r.top
        wdc = u.GetWindowDC(hwnd)
        dc = g.CreateCompatibleDC(wdc)
        bmp = g.CreateCompatibleBitmap(wdc, w, h)
        g.SelectObject(dc, bmp)
        u.PrintWindow(hwnd, dc, 2)                 # PW_RENDERFULLCONTENT
        buf = ctypes.create_string_buffer(w * h * 4)
        hdr = (ctypes.c_uint32 * 10)(40, w, (-h) & 0xFFFFFFFF, 1 | (32 << 16), 0, 0, 0, 0, 0, 0)
        g.GetDIBits(dc, bmp, 0, h, buf, hdr, 0)
        g.DeleteObject(bmp)
        g.DeleteDC(dc)
        u.ReleaseDC(hwnd, wdc)
        return Image.frombuffer("RGB", (w, h), buf, "raw", "BGRX", 0, 1)

    def snapshots(self, folder, pages, cmds_by_page=None):
        """Testing: a picture of each page, then quit."""
        import ctypes.wintypes  # noqa: F401  (for grab_window)
        os.makedirs(folder, exist_ok=True)
        cmds_by_page = cmds_by_page or {}

        def one(k):
            if k == len(pages):
                self.close()
                return
            self.show(pages[k])
            for c in cmds_by_page.get(pages[k], []):
                self.send(c)
            self.update_idletasks()

            def grab():
                img = self.grab_window()
                img.save(os.path.join(folder, f"page_{pages[k] + 1}_{self.pages[pages[k]].name.lower()}.png"))
                one(k + 1)
            self.after(2500, grab)
        one(0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--at", help="window position, e.g. 2000,40")
    ap.add_argument("--demo", action="store_true", help="a pretend board (fake_board.py) instead of the robot")
    ap.add_argument("--send", help="(testing) commands to send once connected, separated by ;")
    ap.add_argument("--shots", help="(testing) save a picture of each page in this folder, then quit")
    ap.add_argument("--shot-pages", default="0,1,2,3,4,5,6,7")
    ap.add_argument("--shot-after", type=float, default=4.0)
    a = ap.parse_args()
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except (AttributeError, OSError):
        pass
    sys.path.insert(0, HERE)
    app = App(tuple(int(n) for n in a.at.split(",")) if a.at else None, a.demo,
              [c.strip() for c in a.send.split(";") if c.strip()] if a.send else None)
    if a.shots:
        app.after(int(a.shot_after * 1000), lambda: app.snapshots(a.shots, [int(n) for n in a.shot_pages.split(",")]))
    app.mainloop()


if __name__ == "__main__":
    main()
