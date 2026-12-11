"""A pretend biped board for the suite panel's --demo mode and its tests.

It speaks the suite firmware's serial protocol (the same commands and "@" lines as
firmware/src/*.cpp) well enough to drive every page of the panel without a robot: servos ramp
at the set speed, limits and fold guards apply, tests and sweeps step through, calibrations
save and forget, and the IMU leans with the legs. Built-in "trim errors" make the body lean a
few degrees standing, so the Stand page has something to level.

Extra commands only the fake knows:
    fake tilt <pitch> <roll>   how far a hand is tipping the robot, degrees
    fake face <0..5>           which side the board sits on during acal (otherwise it cycles)
    fake reboot                a brownout: restarts limp with the saved calibration, ui off

BoardServer puts a demo board on TCP (127.0.0.1:3333) and answers "biped?" on UDP 3334, like the
real board on WiFi, so the panel's WiFi link can be tested on this PC.
"""
import hashlib
import math
import os
import random
import select
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "sim"))
import walker as walkmod   # the firmware's walker (walk.cpp), line for line
SIGN_ROCK = walkmod.SIGN_ROCK   # walk.cpp's after a restart (walkmod's is set per walk below)

N = 6
LEVER_SAY = {"both": "the ankles and the hips", "ankles": "the ankles only", "hips": "the hips only",
             "time": "time on each foot"}   # walk.cpp LEVER_SAY
NAMES = ["lh", "lk", "la", "rh", "rk", "ra"]
LABELS = ["left hip", "left knee", "left ankle", "right hip", "right knee", "right ankle"]
# Which board it pretends to be (firmware/src/board.h): BIPED_DEMO_BOARD=wrover for the ESP32-WROVER-B.
BOARD = "esp32-wrover" if os.environ.get("BIPED_DEMO_BOARD", "").lower() == "wrover" else "esp32-s3"
PINS = [32, 33, 25, 26, 27, 13] if BOARD == "esp32-wrover" else [4, 5, 6, 7, 15, 16]
WIRE_PINS = (21, 22) if BOARD == "esp32-wrover" else (8, 9)
DIR0 = [-1, -1, -1, 1, 1, 1]
LO = [-38, -38, -18, -38, -38, -18]
HI = [60, 85, 25, 60, 85, 25]
SAFE = [30, 30, 12, 30, 30, 12]
FOLD_MAX = 85
BENCH_MAX = 60
# How far each horn really sits off (degrees) with trim 0: the body leans when it stands.
TRUE_ERR = [4.0, -1.5, 2.0, 3.0, -2.0, -1.0]
ACC_OFF = [-0.0090, 0.0094, 0.2009]
ACC_SCALE = [0.9696, 0.9984, 0.9876]
MOUNT = [[0.02457, 0.99939, 0.02481], [-0.99737, 0.02281, 0.06878], [0.06817, -0.02644, 0.99732]]
FACE_UP = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]


class FakeSerial:
    def __init__(self):
        self.t0 = time.monotonic()
        self.boot_id = random.getrandbits(32)
        self.out = bytearray()
        self.inbuf = b""
        self.ui = False
        self.live_ms = 40
        self.last_live = 0.0
        self.last_tick = self.now()
        self.last_on = -10.0
        self.speed = 60.0
        self.bench = False
        self.dir = list(DIR0)
        self.trim = [0] * N
        self.gain = [10.0] * N
        self.ok = [True] * N       # the robot's defaults: every direction confirmed
        self.want = [False] * N
        self.on = [False] * N
        self.us = [1500.0] * N
        self.target = [0.0] * N
        self.flash = None                      # saved servo calibration
        self.plan, self.step, self.posed, self.kind = [], -1, -1, ""
        self.arrived_at = None
        self.hold = 0.9
        # imu
        self.bias = [-0.19, -0.10, 0.12]
        self.gyro_store = [-0.233, -0.100, 0.141]
        self.gyro_stored, self.gyro_done = True, True
        self.acc_off, self.acc_scale = list(ACC_OFF), list(ACC_SCALE)
        self.acc_from, self.mount_from = 2, 2
        self.mount = [row[:] for row in MOUNT]
        self.hand = (0.0, 0.0)
        self.job, self.job_end = None, 0.0
        self.acal = None
        self.face = None
        self.pitch = self.roll = 0.0
        self.yaw = 0.0                         # the gyro's heading, + = turned left
        self.heard = 0.0
        # the walker (walk.cpp): None, or a sim/walker.py Walker and where it is
        self.walker, self.wphase, self.wt, self.yaw0 = None, None, 0.0, 0.0
        self.wlog, self.wpose, self.wswing = 0, -1, False
        self.drive_dps = None                  # the walker's ramp speed while it drives
        self.heading_on = True
        self.learned = {"shuffle": None, "rock": None}   # walk.cpp: each walk starts with the last one's steer
        self.rock_sign = SIGN_ROCK                       # walk.cpp: "heading rocksign 1|-1"
        self.fixed = None             # walk.cpp "heading fixed <steer> [lever]": (steer, lever), a steering test
        self.still = None             # walk.cpp "heading still <s>": the gyro still test while it runs
        self.wifi = {"state": "off", "ip": "-", "ssid": ""}
        self.wifi_client = False
        self.say("BIPED SUITE (demo board)")
        self.say("all servos limp. c centres them; the Biped Suite panel says ui on.")

    # ---- the serial port's side
    @property
    def in_waiting(self):
        self.run()
        return len(self.out)

    def read(self, n=1):
        self.run()
        n = min(n, len(self.out))
        data = bytes(self.out[:n])
        del self.out[:n]
        if not data:
            time.sleep(0.005)
        return data

    def write(self, data):
        self.inbuf += data
        while b"\n" in self.inbuf:
            line, self.inbuf = self.inbuf.split(b"\n", 1)
            self.handle(line.decode("ascii", "replace").strip())
        return len(data)

    def flush(self):
        pass

    def close(self):
        pass

    # ---- helpers
    def now(self):
        return time.monotonic() - getattr(self, "t0", time.monotonic())

    def say(self, text):
        self.out += (text + "\n").encode()

    def at(self, text):
        if self.ui:
            self.say("@" + text)

    def lo(self, i):
        return -BENCH_MAX if self.bench else LO[i] if self.ok[i] else max(LO[i], -SAFE[i])

    def hi(self, i):
        return BENCH_MAX if self.bench else HI[i] if self.ok[i] else min(HI[i], SAFE[i])

    def angle(self, i):
        return (self.us[i] - 1500 - self.trim[i]) / (self.dir[i] * self.gain[i])

    def true_angle(self, i):
        """Where the joint really is: the horn's own error plus what the trim corrects."""
        return self.angle(i) * self.dir[i] * DIR0[i] + TRUE_ERR[i] + self.trim[i] / (DIR0[i] * self.gain[i])

    def allowed(self, i):
        t = self.target[i]
        if self.bench:
            return t
        hip, knee = i // 3 * 3, i // 3 * 3 + 1
        if i % 3 == 0:
            k = self.angle(knee) if self.ok[knee] else abs(self.angle(knee))
            back = k - FOLD_MAX
            t = max(t, back)
            if not self.ok[hip]:
                t = min(t, -back)
        elif i % 3 == 1:
            h = self.angle(hip) if self.ok[hip] else -abs(self.angle(hip))
            t = min(t, FOLD_MAX + h)
        return t

    def us_for(self, i):
        return max(600.0, min(2400.0, 1500 + self.trim[i] + self.dir[i] * self.gain[i] * self.allowed(i)))

    def joint_state(self):
        for i in range(N):
            self.at(f"joint {i} {NAMES[i]} {PINS[i]} {self.dir[i]} {self.trim[i]} {self.gain[i]:.3f} {LO[i]} {HI[i]} "
                    f"{self.lo(i):.0f} {self.hi(i):.0f} {int(self.ok[i])} {int(self.want[i])} {int(self.on[i])}")
        snap = (tuple(self.dir), tuple(self.trim), tuple(self.gain), tuple(self.ok))
        dirty = snap != (self.flash or (tuple(DIR0), (0,) * N, (10.0,) * N, (True,) * N))
        self.at(f"servo {int(self.bench)} {self.speed:.0f} {int(dirty)} {int(self.flash is not None)}")

    def state(self):
        self.joint_state()
        self.at(f"wires 1 1 {WIRE_PINS[0]} {WIRE_PINS[1]}")
        self.at("chip 68 68 1 12345 0")
        self.at("gyro {} {:.4f} {:.4f} {:.4f} 0.0610 {} {:.4f} {:.4f} {:.4f} 3".format(
            int(self.gyro_done), *self.bias, int(self.gyro_stored), *self.gyro_store))
        self.at("accel 1 {:.5f} {:.5f} {:.5f} {:.5f} {:.5f} {:.5f} {}".format(*self.acc_off, *self.acc_scale, self.acc_from))
        self.at("mount {} {} {}".format(int(self.mount_from != 0), " ".join(f"{x:.6f}" for r in self.mount for x in r),
                                        self.mount_from))
        self.wifi_state()
        self.at(f"heading {int(self.heading_on)}")
        self.say_learned()
        self.say_fixed()
        self.at(f"boot {int(getattr(self, 'brownout', False))} {int(self.now() * 1000)} {self.boot_id:08x}")
        self.at("stateend")

    def wifi_state(self):
        w = self.wifi
        ssid = w["ssid"].encode().hex() or "-"
        self.at(f"wifi {w['state']} {w['ip']} {-52 if w['state'] == 'up' else 0} {int(self.wifi_client)} {ssid}")

    # ---- commands
    def handle(self, line):
        if not line:
            return
        self.heard = self.now()
        p = line.split()
        cmd, a = p[0], p[1:]
        if line == "ping":
            self.at("pong")
        elif line == "ui on":
            self.ui = True
            self.say(f"@hello biped_suite 1 {BOARD}")
            self.state()
        elif line == "ui off":
            self.ui = False
        elif line == "state":
            self.state()
        elif cmd == "x":
            self.plan_stop()
            self.want = [False] * N
            self.on = [False] * N
            self.say("signal cut, all six limp")
        elif line == "ota arm":   # main.cpp: flashing over WiFi, through an OtaServer if one is attached
            srv = getattr(self, "ota_server", None)
            if self.walker or self.still:
                self.say("ota: not while a walk or the gyro still test runs")
            elif not srv:
                self.say("ota: WiFi isn't up, so there's no way in: flash over USB")
            else:
                token = srv.arm()
                self.handle("x")
                self.say(f"ota: all limp; a firmware may come in on port {srv.port} for 60 s, then the board restarts "
                         "into it")
                self.at(f"ota {srv.port} {token:08x} suite")
        elif cmd == "s":
            self.plan_stop()
            for i in range(N):
                if self.on[i]:
                    self.target[i] = max(self.lo(i), min(self.hi(i), self.angle(i)))
                else:
                    self.want[i] = False
            self.say("holding")
        elif cmd == "c":
            m = self.group(a[0]) if a else 0x3F
            self.plan_stop()
            for i in range(N):
                if m & (1 << i):
                    self.target[i], self.want[i] = 0.0, True
            self.say("centring")
        elif cmd == "pose" and len(a) == 6:
            self.plan_stop()
            for i in range(N):
                self.target[i] = max(self.lo(i), min(self.hi(i), float(a[i])))
                self.want[i] = True
        elif cmd == "lean" and a:
            v = max(-25.0, min(25.0, float(a[0])))
            self.handle(f"la {v}")
            self.handle(f"ra {-v}")
        elif cmd in NAMES and a:
            i = NAMES.index(cmd)
            self.plan_stop()
            self.target[i] = max(self.lo(i), min(self.hi(i), float(a[0])))
            self.want[i] = True
        elif cmd == "test":
            m = self.group(a[0]) if a else 0x3F
            plan = []
            for i in range(N):
                if m & (1 << i):
                    vals = [(20, "+20     thigh swings FORWARD"), (0, "0       back to straight"), (-20, "-20     thigh swings BACK"),
                            (0, "0       back to straight")] if i % 3 == 0 else \
                           [(25, "+25     shin folds BACK"), (0, "0       back to straight"), (-15, "-15     shin swings FORWARD"),
                            (0, "0       back to straight")] if i % 3 == 1 else \
                           [(12, "+12     sole rolls OUTWARD, away from the other leg"), (0, "0       back to flat"),
                            (-12, "-12     sole rolls INWARD"), (0, "0       back to flat")]
                    for v, text in vals:
                        plan.append(({i: v}, f"{LABELS[i]} {text}"))
            self.plan_start("test", plan, 0.9)
        elif cmd == "leg" and a and a[0] in "lr":
            b = 0 if a[0] == "l" else 3
            steps = [((15, 30, 0), "lift"), ((20, 20, 0), "reach"), ((0, 0, 0), "stand"), ((-15, -15, 0), "push off"),
                     ((0, 0, 12), "lean"), ((0, 0, 0), "stand")]
            self.plan_start("leg", [({b: s[0], b + 1: s[1], b + 2: s[2]}, t) for s, t in steps], 0.9)
        elif cmd in ("walk", "rock"):
            try:
                v = [float(x) for x in a]
            except ValueError:
                self.say("usage: walk 6 12 20 150, or rock 10 30 9 1.3 0")
                return
            if self.still:
                self.say("the gyro still test is running: walk once it has finished")
                return
            if self.bench:
                self.say("not in bench mode: the servos are meant to be loose")
                return
            hh = "on" if self.heading_on else "off"
            if self.fixed:
                hh = f"off: fixed steer {self.fixed[0]:+.2f} ({self.fixed[1]})"
            steer = (dict(heading=False, steer=self.fixed[0], lever=self.fixed[1]) if self.fixed else None)
            if cmd == "walk":
                v += [6, 12, 20, 150][len(v):]
                n, lean, swing, hold = (int(max(1, min(40, v[0]))), max(3.0, min(18.0, v[1])), max(4.0, min(40.0, v[2])),
                                        max(0.0, min(1000.0, v[3])))
                self.say(f"walking {n} steps: lean {lean:.0f}, swing {swing:.0f}, hold {hold:.0f} ms, at {self.speed:.0f} deg/s, "
                         f"heading hold {hh}")
                w = walkmod.Walker(gait="shuffle", steps=n, lean=lean, swing=swing, hold_ms=hold,
                                   **(steer or dict(heading=self.heading_on, **self.carry("shuffle"))))
            else:
                v += [10, 30, 9, 1.3, 0][len(v):]
                n, swing, tilt, freq, lift = (int(max(1, min(40, v[0]))), max(0.0, min(40.0, v[1])), max(4.0, min(14.0, v[2])),
                                              max(0.6, min(2.0, v[3])), max(0.0, min(25.0, v[4])))
                self.say(f"rocking {n} steps: swing {swing:.0f}, tilt {tilt:.1f}, {freq:.2f} a second, lift {lift:.0f}, "
                         f"heading hold {hh}")
                walkmod.SIGN_ROCK = self.rock_sign
                w = walkmod.Walker(gait="rock", steps=n, swing=swing, tilt=tilt, freq=freq, lift=lift,
                                   **(steer or dict(heading=self.heading_on, **self.carry("rock"))))
                if w.heading:
                    self.say(f"the rock's heading hold steers with {LEVER_SAY[w.lever]}, sign {w.sign:+d}, "
                             f"steer {w.steer_lo:+.1f} to {w.steer_hi:+.1f}")
            self.walk_start(w)
        elif cmd == "heading" and a[:1] == ["still"]:
            try:
                secs = float(a[1]) if len(a) > 1 else 10.0
                assert 1 <= secs <= 120
            except (ValueError, AssertionError):
                self.say("usage: heading still 10   (1 to 120 seconds; the robot must not move)")
                return
            if self.walker or self.still:
                self.say("not now: a walk or a still test is running")
                return
            self.still = {"phase": 1, "t": self.now(), "len": secs, "yaw0": self.yaw, "drift": 0.0,
                          "pr": (self.pitch, self.roll)}
            self.say(f"gyro still test: keep the robot still for {secs + 0.5:.1f} s")
            self.at(f"still run {secs + 0.5:.1f}")
        elif cmd == "heading" and a[:1] == ["reset"]:
            self.learned = {"shuffle": None, "rock": None}
            self.say("heading hold forgot the steer it learned: the next walks start from 0")
            self.say_learned()
        elif cmd == "heading" and a[:1] == ["rocksign"] and a[1:2] in (["1"], ["-1"]):
            self.rock_sign = int(a[1])
            self.learned["rock"] = None
            self.say(f"the rock now steers with sign {self.rock_sign:+d}; its learned steer is forgotten")
            self.say_learned()
        elif cmd == "heading" and a[:2] == ["fixed", "off"]:
            self.fixed = None
            self.say("fixed steer off: heading hold is " + ("on" if self.heading_on else "off"))
            self.say_fixed()
        elif cmd == "heading" and a[:1] == ["fixed"]:
            try:
                v = float(a[1])
                lever = a[2] if len(a) > 2 else "both"
                assert abs(v) <= 2 and lever in ("both", "ankles", "hips", "time")
            except (IndexError, ValueError, AssertionError):
                self.say("usage: heading fixed 1 (ankles and hips), heading fixed -0.5 ankles, heading fixed 1 hips, "
                         "heading fixed 1 time, heading fixed off. Steer -2 to 2, + turns right; 1 is full steer.")
                return
            self.fixed = (v, lever)
            self.say(f"every walk now steers a fixed {v:+.2f} through {lever}, with no heading hold: a test. "
                     "heading on (or off) ends it")
            self.say_fixed()
        elif cmd == "heading" and a and a[0] in ("on", "off"):
            self.heading_on = a[0] == "on"
            if self.fixed:
                self.say("fixed steer off")
            self.fixed = None
            self.say("heading hold " + ("on: the gyro steers every walk" if self.heading_on else "off"))
            self.at(f"heading {int(self.heading_on)}")
            self.say_fixed()
        elif cmd == "wifi" and a[:1] == ["set"] and len(a) == 3:
            self.wifi = {"state": "up", "ip": "127.0.0.1", "ssid": bytes.fromhex(a[1]).decode("utf-8", "replace")}
            self.say(f'wifi: network "{self.wifi["ssid"]}" kept in flash, joining it')
            self.wifi_state()
        elif cmd == "wifi" and a == ["forget"]:
            self.wifi = {"state": "off", "ip": "-", "ssid": ""}
            self.say("wifi: network forgotten, WiFi off")
            self.wifi_state()
        elif line == "wifi":
            w = self.wifi
            self.say(f'wifi: on "{w["ssid"]}" at {w["ip"]}, signal -52 dBm. The panel connects to TCP port 3333.'
                     if w["state"] == "up" else "wifi: off, no network set. The panel's Board page sets one (over USB).")
            self.wifi_state()
        elif cmd == "sweep":
            m, d = (0x3F, float(a[0])) if len(a) == 1 else (self.group(a[0]), float(a[1]))
            plan = []
            for k in range(11):
                plan.append(({i: (0 if k == 10 else (-1 if k % 2 else 1) * min(d, self.hi(i), -self.lo(i)))
                              for i in range(N) if m & (1 << i)}, "sweeping" if k == 0 else None))
            self.plan_start("sweep", plan, 0.2)
        elif cmd == "bench" and a:
            self.bench = a[0] == "on"
            self.target = [0.0] * N
            self.joint_state()
        elif cmd == "speed" and a:
            self.speed = max(10.0, min(120.0, float(a[0])))
            self.joint_state()
        elif cmd == "trim" and len(a) == 2:
            i = NAMES.index(a[0])
            self.trim[i] = int(round(max(-200.0, min(200.0, float(a[1])))))
            self.joint_state()
        elif cmd == "gain" and len(a) == 2:
            i = NAMES.index(a[0])
            self.gain[i] = max(7.0, min(13.0, float(a[1])))
            self.joint_state()
        elif cmd == "flip" and a:
            i = NAMES.index(a[0])
            self.dir[i] = -self.dir[i]
            self.ok[i] = False
            self.target[i] = 0.0
            self.say(f"{a[0]} direction now {self.dir[i]:+d}, going back to centre. run: test {a[0]}")
            self.joint_state()
        elif cmd in ("ok", "unok") and a:
            self.ok[NAMES.index(a[0])] = cmd == "ok"
            self.joint_state()
        elif cmd == "zero":
            m = self.group(a[0]) if a else 0x3F
            self.plan_stop()
            for i in range(N):
                if not m & (1 << i):
                    continue
                if not self.on[i]:
                    self.say(f"{NAMES[i]} is limp, so where it is isn't known: left as it was")
                    continue
                was = self.angle(i)
                t = int(round(max(-200.0, min(200.0, self.us[i] - 1500))))
                self.trim[i] = t
                self.target[i] = max(self.lo(i), min(self.hi(i), (self.us[i] - 1500 - t) / (self.dir[i] * self.gain[i])))
                self.say(f"{NAMES[i]} was at {was:+.1f}: that is its 0 now (trim {t:+d} us)")
            self.joint_state()
        elif cmd == "save":
            self.flash = (tuple(self.dir), tuple(self.trim), tuple(self.gain), tuple(self.ok))
            self.say("servo calibration saved in flash: it loads at every power-up")
            self.at("saved ok")
            self.joint_state()
        elif cmd == "forget":
            self.flash = None
            self.dir, self.trim, self.gain, self.ok = list(DIR0), [0] * N, [10.0] * N, [True] * N
            self.target = [0.0] * N
            self.joint_state()
        elif line == "cal":
            self.job, self.job_end = "cal", self.now() + 2.0
            self.at("cal start")
        elif line == "cal save":
            self.gyro_store, self.gyro_stored = list(self.bias), True
            self.at("calsave ok")
        elif line == "avg":
            self.job, self.job_end = "avg", self.now() + 1.0
        elif line == "acal":
            self.acal = {"have": {}, "since": self.now(), "start": self.now()}
            self.at("acal start")
        elif line == "stop":
            if self.acal:
                self.acal = None
                self.at("acal stop")
        elif line.startswith("mount set"):
            v = [float(x) for x in a[1:]]
            self.mount = [v[0:3], v[3:6], v[6:9]]
            self.mount_from = 2
            self.at("mount 1 {} 2".format(" ".join(f"{x:.6f}" for x in v)))
        elif line == "mount clear":
            self.mount = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
            self.mount_from = 0
            self.at("mount 0 1 0 0 0 1 0 0 0 1 0")
        elif cmd == "fake" and len(a) >= 2 and a[0] == "tilt":
            self.hand = (float(a[1]), float(a[2]) if len(a) > 2 else 0.0)
        elif cmd == "fake" and a == ["reboot"]:
            self.reboot()
        elif cmd == "fake" and len(a) == 2 and a[0] == "face":
            self.face = int(a[1])
        elif line in ("help", "show", "check", "imu", "rate 25"):
            self.say(f"(demo board) {line}")
        else:
            self.say(f"unknown command: {line}   (type help)")

    def reboot(self):
        """A brownout: the board restarts, every servo limp, the saved calibration loaded, ui off."""
        self.plan_stop()
        self.t0 = time.monotonic()
        self.last_tick, self.last_live, self.last_on = 0.0, 0.0, -10.0
        self.ui = False
        self.bench = False
        f = self.flash or (tuple(DIR0), (0,) * N, (10.0,) * N, (True,) * N)
        self.dir, self.trim, self.gain, self.ok = list(f[0]), list(f[1]), list(f[2]), list(f[3])
        self.want, self.on = [False] * N, [False] * N
        self.us, self.target = [1500.0] * N, [0.0] * N
        self.brownout = True
        self.boot_id = random.getrandbits(32)
        # walk.cpp after a restart: hold on, its rock sign, no fixed steer; the learned steer stays (it's in flash)
        self.heading_on, self.rock_sign, self.fixed, self.still = True, SIGN_ROCK, None, None
        self.say("BIPED SUITE   (demo board, restarted)")

    def group(self, s):
        return {"l": 0x07, "r": 0x38, "all": 0x3F}.get(s, 1 << NAMES.index(s) if s in NAMES else 0)

    def plan_start(self, kind, plan, hold):
        self.plan_stop()
        self.plan, self.step, self.posed, self.kind, self.hold = plan, 0, -1, kind, hold
        self.arrived_at = None
        for joints, _ in plan:
            for i in joints:
                self.want[i] = True
        self.say("moving to the start position. x cuts the signal, s stops and holds.")

    def plan_stop(self):
        if self.step >= 0:
            self.say(f"{self.kind} stopped")
            self.at(f"done {self.kind} stopped")
        self.step = -1
        if self.walker:                           # every servo command takes the servos back
            self.walk_end("stopped", "the servos were given another command")

    # ---- the walker, as walk.cpp runs it
    def wsay(self, text):
        self.say(text)
        self.at(f"doing walk {text}")

    def still_tick(self, t):
        st = self.still
        if not st:
            return
        if self.step >= 0 or abs(self.pitch - st["pr"][0]) > 3 or abs(self.roll - st["pr"][1]) > 3:
            self.still = None
            self.say("gyro still test stopped: the robot moved, and the test needs it still")
            self.at("still stopped")
        elif st["phase"] == 1 and t - st["t"] >= 0.5:
            st.update(phase=2, drift=(self.yaw - st["yaw0"]) / (t - st["t"]), yaw0=self.yaw, t=t)
        elif st["phase"] == 2 and t - st["t"] >= st["len"]:
            secs = t - st["t"]
            raw = self.yaw - st["yaw0"]
            crept = raw - st["drift"] * secs
            self.still = None
            self.say(f"gyro still test, {secs:.0f} s: the heading crept {crept:+.2f} deg the way a walk corrects it "
                     f"({crept / secs:+.2f} a second), {raw:+.2f} deg raw. A 10-step rock takes about 4 s.")
            self.at(f"still {secs:.1f} {crept:.3f} {raw:.3f}")

    def walk_start(self, w):
        self.plan_stop()
        self.walker, self.wphase, self.wt = w, "standup", self.now()
        self.wlog, self.wpose, self.wswing = 0, -1, False
        self.drive_dps = self.speed
        self.target, self.want = [0.0] * N, [True] * N
        self.wsay("standing up")

    def carry(self, gait):
        got = self.learned[gait]
        return {"integ": got[0], "sign": got[1]} if got and self.heading_on else {}

    def say_fixed(self):
        self.at(f"fixed {self.fixed[0]:.2f} {self.fixed[1]}" if self.fixed else "fixed off")

    def say_learned(self):
        sh = self.learned["shuffle"] or (0.0, 1)
        rk = self.learned["rock"] or (0.0, self.rock_sign)
        self.at(f"learned {sh[0]:.3f} {sh[1]} {rk[0]:.3f} {rk[1]}")

    def walk_end(self, how, why=""):
        w = self.walker
        if w and how != "fell" and w.learned() is not None:   # walk.cpp finish(): what this walk learned
            self.learned[w.gait] = w.learned()
        self.walker, self.drive_dps = None, None
        self.say(f"walk {how}" + (f" ({why})" if why else ""))
        self.at(f"done walk {how}")
        if self.ui:
            self.say_learned()

    def walk_tick(self, t):
        w = self.walker
        if not w:
            return
        if self.ui and t - self.heard > 2.0:
            self.target = [0.0] * N
            self.walk_end("stopped", "lost the panel")
            self.say("back to standing")
            return
        if self.wphase == "standup":
            if all(self.on) and all(self.settled(i) for i in range(N)):
                self.wphase, self.wt = "still", t
                self.wsay("standing still: measuring the gyro")
            return
        if self.wphase == "still":
            if t - self.wt >= 0.5:
                self.wphase, self.yaw0 = "walking", self.yaw
                if w.gait == "rock":
                    self.wsay("rocking in place")
            return
        if abs(self.roll) > 30 or abs(self.pitch) > 40:
            self.want, self.on = [False] * N, [False] * N
            self.walk_end("fell", f"pitch {self.pitch:+.0f}, roll {self.roll:+.0f}")
            return
        state0 = w.state
        out = w.tick(self.pitch, self.roll, self.yaw - self.yaw0, [self.angle(i) for i in range(N)])
        if w.gait == "shuffle" and out is not None and w.pose_i != self.wpose and w.pose_i > 0:
            self.wpose = w.pose_i
            self.wsay(w.shuffle_pose(w.pose_i)[1])
        if w.gait == "rock" and w.swinging > 0 and not self.wswing:
            self.wswing = True
            self.wsay("walking")
        if w.state == "stopping" and state0 != "stopping":
            self.wsay("rocking to a stop")
        while self.wlog < len(w.log):
            n, side, got, ank, yaw, steer = w.log[self.wlog]
            self.wlog += 1
            if self.ui:
                self.at(f"step {n} {side} {got:.2f} {ank:.2f} {yaw:.2f} {steer:.3f} {w.sign if w.heading else 1} "
                        f"{w.stride:.2f} {w.lever}")
            else:
                self.say(f"step {n} {side}: lean {got:.1f}, ankle {ank:.1f}, heading {yaw:+.1f}, steer {steer:+.2f}")
        if out is None:
            self.target = [0.0] * N
            self.walk_end("finished", f"{w.done_steps} steps, heading {self.yaw - self.yaw0:+.1f}")
            return
        self.drive_dps = self.speed if w.gait == "shuffle" else 1000.0
        for i in range(N):
            self.target[i] = max(self.lo(i), min(self.hi(i), out[i]))

    def settled(self, i):
        return not self.want[i] or (self.on[i] and abs(self.us_for(i) - self.us[i]) < 0.5)

    # ---- time
    def run(self):
        t = self.now()
        while t - self.last_tick >= 0.02:
            self.last_tick += 0.02
            self.tick(self.last_tick)
        if self.ui and t - self.last_live >= self.live_ms / 1000:
            self.last_live = t
            self.live(t)

    def tick(self, t):
        if t - self.last_on >= 0.3:
            for i in range(N):
                if self.want[i] and not self.on[i]:
                    self.on[i] = True
                    self.us[i] = 1500 + self.trim[i]
                    self.last_on = t
                    break
        for i in range(N):
            if self.on[i]:
                step = (self.drive_dps or self.speed) * self.gain[i] * 0.02
                d = self.us_for(i) - self.us[i]
                self.us[i] += max(-step, min(step, d))
        if self.step >= 0:
            joints, text = self.plan[self.step]
            if all(self.settled(i) for i in joints):
                if self.arrived_at is None:
                    self.arrived_at = t
                elif t - self.arrived_at >= self.hold:
                    if self.posed == self.step:
                        if self.step == len(self.plan) - 1:
                            self.step = -1
                            self.say(f"{self.kind} finished")
                            self.at(f"done {self.kind} finished")
                            return
                        self.step += 1
                    self.posed = self.step
                    self.arrived_at = None
                    joints, text = self.plan[self.step]
                    if text:
                        self.say(text)
                        self.at(f"doing {self.kind} {text}")
                    for i, v in joints.items():
                        self.target[i] = float(v)
            else:
                self.arrived_at = None
        self.walk_tick(t)
        self.still_tick(t)                         # like the firmware: it stops on its own if the panel goes quiet
        self.imu(t)

    def imu(self, t):
        # standing on both feet when every joint is powered; otherwise a hand holds it level
        standing = all(self.on)
        p, r = self.hand
        if standing:
            ta = [self.true_angle(i) for i in range(N)]
            p += ((ta[0] - ta[1]) + (ta[3] - ta[4])) / 2
            r += (ta[2] - ta[5]) / 2
        p += 0.15 * math.sin(t * 1.3)
        if self.walker and self.wphase == "walking":
            # a robot that pulls left 0.8 deg/s; leaning the walk right (the walker's steer) turns it back
            self.yaw += (0.8 + 0.5 * self.walker.bias()) * 0.02
        self.yaw += (0.04 + 0.03 * math.sin(t * 0.07)) * 0.02     # the gyro's own creep, slowly wandering
        r += 0.10 * math.cos(t * 0.9)
        self.pitch += (p - self.pitch) * 0.2
        self.roll += (r - self.roll) * 0.2
        if self.job and t >= self.job_end:
            if self.job == "cal":
                self.bias = [b + random.uniform(-0.02, 0.02) for b in self.bias]
                self.gyro_done = True
                self.at("cal ok {:.4f} {:.4f} {:.4f} 0.0610 0".format(*self.bias))
            else:
                a = self.accel()
                self.at("avg {:.5f} {:.5f} {:.5f} 0.40 200".format(*a))
            self.job = None
        if self.acal:
            self.acal_step(t)

    def gravity_board(self):
        """Gravity ("up") in board axes from the robot's lean, through the mounting."""
        if self.acal and self.face is not None:
            return list(FACE_UP[self.face])
        if self.acal:
            k = int((t := self.now() - self.acal["start"]) // 2.0) % 6
            return list(FACE_UP[k]) if (t % 2.0) > 0.4 else [0.6, 0.5, 0.6]
        p, r = math.radians(self.pitch), math.radians(self.roll)
        up_robot = [-math.sin(p), -math.cos(p) * math.sin(r), math.cos(p) * math.cos(r)]
        m = self.mount
        return [sum(m[i][j] * up_robot[i] for i in range(3)) for j in range(3)]

    def accel(self):
        g = self.gravity_board()
        raw = [g[k] * ACC_SCALE[k] + ACC_OFF[k] for k in range(3)]
        return [(raw[k] - self.acc_off[k]) / self.acc_scale[k] for k in range(3)]

    def acal_step(self, t):
        ac = self.acal
        g = self.gravity_board()
        k = max(range(3), key=lambda i: abs(g[i]))
        if abs(g[k]) < 0.9:
            if t - ac["since"] > 0.1:
                self.at("acal hold 0")
            ac["since"] = t
            return
        f = 2 * k + (0 if g[k] > 0 else 1)
        held = t - ac["since"]
        if f in ac["have"]:
            return
        if held < 1.0:
            if int(held * 10) % 2 == 0:
                self.at(f"acal hold {int(held * 200)}")
            return
        raw = [g[i] * ACC_SCALE[i] + ACC_OFF[i] for i in range(3)]
        ac["have"][f] = raw
        self.at("acal got {} {:.5f} {:.5f} {:.5f} {}".format(f, *raw, len(ac["have"])))
        ac["since"] = t
        if len(ac["have"]) == 6:
            off = [(ac["have"][2 * i][i] + ac["have"][2 * i + 1][i]) / 2 for i in range(3)]
            sc = [(ac["have"][2 * i][i] - ac["have"][2 * i + 1][i]) / 2 for i in range(3)]
            self.acc_off, self.acc_scale, self.acc_from = off, sc, 2
            self.at("acal done PASS {:.5f} {:.5f} {:.5f} {:.5f} {:.5f} {:.5f} 0.0040 1".format(*off, *sc))
            self.acal = None

    def live(self, t):
        a = self.accel()
        raw = [x * self.acc_scale[k] + self.acc_off[k] for k, x in enumerate(a)]
        g = [random.gauss(0, 0.05) for _ in range(3)]
        on_bits = sum(1 << i for i in range(N) if self.on[i])
        fields = [f"{int(t * 1000)}", str(int(self.step >= 0 or self.walker is not None)), str(on_bits)]
        fields += [f"{self.angle(i):.2f}" for i in range(N)] + [f"{self.allowed(i):.2f}" for i in range(N)]
        fields += [f"{x:.4f}" for x in raw] + [f"{x:.4f}" for x in a] + [f"{x:.2f}" for x in g]
        fields += [f"{self.pitch:.2f}", f"{self.roll:.2f}", "1"]
        self.say("@live " + " ".join(fields))


class BoardServer(threading.Thread):
    """A demo board on TCP, the way the real one is on WiFi: the panel connects to port 3333, and
    "biped?" on UDP 3334 gets "biped_suite <ip> <boot id>". Only on this PC's loopback address, so
    Windows never asks about the firewall. board can be shared with a pretend USB port (tests)."""

    def __init__(self, board=None, host="127.0.0.1", port=3333, find_port=3334):
        super().__init__(daemon=True)
        self.board = board or FakeSerial()
        self.host = host
        self.lock = threading.Lock()
        self.halt = threading.Event()
        self.lsock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.lsock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.lsock.bind((host, port))
        self.lsock.listen(1)
        self.usock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.usock.bind((host, find_port))
        self.board.wifi = {"state": "up", "ip": host, "ssid": "demo network"}

    def run(self):
        conn = None
        while not self.halt.is_set():
            socks = [self.lsock, self.usock] + ([conn] if conn else [])
            ready, _, _ = select.select(socks, [], [], 0.01)
            if self.lsock in ready:
                new, _ = self.lsock.accept()
                if conn:
                    conn.close()
                conn = new
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.board.wifi_client = True
            if self.usock in ready:
                data, addr = self.usock.recvfrom(64)
                if data.startswith(b"biped?"):
                    self.usock.sendto(f"biped_suite {self.host} {self.board.boot_id:08x}\n".encode(), addr)
            if conn and conn in ready:
                try:
                    data = conn.recv(4096)
                except OSError:
                    data = b""
                if not data:
                    conn.close()
                    conn = None
                    self.board.wifi_client = False
                    continue
                with self.lock:
                    self.board.write(data)
            if conn:
                with self.lock:
                    out = self.board.read(65536) if self.board.in_waiting else b""
                if out:
                    try:
                        conn.sendall(out)
                    except OSError:
                        conn.close()
                        conn = None
                        self.board.wifi_client = False
        if conn:
            conn.close()
        self.lsock.close()
        self.usock.close()


class OtaServer(threading.Thread):
    """The board's door for a firmware over WiFi (wifi_link.cpp otaReceive), on this PC's loopback: armed by
    "ota arm" for 60 s with a one-time token; it takes "biped-ota <token> <size> <md5>", answers "go", reads
    the image, checks the MD5 and "restarts" the board (reboot) or answers why not. The image is kept in
    .received for tests."""

    def __init__(self, board, host="127.0.0.1", port=3335):
        super().__init__(daemon=True)
        self.board, self.port = board, port
        self.token, self.until, self.received = 0, 0.0, None
        self.lsock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.lsock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.lsock.bind((host, port))
        self.lsock.listen(1)
        self.lsock.settimeout(0.2)
        self.halt = threading.Event()
        board.ota_server = self

    def arm(self):
        self.token = random.getrandbits(32) or 1
        self.until = time.monotonic() + 60
        return self.token

    def run(self):
        while not self.halt.is_set():
            try:
                conn, _ = self.lsock.accept()
            except (socket.timeout, OSError):
                continue
            with conn:
                self.serve(conn)
        self.lsock.close()

    def serve(self, conn):
        def reply(text):
            conn.sendall((text + "\n").encode())
        conn.settimeout(10)
        f = conn.makefile("rb")
        want, self.token = (self.token if time.monotonic() < self.until else 0), 0   # one try per arm
        head = f.readline().decode(errors="replace").split()
        try:
            tok, size, md5 = int(head[1], 16), int(head[2]), head[3]
            assert head[0] == "biped-ota"
        except (IndexError, ValueError, AssertionError):
            reply("error: no header")
            return
        if not want or tok != want:
            reply("error: wrong or used token (send ota arm again)")
            return
        reply("go")
        try:
            data = f.read(size)
        except socket.timeout:
            data = b""
        if len(data) < size:
            reply(f"error: the image stopped coming after {len(data)} of {size} bytes; the old firmware keeps running")
            return
        if hashlib.md5(data).hexdigest() != md5.lower():
            reply(f"error: MD5 Check Failed after {size} of {size} bytes; the old firmware keeps running")
            return
        self.received = data
        reply("ok: restarting into it")
        self.board.reboot()


if __name__ == "__main__":
    import sys
    if sys.argv[1:2] == ["--tcp"]:
        s = BoardServer()
        print("demo board on TCP 127.0.0.1:3333 (UDP 3334 answers biped?). Ctrl+C ends it.")
        s.start()
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            s.halt.set()
