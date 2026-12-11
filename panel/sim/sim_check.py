"""Checks the sim model against the robot, and shows it.

    py -3.13 sim_check.py                      # stand test: all six at 0 for 3 s, does it stand, how it leans
    py -3.13 sim_check.py --pose crouch        # ramp to a pose kept on the suite's Pose page, then hold it
    py -3.13 sim_check.py --replay ../recordings/rec_20261205_120000.csv
                                               # play a recording's servo angles into the sim and compare
                                               # the sim's pitch and roll with what the robot's MPU said
    py -3.13 sim_check.py --gait               # the board's walker (walker.py = walk.cpp), the shuffle
    py -3.13 sim_check.py --gait --steps 6 --lean 12 --swing 20 --hold 150 --speed 60
                                               # the same walk as the board's "walk 6 12 20 150" at speed 60
    py -3.13 sim_check.py --gait --rock --steps 10 --swing 30 --tilt 9 --freq 1.3
                                               # the board's "rock 10 30 9 1.3 0"
    add --view to any of them to watch it (--at x,y puts the window there)

Angles are the firmware's degrees. The pitch and roll printed as "board" come from the same filter
the MPU code runs, so they compare straight with the suite's numbers.
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np

from biped_env import KEYS, BipedSim, XML, pose_line

HERE = os.path.dirname(os.path.abspath(__file__))
SUITE = os.path.dirname(HERE)


def load_poses():
    path = os.path.join(SUITE, "poses.json")
    if not os.path.exists(path):
        return {}
    with open(path, encoding="utf-8") as fh:
        return json.load(fh).get("poses", {})


def calibration_stand():
    path = os.path.join(SUITE, "biped_calibration.json")
    if os.path.exists(path):
        with open(path, encoding="utf-8") as fh:
            return json.load(fh).get("stand")
    return None


# ---- a window to watch in

class Watch:
    """MuJoCo's viewer, kept in step with the sim in real time. Does nothing when off."""

    def __init__(self, sim, on, at=None, size=(1100, 760)):
        self.sim, self.viewer = sim, None
        if not on:
            return
        import mujoco.viewer
        if at:
            # the viewer shares this GLFW: ask for the window where it's wanted, so it never flashes
            # up wherever Windows would put it first (GLFW 3.4 position hints)
            import glfw
            if glfw.init() and hasattr(glfw, "POSITION_X"):
                glfw.window_hint(glfw.POSITION_X, int(at[0]))
                glfw.window_hint(glfw.POSITION_Y, int(at[1]) + 30)   # the hint places the client area
        self.viewer = mujoco.viewer.launch_passive(sim.model, sim.data)
        cam = self.viewer.cam
        cam.distance, cam.azimuth, cam.elevation = 0.55, 135, -18
        cam.lookat[:] = [0, 0, 0.06]
        if at:
            place_window(at, size)
        self.t0 = time.perf_counter()
        self.s0 = sim.time

    def sync(self):
        if not self.viewer:
            return True
        if not self.viewer.is_running():
            return False
        ahead = (self.sim.time - self.s0) - (time.perf_counter() - self.t0)
        if ahead > 0:
            time.sleep(ahead)
        self.viewer.sync()
        return True

    def hold(self):
        """Keep the window open, the robot holding its last command, until it's closed."""
        if not self.viewer:
            return
        while self.viewer.is_running():
            self.sim.step(1 / 60)
            self.sync()

    def close(self):
        if self.viewer:
            self.viewer.close()


def place_window(at, size):
    """Moves this process's MuJoCo window to at (Windows screen coordinates)."""
    if sys.platform != "win32":
        return
    import ctypes
    from ctypes import wintypes
    user32 = ctypes.windll.user32
    pid = os.getpid()
    found = []

    @ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
    def each(hwnd, _):
        owner = wintypes.DWORD()
        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(owner))
        if owner.value == pid and user32.IsWindowVisible(hwnd):
            buf = ctypes.create_unicode_buffer(256)
            user32.GetWindowTextW(hwnd, buf, 256)
            if "MuJoCo" in buf.value:
                found.append(hwnd)
        return True

    for _ in range(40):
        user32.EnumWindows(each, 0)
        if found:
            user32.SetWindowPos(found[0], 0, int(at[0]), int(at[1]), size[0], size[1], 0x0004)   # SWP_NOZORDER
            return
        time.sleep(0.05)


# ---- the checks

def report_line(sim, label):
    tp, tr = sim.true_pitch_roll()
    load = sim.foot_load()
    print(f"{label:22s} board pitch {sim.pitch:+5.1f} roll {sim.roll:+5.1f}   true {tp:+5.1f} {tr:+5.1f}   "
          f"IMU {sim.imu_height() * 1000:5.1f} mm up   load L {load[0] * 100:3.0f}% R {load[1] * 100:3.0f}%")


def fallen(sim):
    """Down: the soles no longer carry it (something else is on the desk), or the deck is low.
    A deep crouch can pitch the body 50 degrees and still stand on its feet."""
    return sum(sim.foot_load()) < 0.6 or sim.imu_height() < 0.05


def stand(sim, watch):
    sim.reset()
    h0 = sim.imu_height()
    report_line(sim, "start")
    for i in range(6):
        sim.step(0.5)
        if not watch.sync():
            return
        if i in (0, 5):
            report_line(sim, f"after {(i + 1) * 0.5:.1f} s")
    sag = (h0 - sim.imu_height()) * 1000
    load = sum(sim.foot_load())
    ok = not fallen(sim) and abs(load - 1) < 0.1
    print(f"\n{'STANDS' if ok else 'DOES NOT STAND'}: sank {sag:.1f} mm onto its feet, the soles carry "
          f"{load * 100:.0f}% of its {sim.weight / 9.81 * 1000:.0f} g")
    real = calibration_stand()
    if real:
        print(f"the robot, standing at 0 ({real['date']}): pitch {real['pitch_deg']:+.1f} roll {real['roll_deg']:+.1f}. "
              "The sim has no trim error, so the robot's lean is what the trims still owe.")
    else:
        print("no stance from the robot yet: capture one on the suite's Stand page and export, to compare.")
    return ok


def pose(sim, watch, name):
    poses = load_poses()
    if name not in poses:
        sys.exit(f"No pose called {name!r}. Kept on the Pose page: {', '.join(poses) or 'none yet'}")
    target = np.array(poses[name], dtype=float)
    sim.reset()
    sim.step(0.5)
    print(f"{name}: {pose_line(sim.clip(target))}")
    sim.command(target)
    t_end = sim.time + max(np.abs(target)) / sim.speed_dps + 2.0
    while sim.time < t_end:
        sim.step(0.05)
        if not watch.sync():
            return
    report_line(sim, f"holding {name}")
    print("FELL" if fallen(sim) else "stays up")


def read_recording(path):
    rows = []
    with open(path, newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            rows.append({
                "ms": float(r["board_ms"]),
                "angle": np.array([float(r[f"{k}_deg"]) for k in KEYS]),
                "pitch": float(r["pitch_deg"]), "roll": float(r["roll_deg"]),
            })
    if len(rows) < 2:
        sys.exit(f"{path}: fewer than two rows")
    return rows


def replay(sim, watch, path):
    rows = read_recording(path)
    out_path = os.path.splitext(path)[0] + "_sim.csv"
    sim.speed_dps = 1e6                 # the recorded angles are already the board's ramp
    sim.reset(rows[0]["angle"])
    sim.step(0.5)
    sim.pitch, sim.roll = rows[0]["pitch"], rows[0]["roll"]   # start the filter where the robot's was
    errs = []
    with open(out_path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["t_s", *[f"{k}_deg" for k in KEYS], "robot_pitch", "robot_roll", "sim_pitch", "sim_roll"])
        t0 = rows[0]["ms"]
        for a, b in zip(rows, rows[1:]):
            sim.command(a["angle"])
            sim.step(max(0.002, (b["ms"] - a["ms"]) / 1000))
            errs.append((sim.pitch - b["pitch"], sim.roll - b["roll"]))
            w.writerow([f"{(b['ms'] - t0) / 1000:.3f}", *[f"{x:.2f}" for x in a["angle"]],
                        f"{b['pitch']:.2f}", f"{b['roll']:.2f}", f"{sim.pitch:.2f}", f"{sim.roll:.2f}"])
            if not watch.sync():
                break
    e = np.array(errs)
    rms = np.sqrt(np.mean(e ** 2, axis=0))
    print(f"{len(rows)} rows, {(rows[-1]['ms'] - rows[0]['ms']) / 1000:.1f} s")
    print(f"sim minus robot:  pitch rms {rms[0]:.2f} max {np.max(np.abs(e[:, 0])):.2f}   "
          f"roll rms {rms[1]:.2f} max {np.max(np.abs(e[:, 1])):.2f} deg")
    print(f"side by side: {out_path}")
    if fallen(sim):
        print("the sim robot fell over during the replay")


def heading(sim):
    w, x, y, z = sim.data.xquat[sim.body]
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def gait(sim, watch, walker):
    """The board's own walker (walker.py is walk.cpp line for line), closed loop on the sim's MPU:
    it stands still for half a second while the gyro's drift is measured, then walks."""
    from walker import TICK
    sim.reset()
    sim.step(0.6)
    zs = []
    for _ in range(25):                    # walk.cpp: standing still, the gyro's drift
        sim.step(TICK)
        zs.append(sim.imu_raw()[1][2])
    sim.gyro_bias = sim.gyro_bias - np.array([0, 0, np.mean(zs)])
    sim.yaw = 0.0
    p0, h0 = sim.body_pos(), heading(sim)
    sim.speed_dps = sim.speed_dps if walker.gait == "shuffle" else 1000.0
    shown = 0
    while True:
        out = walker.tick(sim.pitch, sim.roll, sim.yaw, list(sim.angle))
        if out is None:
            break
        sim.command(out)
        sim.step(TICK)
        if not watch.sync():
            return
        while shown < len(walker.log):
            n, side, got, ank, yaw, steer = walker.log[shown]
            shown += 1
            report_line(sim, f"step {n} {side} heading {yaw:+5.1f}")
    if walker.state != "fell":
        sim.command([0] * 6)
        sim.step(1.0)
    p = sim.body_pos()
    down = walker.state == "fell" or fallen(sim)
    print(f"\n{'FELL' if down else 'still up'}: {walker.done_steps} steps, {(p[0] - p0[0]) * 1000:+.0f} mm forward, "
          f"{(p[1] - p0[1]) * 1000:+.0f} mm sideways, turned {heading(sim) - h0:+.1f} deg (+ left) in {sim.time:.1f} s")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default=XML)
    ap.add_argument("--pose")
    ap.add_argument("--replay")
    ap.add_argument("--gait", action="store_true")
    ap.add_argument("--view", action="store_true", help="watch it in MuJoCo's viewer")
    ap.add_argument("--at", help="x,y for the viewer window, in Windows screen coordinates")
    ap.add_argument("--speed", type=float, default=120.0, help="the firmware's speed, deg/s (default 120)")
    ap.add_argument("--steps", type=int, default=10, help="--gait: steps (the board's walk: 1 to 40)")
    ap.add_argument("--lean", type=float, default=12.0, help="--gait: ankle lean, degrees")
    ap.add_argument("--swing", type=float, default=20.0, help="--gait: leg swing, degrees (hip and knee +/- half)")
    ap.add_argument("--hold", type=float, default=150.0, help="--gait: pause at each pose, ms")
    ap.add_argument("--rock", action="store_true", help="--gait: the rock (the board's rock) instead of the shuffle")
    ap.add_argument("--tilt", type=float, default=9.0, help="--rock: the lean it aims for, degrees")
    ap.add_argument("--freq", type=float, default=1.3, help="--rock: rocks a second")
    ap.add_argument("--lift", type=float, default=0.0, help="--rock: how far the free foot comes up, degrees")
    ap.add_argument("--noheading", action="store_true", help="--gait: without the gyro's heading hold")
    ap.add_argument("--fixed", type=float, help="--gait: a fixed steer, no hold (+ turns right, 1 is full)")
    ap.add_argument("--lever", default="both", choices=("both", "ankles", "hips", "time"), help="--fixed: which lever steers")
    args = ap.parse_args()

    if not os.path.exists(args.model):
        sys.exit(f"No {args.model}: run build_model.py first.")
    sim = BipedSim(args.model, args.speed)
    at = tuple(int(v) for v in args.at.split(",")) if args.at else None
    watch = Watch(sim, args.view, at)
    print(f"model {os.path.basename(args.model)}: {sim.weight / 9.81 * 1000:.1f} g, firmware speed {sim.speed_dps:.0f} deg/s\n")
    try:
        if args.pose:
            pose(sim, watch, args.pose)
        elif args.replay:
            replay(sim, watch, args.replay)
        elif args.gait:
            from walker import Walker
            gait(sim, watch, Walker(gait="rock" if args.rock else "shuffle", steps=args.steps, swing=args.swing,
                                    lean=args.lean, hold_ms=args.hold, tilt=args.tilt, freq=args.freq, lift=args.lift,
                                    heading=not args.noheading and args.fixed is None,
                                    steer=args.fixed or 0.0, lever=args.lever if args.fixed is not None else "both"))
        else:
            stand(sim, watch)
        watch.hold()
    finally:
        watch.close()


if __name__ == "__main__":
    main()
