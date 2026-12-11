"""The overhead camera's view of a walk: where the robot really went and which way it ended up facing,
measured from a printed ArUco marker on its back. It checks what the gyro (heading hold) says, and
shows drift the robot can't feel.

    py -3.13 overhead_track.py --make-marker              # marker_robot.png: print it at 100 % (40 mm square)
    py -3.13 overhead_track.py --camera 0                 # live: a camera, or OBS's Virtual Camera
    py -3.13 overhead_track.py --video walk.mp4           # afterwards: a walk recorded in OBS
    py -3.13 overhead_track.py --list                     # which camera numbers give pictures

Tape the marker flat on top of the robot, its arrow pointing the way the robot walks. The tracker
needs nothing else: the marker's own size gives the scale, so the camera's height doesn't matter.
q or Esc ends a live run. Each run writes overhead_<time>.csv (time, x and y in mm, heading in degrees)
next to the panel's walk recordings, and prints how far it went forward, how far it drifted sideways
and how much it turned (+ = left).

If OBS has the camera, a live run gets no pictures: record the walk in OBS and use --video, or start
OBS's Virtual Camera and use its number (--list). If the heading comes out the wrong way round (turn
the robot left by hand: + is left), the picture is mirrored: add --mirror.
"""
import argparse
import csv
import math
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REC_DIR = os.path.join(HERE, "recordings")
DICT = cv2.aruco.DICT_4X4_50
ROBOT_ID = 0
MARKER_MM = 40.0          # the black square, printed at 100 %
PREVIEW_AT = (40, 40)     # where the preview window opens, in screen pixels


def make_marker(path, mm=MARKER_MM, dpi=300):
    px = int(round(mm / 25.4 * dpi))
    m = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(DICT), ROBOT_ID, px)
    b = px // 4                                        # white margin all round: the detector needs it
    img = cv2.copyMakeBorder(m, b * 4, b, b, b, cv2.BORDER_CONSTANT, value=255)
    cx = img.shape[1] // 2                             # above it, well clear: an arrow the way the robot walks
    cv2.arrowedLine(img, (cx, b * 5 // 2), (cx, b // 2), 0, max(2, px // 40), tipLength=0.45)
    cv2.imwrite(path, img, [cv2.IMWRITE_PNG_COMPRESSION, 9])
    # tell Windows' photo printing the size: 300 dpi
    try:
        from PIL import Image
        Image.open(path).save(path, dpi=(dpi, dpi))
    except ImportError:
        pass
    print(f"{path}: print at 100 % (actual size). The black square must come out {mm:.0f} mm across: measure it, "
          f"and if it doesn't, pass --marker-mm with what it measures.")


class Tracker:
    def __init__(self, marker_mm, mirror):
        self.det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(DICT), cv2.aruco.DetectorParameters())
        self.marker_mm, self.mirror = marker_mm, mirror
        self.rows = []            # t, x_mm, y_mm, heading_deg (unwrapped, + = left)
        self.scale = None         # px per mm, from the marker's own size
        self.last_h = None
        self.turns = 0.0

    def see(self, t, frame):
        if self.mirror:
            frame = cv2.flip(frame, 1)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        corners, ids, _ = self.det.detectMarkers(gray)
        if ids is None or ROBOT_ID not in ids.flatten():
            return frame, None
        c = corners[list(ids.flatten()).index(ROBOT_ID)][0]   # top-left, top-right, bottom-right, bottom-left
        side = np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)])
        self.scale = side / self.marker_mm if self.scale is None else 0.95 * self.scale + 0.05 * side / self.marker_mm
        centre = c.mean(axis=0)
        up = (c[0] + c[1]) / 2 - (c[3] + c[2]) / 2                 # the marker's top edge: the robot's forward
        h = math.degrees(math.atan2(-up[1], up[0]))                 # picture y points down: + is anticlockwise = left
        if self.last_h is not None:
            d = h - self.last_h
            self.turns += -360 if d > 180 else 360 if d < -180 else 0
        self.last_h = h
        x, y = centre[0] / self.scale, -centre[1] / self.scale     # mm, y up the picture
        self.rows.append((t, x, y, h + self.turns))
        cv2.aruco.drawDetectedMarkers(frame, [c[None]], np.array([[ROBOT_ID]]))
        tip = centre + up * 0.9
        cv2.arrowedLine(frame, tuple(int(v) for v in centre), tuple(int(v) for v in tip), (0, 200, 255), 3, tipLength=0.3)
        return frame, self.rows[-1]

    def draw_trail(self, frame):
        if self.scale and len(self.rows) > 1:
            pts = np.array([[r[1] * self.scale, -r[2] * self.scale] for r in self.rows[-2000:]], np.int32)
            cv2.polylines(frame, [pts], False, (60, 220, 60), 2)

    def summary(self):
        if len(self.rows) < 2:
            return "never saw the marker (id 0): is it in the picture, flat, and lit?"
        t0, x0, y0, h0 = self.rows[0]
        t1, x1, y1, h1 = self.rows[-1]
        a = math.radians(h0)
        dx, dy = x1 - x0, y1 - y0
        fwd = dx * math.cos(a) + dy * math.sin(a)
        side = -dx * math.sin(a) + dy * math.cos(a)                 # + = to its left
        return (f"{len(self.rows)} sightings over {t1 - t0:.1f} s: {fwd:+.0f} mm forward, {side:+.0f} mm sideways "
                f"(+ = left), turned {h1 - h0:+.1f} deg (+ = left)")

    def save(self, path):
        with open(path, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["t_s", "x_mm", "y_mm", "heading_deg"])
            t0 = self.rows[0][0] if self.rows else 0
            for t, x, y, h in self.rows:
                w.writerow([f"{t - t0:.3f}", f"{x:.1f}", f"{y:.1f}", f"{h:.2f}"])


def list_cameras():
    for i in range(6):
        cap = cv2.VideoCapture(i, cv2.CAP_MSMF)
        if not cap.isOpened():
            continue
        ok = False
        for _ in range(15):
            ok, f = cap.read()
            if ok:
                break
            time.sleep(0.05)
        print(f"camera {i}: " + (f"pictures, {f.shape[1]} x {f.shape[0]}" if ok else
                                 "opens but gives no pictures (another program, OBS?, has it)"))
        cap.release()


def run(source, tr, live, show):
    cap = cv2.VideoCapture(source, cv2.CAP_MSMF) if live else cv2.VideoCapture(source)
    if not cap.isOpened():
        sys.exit(f"can't open {source}")
    if live:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30
    n, misses, t_start = 0, 0, time.monotonic()
    win = "overhead track (q ends)"
    if show:
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win, 1280, 720)
        cv2.moveWindow(win, *PREVIEW_AT)
    while True:
        ok, frame = cap.read()
        if not ok:
            misses += 1
            if not live or misses > 30:
                if live and n == 0:
                    print("no pictures from that camera: another program (OBS?) has it. Record in OBS and use "
                          "--video, or start OBS's Virtual Camera (see --list)")
                break
            continue
        t = time.monotonic() - t_start if live else n / fps
        n += 1
        frame, seen = tr.see(t, frame)
        if show:
            tr.draw_trail(frame)
            if seen:
                cv2.putText(frame, f"heading {seen[3] - tr.rows[0][3]:+.1f} deg", (20, 40), cv2.FONT_HERSHEY_SIMPLEX,
                            1.1, (0, 200, 255), 2)
            cv2.imshow(win, frame)
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break
    cap.release()
    if show:
        cv2.destroyAllWindows()
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--make-marker", action="store_true")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--camera", type=int)
    ap.add_argument("--video")
    ap.add_argument("--marker-mm", type=float, default=MARKER_MM, help="the printed black square, mm")
    ap.add_argument("--mirror", action="store_true", help="the picture is mirrored")
    ap.add_argument("--no-window", action="store_true", help="no preview (a video file only)")
    a = ap.parse_args()
    if a.make_marker:
        make_marker(os.path.join(HERE, "marker_robot.png"), a.marker_mm)
        return
    if a.list:
        list_cameras()
        return
    if a.camera is None and not a.video:
        sys.exit("--camera N or --video FILE (or --make-marker, --list)")
    tr = Tracker(a.marker_mm, a.mirror)
    frames = run(a.video if a.video else a.camera, tr, a.video is None, not a.no_window)
    print(f"{frames} pictures. " + tr.summary())
    if tr.rows:
        os.makedirs(REC_DIR, exist_ok=True)
        path = os.path.join(REC_DIR, time.strftime("overhead_%Y%m%d_%H%M%S.csv"))
        tr.save(path)
        print(f"track: {path}")


if __name__ == "__main__":
    main()
