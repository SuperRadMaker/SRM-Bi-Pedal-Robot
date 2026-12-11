# Biped Suite

A desktop panel for the robot: calibrate all six servos and the MPU-6050 on one screen, stand it up and
level it, drive and record poses, export a MuJoCo model of your robot, and walk it, over USB or over
WiFi with no cable pulling on it. It talks to the firmware in [`../firmware`](../firmware) and can flash it
too.

![The Board page](../images/panel_board.png)

## Install

Python 3.13 (what it was tested with), then from the repository root:

```bash
python -m pip install -r panel/requirements.txt
```

Only `pyserial` is needed for the panel itself. `mujoco` and `numpy` add the sim, `matplotlib` the walk
comparisons and `opencv-python` the overhead camera. To flash from the panel, install PlatformIO as the
[firmware README](../firmware/README.md) says.

It was built and tested on Windows 11. It's plain Python and Tkinter, so it should run on macOS and
Linux too, but that hasn't been tested.

## Start it

```bash
python panel/biped_suite.py            # or double-click "Biped Suite.bat" (Windows, uses the py launcher's Python 3.13)
python panel/biped_suite.py --demo     # no robot needed: a pretend board
```

**Try `--demo` first.** It runs every page against a pretend board (`fake_board.py`) with made-up horn
errors that make the body lean, so you can learn the panel before the robot is built.

With the robot plugged in, the panel finds an ESP32-S3 on its native USB port by itself. It never opens a
USB serial chip (CH340, CP210x and the like) on a guess, because 3D printers use the same chips: name it as
the robot on the Board page (**USB port...**). If UltiMaker Cura is installed, the panel also skips the port
Cura last found a printer on.

**STOP** (or Esc, or Space) makes all six servos limp at once, from any page, and so does closing the
window.

## Put your robot on WiFi

The USB cable tugs on a small robot and spoils a walk, so everything the panel does works over WiFi too.
You need the board on USB **once** to give it your network.

1. Flash the firmware and plug the board in by USB. The Board page should show it connected.
2. On the Board page, press **Set up WiFi...** and type your network's name and password.
   - **2.4 GHz only.** The ESP32-S3 has no 5 GHz radio. If your router has one name for both bands
     that's usually fine; a 5 GHz-only network won't work.
   - The password is 8 to 63 characters, or leave it empty for an open network.
3. The board saves it in its own flash and joins. The **WiFi** line on the Board page turns green with
   the board's address and signal strength. From now on it joins by itself at every power-up.
4. Unplug the USB cable and run the robot from its battery. The panel carries on over WiFi within a
   second or two, and the robot keeps doing what it was doing.

**Connect over** on the Board page picks the link: *USB if it's plugged in, otherwise WiFi* (the default),
*USB only*, or *WiFi only*. **Forget WiFi** erases the network from the board and turns WiFi off.

How the panel finds the robot: the board listens on TCP port 3333 and answers a `biped?` on UDP port 3334,
so the panel finds it even if your router gives it a new address. The first time it searches, Windows may
ask whether Python may use the network: **allow private networks**, or the panel can't find the robot.

Flashing works over WiFi too, once the board has this firmware on it: **Flash the suite firmware** builds
it and sends it to the board, which goes limp (hold it or lay it down), checks the image and restarts into
it. Your calibration and WiFi settings are kept.

**Your network details stay private.** The panel never shows, logs or saves your WiFi password: it goes
from the box straight to the board's flash. The network name and the robot's address show as dots
everywhere in the panel, handy if you stream or record your screen. The eye icon next to the connection
line shows them (it turns amber), and pressing it again hides them.

**If it won't join:** the Board page says *can't join (still trying)*. Check it's a 2.4 GHz network and the
password is right. Guest networks often keep devices from seeing each other, which stops the panel from
reaching the robot even when it has joined: use your main network.

**Be aware:** there's no login on port 3333. Anyone on the same network can move the robot, and the board
keeps the WiFi password unencrypted in its flash. Use a network you trust, and **Forget WiFi** before you
give the board away.

No panel? The firmware takes the same setup as a serial command: see
[Using WiFi](../firmware/README.md#using-wifi) in the firmware README.

## The pages, in order

1. **Board**: the USB or WiFi link, the firmware, the MPU's wires and chip, the last restart (a brownout
   shows here), WiFi setup and flashing.
2. **Legs**: centre all six with the horns off, fit each horn as straight as the spline allows, then line
   every joint up with the trim buttons, or move it there and press *Set as centre*. Test each joint's
   direction: *It's right*, or *Reverse it* and test again. *Save to board* when done.
3. **Gyro**: two seconds of standing still. The board also does this by itself at every power-up.
4. **Accel**: the six-side accelerometer calibration.
5. **Mounting**: which way the MPU board sits in the robot: capture it with the deck level, then tipped
   forward.
6. **Stand**: stand, let go, read the lean. *Level pitch with the hips* (or knees) and *Level roll with the
   ankles* put the lean into the trims. Repeat until it's level, then save on the Legs page.
7. **Pose**: drive all six, keep poses by name, and record what the robot does (joint angles, targets and
   the IMU, 25 times a second) to `recordings/`.
8. **Export**: writes `biped_calibration.json` and builds the MuJoCo model of your robot in `sim/`.
9. **Walk**: two gaits, run by the board's walker:
   - **Shuffle**: lean over one foot with both ankles, swing the free leg, put it down, swap.
   - **Rock**: rock from side to side and swing the legs with the rock.
   - **Heading hold** (on by default): the gyro keeps the robot on the heading it started on, and the
     board remembers the steer between walks.
   - *Walk it in the sim first* runs the same walker on the sim with your settings. *Compare today's
     walks* charts how far each walk drifted.

*Stop walking* puts the robot back to standing. If it leans past 30 degrees of roll or 40 of pitch, the
board lets all six go limp. A walk the panel started also stops by itself if the panel goes quiet for 2
seconds, so a dropped WiFi never leaves it walking blind.

## Walk plans

A walk plan is a test laid out as steps, one button a step, for when you're comparing settings. Put a
`walk_plan.json` next to `biped_suite.py` and a card appears on the Walk page:

```json
{"name": "Robot checks", "before": "said before every walk",
 "base": {"gait": "shuffle", "steps": 15, "lean": 12, "swing": 20, "hold": 150, "speed": 120,
          "rsteps": 10, "rswing": 30, "tilt": 11, "freq": 1.3, "lift": 0, "steer_mode": "hold"},
 "steps": [{"do": "still", "seconds": 10, "why": "the gyro's own drift"},
           {"why": "a walk with the base settings"},
           {"do": "restart"},
           {"gait": "rock", "steer_mode": "fixed", "fixed": {"steer": 1, "lever": "time"}}]}
```

## The overhead camera (optional)

`overhead_track.py` measures a walk from above: the robot's real path and how much it turned. Print
`marker_robot.png` at 100 % (the black square is 40 mm) and tape it flat on top of the robot, arrow
forward. Then:

```bash
python panel/overhead_track.py --video walk.mp4     # a walk you filmed from above
python panel/overhead_track.py --camera 0           # live (--list shows the cameras)
```

## Files

| File | What it is |
|------|------------|
| `biped_suite.py` | The panel |
| `fake_board.py` | The demo board (`--tcp` puts it on 127.0.0.1:3333, like a board on WiFi); it walks with `sim/walker.py` |
| `walk_report.py` | *Compare today's walks*: `python panel/walk_report.py`, `--day 20261210`, `--last 12`, `--all` |
| `overhead_track.py`, `marker_robot.png` | The overhead camera |
| `sim/` | The MuJoCo model and a training environment: see [`sim/README.md`](sim/README.md) |
| `Biped Suite.bat`, `biped_suite.ico` | A double-click launcher for Windows |

The panel writes these next to itself as you use it. They're your robot's own, so git ignores them:
`biped_calibration.json` (the export), `poses.json`, `suite_state.json` (the panel's settings, including
the robot's last WiFi address, never the password), `walk_plan.json` and `recordings/`.
