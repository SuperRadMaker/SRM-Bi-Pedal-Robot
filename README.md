# SRM Bi-Pedal Robot

A small 3D printed biped from [Super Rad Maker](https://superradmaker.com). Six SG90 micro servos give each leg
hip and knee pitch plus ankle roll, an ESP32-S3 runs the show, and an MPU-6050 tells it which way it is leaning.

**Full build tutorial, with the parts and the assembled robot in 3D you can rotate:**
https://superradmaker.com/tutorials/bipedal-robot/

![The assembled robot](images/assembled.jpg)

## What's in this repo

| Folder | What it holds |
|--------|---------------|
| [`firmware/`](firmware/) | PlatformIO project for the ESP32-S3. Servo driver with speed limits and joint guards, calibration kept in flash, IMU, two gaits with gyro heading hold, serial command interface. Its [README](firmware/README.md) is the full flashing and calibration guide. |
| [`stl/`](stl/) | Every printed part, already in print orientation. |
| [`step/`](step/) | The same parts as STEP files for any CAD program, plus the full assembly and the SG90 model used to fit them. |
| [`panel/`](panel/) | **Biped Suite**, the desktop panel: calibrate the servos and the IMU, level the stance, pose, record, export a MuJoCo sim of your robot, and walk it over USB or WiFi. Its [README](panel/README.md) has the WiFi setup. |
| [`cad/`](cad/) | The parametric CAD in Python ([build123d](https://github.com/gumyr/build123d)). Every part comes from the numbers in `params.py`; change one, run `cad/build.py`, and every STL and STEP file is rebuilt and fit-checked. See its [README](cad/README.md). |
| [`images/`](images/) | Renders of the assembly, the print plate and the details. |

The firmware has **no WiFi names, passwords or keys in it**. WiFi is optional and off until you give it your own
network over the serial port; it is stored in the board's flash, never in the source.

## Status

It stands, shuffles and rocks, and holds its heading with the gyro. The feet slide more than they lift, so it walks
best on a smooth table. It's a work in progress, and improvements are welcome.

## Bill of materials

| Part | Qty | Notes |
|------|-----|-------|
| SG90 9 g micro servo | 6 | TowerPro or a clone. Print `spline_test.stl` first: clone splines differ. |
| ESP32-S3 N16R8 dev board | 1 | 16 MB flash, 8 MB PSRAM, native USB port. |
| MPU-6050 IMU (GY-521 board) | 1 | The rock gait and the heading hold need it. |
| 3.7 V LiPo, 2000 mAh | 1 | 67.5 x 35.5 x 10.5 mm fits the battery frame. |
| USB-C LiPo charge and 5 V boost board | 1 | About 25 x 16 mm, rated 2 A. |
| 50 x 70 mm protoboard | 1 | Mounting holes 66 x 46.4 mm apart. |
| Electrolytic capacitor, 470 to 1000 uF, 10 V+ | 1 | Across the servo rail, so the ESP32 doesn't brown out. |
| M3 x 8 screws | 14 | 8 hold the hip brackets to the deck, 6 are joint pivots (button heads for the pivots, countersunk for the four bracket screws under the battery). |
| M2 x 5 self-tapping screws | 16 | 12 fix the printed horns to the legs, 4 hold the protoboard. |
| M2 x 10 screws and M2 washers | 4 + 4 | Hold the riser tray onto its posts. |
| Header pins, hook-up wire | - | Six 3-pin servo headers, power and I2C. |
| PLA or PETG filament | 1 spool | Any colour. |

## Printing

PLA or PETG, 0.2 mm layers, 3 walls, 30 percent infill, no supports. If a fit is off for your servos, the
[CAD README](cad/README.md#adjusting-to-your-parts) says which number to change. Print the horns on their own at 0.12 mm layers
or finer with 100 percent infill and slow outer walls. A 180 x 185 mm bed takes the whole robot on one plate
(`biped_all_parts.stl`).

| File | Qty | Notes |
|------|-----|-------|
| `spline_test.stl` | 1 | Print this first. Six sockets from 5.3 to 5.8 mm; the horns are cut at 5.6 mm. |
| `deck.stl` | 1 | 80 x 92 x 3 mm. |
| `hip_L.stl`, `hip_R.stl` | 1 each | Top plate on the bed. |
| `thigh.stl` | 2 | The same part fits both legs. |
| `shin_L.stl`, `shin_R.stl` | 1 each | Hold the knee and ankle servos. |
| `foot_L.stl`, `foot_R.stl` | 1 each | 80 x 41 mm soles. |
| `horn.stl` or `horns_x6.stl` | 6 | Printed servo horns. |
| `riser_set.stl` | 1 | Tray and four posts (also as `riser_tray.stl` and `riser_post.stl`). |
| `battery_frame.stl` | 1 | Upside down, nubs up. |

## Wiring

| Connection | ESP32-S3 GPIO |
|------------|---------------|
| Left hip / knee / ankle servo | 4 / 5 / 6 |
| Right hip / knee / ankle servo | 7 / 15 / 16 |
| MPU-6050 SDA / SCL | 8 / 9 (VCC to 3V3, AD0 to GND) |

The servos run from the boost board's 5 V output, never from the ESP32's 3V3 pin, with every ground joined. The
tutorial covers the power wiring and the pins to stay away from on the S3.

## Firmware quick start

1. Install [VS Code](https://code.visualstudio.com/) with the PlatformIO extension, or the `pio` command line.
2. Open the `firmware/` folder and upload the `suite` environment over the board's native USB port:
   `pio run -e suite -t upload`
3. Open a serial monitor at 115200 baud and type `help`, or start the panel: `python panel/biped_suite.py`.
4. **Calibrate before trusting any movement.** The trims compiled in come from the original robot and won't fit
   yours: run `unok`, zero the trims and follow the calibration steps in [`firmware/README.md`](firmware/README.md),
   or work through the panel's pages in order.

Lift the robot off the table the first time you power the servos.

## Put your robot on WiFi

The robot walks better without a USB cable tugging on it, so it can join your WiFi. You need USB once, to give it
your network:

- **With the panel:** on the Board page press **Set up WiFi...**, type your network's name and password, then unplug
  the cable. The panel carries on over WiFi. Step by step: [panel/README.md](panel/README.md#put-your-robot-on-wifi).
- **With a serial monitor:** turn the name and password into hex and send `wifi set <name hex> <password hex>`.
  Step by step: [firmware/README.md](firmware/README.md#using-wifi).

It has to be a **2.4 GHz** network (the ESP32-S3 has no 5 GHz). The board keeps the network in its own flash and
rejoins at every power-up; `wifi forget` (or the panel's **Forget WiFi**) erases it. There's no login on the robot's
port, so use a network you trust.

![The Biped Suite panel](images/panel_walk.png)

## License

Everything in this repository (the firmware, the panel, the CAD source, the STL and STEP models and the images) is open source under the
[MIT License](LICENSE). Build it, change it and share it, commercially or not; just keep the license notice with it.
