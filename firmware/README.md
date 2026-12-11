# Biped firmware

Firmware for a small biped robot with six SG90 servos (hip, knee and ankle-roll in each leg) and an
MPU-6050 motion sensor, running on an ESP32-S3 (N16R8 board). It drives the servos, keeps their
calibration in flash, reads the lean of the body from the MPU-6050, and walks with two gaits:

- the shuffle: lean over one foot with both ankles, swing the other leg forward, put it down, swap;
- the rock: roll side to side on the ankles and swing the legs with the rock, optionally lifting the
  free foot.

Both gaits use the gyro to hold their heading. Everything is controlled by text commands over USB
serial (or over WiFi, see below). No PC software is needed: a serial monitor is enough. The desktop
panel in [`../panel`](../panel) (Biped Suite) does all of it with buttons; this firmware speaks to it with
extra lines starting with `@`, which a plain serial monitor never sees unless you type `ui on`.

Calibration values compiled into this firmware (servo trims in `src/servos.cpp`, IMU offsets and
mounting in `src/imu.cpp`) and the gait numbers in `src/walk.cpp` come from the author's own robot.
They are not secrets, but they will not fit your build. Calibrate your own robot (see below) before
trusting any movement.

## Hardware

| Part | Notes |
|------|-------|
| Board | ESP32-S3 N16R8 dev board (Freenove-style S3 CAM board). Use the board's native USB port. |
| Servos | 6 x SG90 (or 9 g clones), signal at 50 Hz, 600 to 2400 us pulse limits |
| IMU | MPU-6050 on a GY-521 board, I2C at 400 kHz, address 0x68 (AD0 to GND) or 0x69 |
| Servo supply | Separate 5 V supply, with its ground joined to the ESP32's ground |

### Pins (ESP32-S3, the `suite` environment)

| Function | GPIO |
|----------|------|
| Left hip (lh) | 4 |
| Left knee (lk) | 5 |
| Left ankle (la) | 6 |
| Right hip (rh) | 7 |
| Right knee (rk) | 15 |
| Right ankle (ra) | 16 |
| MPU-6050 SDA | 8 |
| MPU-6050 SCL | 9 |

Servo wiring: signal to the GPIO above, red to the 5 V servo supply, brown to ground. MPU-6050:
VCC to 3V3 (not 5 V), GND, SDA, SCL, AD0 to GND. The S3's camera socket uses all eight of these
pins, so the camera cannot be used with the servos connected.

### Pins (ESP32-WROVER-B, the `wrover` environment)

An alternative build for the Freenove ESP32-WROVER-DEV. It compiles and was briefly tried; the
author's robot stays on the S3. Serial speed is 460800 baud on this board.

| Function | GPIO |
|----------|------|
| lh, lk, la | 32, 33, 25 |
| rh, rk, ra | 26, 27, 13 |
| SDA, SCL | 21, 22 |

GPIO 25, 26, 27, 21 and 22 also go to that board's camera socket: keep the camera ribbon out.

## Joint names and directions

Angles are in degrees, 0 is standing straight.

| Joint | Positive angle |
|-------|----------------|
| hip (lh, rh) | swings the thigh forward |
| knee (lk, rk) | folds the shin back |
| ankle (la, ra) | rolls the sole outward, away from the other leg |

On a planted leg keep knee equal to hip, so the shin stays upright and the foot flat. The pulse
sent to a servo is `1500 us + trim + direction * gain * angle`. The left leg is wired as the
mirror of the right (direction -1 against +1).

## Build and flash

Install [PlatformIO](https://platformio.org/) (the VS Code extension or the `pio` command line).
In this folder:

    pio run -e suite                     build only
    pio run -e suite -t upload           build and flash
    pio device monitor                   serial monitor at 115200 baud

PlatformIO normally finds the board's port by itself. If it picks the wrong one (you have other USB
serial devices plugged in), name it:

    pio run -e suite -t upload --upload-port COM3
    pio device monitor --port COM3

(`COM3` is only an example: use your board's port, `/dev/ttyACM0` or similar on Linux.) If the
board is not recognised for the first upload, hold BOOT, tap RESET, release BOOT, and upload again.

The `wrover` environment has no default port on purpose: always pass `--upload-port` and
`--port` for it.

The serial monitor settings in `platformio.ini` keep DTR and RTS low, because opening the S3's
native USB port with them high resets the board. Typing is sent on Enter. A line may be at most
255 characters.

No WiFi name, password, key or address is compiled in. WiFi credentials are stored at runtime in
the board's flash, set with the `wifi set` command below.

## Power-up

Every servo stays limp (no signal) at power-up and stays that way until you send a movement
command. While the board starts, it measures the gyro's resting offset for about 2 seconds, so keep
the robot still and do not touch it while powering on. Then it prints the command list and
`all servos limp`.

Servos are never all started at once: when several are asked to move, they power up one at a time,
300 ms apart, so the supply is not hit by a surge.

## Joint safety limits

Each joint is held inside a range, and joints are held to a smaller "safe" range until their
direction has been confirmed with `ok`:

| Joint | Full range (direction confirmed) | Safe range (direction unconfirmed) |
|-------|-----------------------------------|-------------------------------------|
| hip | -38 to +60 | -30 to +30 |
| knee | -38 to +85 | -30 to +30 |
| ankle | -18 to +25 | -12 to +12 |

The safe range is small enough that a joint whose direction is wrong, or whose horn is one spline
tooth off, still cannot hit its stops. Commands past a limit are clipped and say so ("held to its
limit"). On top of that:

- Fold guard: knee minus hip may not exceed 85 degrees, or the foot goes into the ground. While a
  direction is unconfirmed, the guard assumes the worst case. A joint stopped by the guard says so.
- Trims are limited to +/-200 us, gain to 7 to 13 us per degree, pulses to 600 to 2400 us.
- Speed is limited to 10 to 120 degrees per second (default 60).
- During a walk, if the body tips more than 30 degrees sideways or 40 degrees forward or back, all
  servos are cut (limp) and the walk ends with `walk fell`.
- `bench on` removes the guards and widens every limit to +/-60. Use it only on servos that are
  not mounted in the legs.

Important: the calibration compiled into the firmware belongs to the author's robot and marks all
six directions as already confirmed. On a fresh board you therefore start with the full range and
with trims that are not yours. The first-power-up steps below begin by putting every joint back to
the safe range and zero trim. Do that before the first movement.

## Serial commands

Open a serial monitor at 115200 baud (460800 on the WROVER build). Commands are typed on one line
and sent with Enter. Words are separated by spaces. `help` prints a summary.

Joint names are `lh lk la rh rk ra`. Where a command takes a group it accepts `l` (left leg),
`r` (right leg), `all`, or one joint name; if the group is left out, all six are used.

### Movement

| Command | What it does |
|---------|--------------|
| `c` | Centre: all six joints go to 0 (and are powered up one at a time). |
| `c l`, `c r`, `c lh` | Centre one leg or one joint. |
| `lh 20` | Move one joint to an angle (`lh lk la rh rk ra`). Clipped to the joint's limit. |
| `pose 0 0 0 0 0 0` | All six at once, in the order lh lk la rh rk ra. |
| `lean 12` | Roll both ankles so the body leans over the left foot (la = +12, ra = -12). Negative leans over the right foot. Limited to +/-25. |
| `speed 60` | Movement speed in degrees per second, 10 to 120. Default 60. |
| `s` | Stop and hold: every joint stays where it is, and any test, sweep or walk ends. |
| `x` | Cut the signal to all six servos (limp). The robot may fall. |

### Tests

| Command | What it does |
|---------|--------------|
| `test`, `test l`, `test r`, `test lh` | Direction test. For each joint, one at a time: +20 (hip), +25 (knee) or +12 (ankle), back to 0, the negative side (-20, -15, -12), back to 0. It prints what the joint should do ("thigh swings FORWARD", "shin folds BACK", "sole rolls OUTWARD"). Stays inside the safe range. Hold the robot off the ground. |
| `leg l`, `leg r` | A slow step in the air with one leg: lift, reach, stand, push off, lean, stand. Hold the robot up or lay it down. |
| `sweep 30` | Sweep all joints together, 30 degrees each way (then centre). Clipped to each joint's range. |
| `sweep l 30`, `sweep r 30`, `sweep lh 30` | The same for one leg or one joint. |
| `check` | Measure the pulses actually appearing on each servo pin (width and period). Only works for powered joints. |
| `show` | Print for each joint: GPIO, on or limp, angle, trim, gain, direction, pulse, range, plus the speed, whether the calibration is changed but unsaved, and the IMU line. |

### Servo calibration

| Command | What it does |
|---------|--------------|
| `trim lh -30` | Shift a joint's centre by this many microseconds (+/-200). A powered joint moves at once. About 10 us is one degree. |
| `zero`, `zero l`, `zero lh` | Where the joint is now becomes its 0: the trim takes the current pulse, nothing moves. Only for powered joints (a limp one is left alone). Warns if the trim limit was hit (refit the horn one spline tooth over). |
| `gain lh 10.5` | Microseconds per degree for a joint, 7 to 13. SG90s are about 10. |
| `flip lh` | Reverse a joint's direction. It also takes away its confirmation (back to the safe range) and sends it to 0. Follow with `test lh`. |
| `ok lh` | The direction is right: unlock the full range. |
| `unok lh` | Not sure of the direction: back to the safe range. |
| `save` | Keep directions, trims, gains and confirmations in flash. Loaded at every power-up. |
| `forget` | Delete the saved servo calibration and go back to the compiled-in defaults (which are the author's robot's). |
| `bench on`, `bench off` | Loose servos only: limits +/-60 and guards off. Always off after a restart. Walking is refused in bench mode. |

### Walking

| Command | What it does |
|---------|--------------|
| `walk 6` | The shuffle, 6 steps (1 to 40). The robot stands up, stands still for half a second while the gyro's drift is measured, then walks. |
| `walk 6 12 20 150` | The same with all numbers: steps, lean in degrees (3 to 18, default 12), swing in degrees (4 to 40, default 20), hold in ms on each pose (0 to 1000, default 150). Speed sets the pace. |
| `rock 10` | Rock side to side and step: 10 steps (1 to 40). Needs the MPU-6050, since every rock is sized from the measured lean. |
| `rock 10 30 9 1.3 0` | The same with all numbers: steps, swing (0 to 40, default 30), tilt in degrees (4 to 14, default 9), rocks per second (0.6 to 2.0, default 1.3), lift (0 to 25, default 0; above 0 the free foot is lifted). |
| `heading on`, `heading off` | The gyro steers every walk to keep its heading (on at every power-up). Without an MPU a walk runs without it. |
| `heading` | Print the heading setting, learned steer and usage. |
| `heading reset` | Forget the steer the last walks learned. Each walk starts from where the last one ended, and this is kept in flash so a restart does not forget it. Use it when you change floor or surface. |
| `heading rocksign 1`, `heading rocksign -1` | Which way the rock steers (-1 is the default, until a restart). |
| `heading fixed 1 hips` | A test: every walk uses a fixed steer (-2 to 2) through `both`, `ankles`, `hips` or `time`, with no hold. `heading on` or `off` ends it, as does `heading fixed off`. |
| `heading still 10` | Stand still for that many seconds (1 to 120) and report how far the gyro's heading crept. The robot must not move. |

Any other servo command (`s`, `c`, `x`, a joint angle and so on) takes the servos back from a walk,
and the walk ends. A walk is refused while an IMU calibration or the still test is running.

### IMU (MPU-6050)

| Command | What it does |
|---------|--------------|
| `imu` | Print the chip, where each calibration came from, and the current lean (pitch and roll). |
| `imu on`, `imu off` | Print the lean 10 times a second, or stop. Pitch + is leaning forward, roll + is leaning left. |
| `cal` | Gyro calibration: keep the robot still for 2 seconds. If the robot moved, the old offsets are kept and it says so. |
| `cal save` | Keep the gyro offsets from the last finished calibration in flash. They are used when the power-up calibration fails. |
| `acal` | Six-side accelerometer calibration: put the board on each of its six sides in any order, still for a second each. It reports each side as it is taken and saves the result to flash after the sixth. `stop` gives up and changes nothing. |
| `acal clear` | Forget the saved accelerometer calibration. |
| `stop` | Abort a running IMU calibration (`acal`, `cal` or `avg`). |
| `avg` | One second of the accelerometer averaged, in g. |
| `mount set a b c d e f g h i` | How the MPU board sits in the robot: three rows of three numbers, the robot's forward, left and up directions written in the board's axes. The rows must be unit length, at right angles, and not a mirror image. Saved to flash. |
| `mount clear` | Forget the mounting: forward, left and up become the board's X, Y and Z until the next restart, when the compiled-in mounting is used again. |

### WiFi and other

| Command | What it does |
|---------|--------------|
| `wifi` | State of the WiFi link, the network name and the address, if it has joined. |
| `wifi set <name hex> <password hex>` | Join a 2.4 GHz network. Name and password are given as hex strings so spaces and symbols get through (see below). Use `-` as the password for an open network. The password must be at least 8 characters. Stored in flash. |
| `wifi forget` | Forget the network and turn WiFi off. |
| `ota arm` | Make all servos limp and let one firmware in over WiFi on TCP port 3335 for 60 seconds, then restart into it. The board prints a one-time token for this only when a panel has said `ui on`, so in practice this is the Biped Suite panel's **Flash** button over WiFi; by hand, flash over USB instead. Refused during a walk. |
| `help`, `h`, `?` | Print the command summary. |
| `state` | Print the full `@` state report. |
| `ui on`, `ui off` | Turn the machine-readable `@` lines on or off, for a desktop panel. `@live` lines come 25 times a second, so a person typing at a serial monitor will not want this. It switches itself off after 5 seconds without hearing from the panel (`ping`). |
| `ping`, `rate 25` | Used by a panel (keep-alive, and the `@live` rate, 5 to 100 per second). |

Unknown input prints `unknown command` and does nothing. A command with the wrong arguments prints
a usage line.

### Using WiFi

The board does not need USB once it knows a network. The easiest way to give it one is the panel's
**Set up WiFi...** button ([panel/README.md](../panel/README.md#put-your-robot-on-wifi)). By hand: over USB,
convert the network name and password to hex and send them. It must be a 2.4 GHz network, and the
password 8 to 63 characters:

    python -c "print('MyNetwork'.encode().hex())"
    python -c "print('MyPassword'.encode().hex())"
    wifi set 4d794e6574776f726b 4d7950617373776f7264

When it joins it prints `wifi: on "name" at <address>`. It then listens on TCP port 3333 for the
same command lines (for example `nc <address> 3333`) and answers a UDP `biped?` packet on port 3334
with its address. A walk started by a desktop panel (`ui on`) stops by itself if the panel falls silent for
2 seconds.

Be aware that there is no login on port 3333: anyone on the same network can move the robot, and
the network password is kept unencrypted in the board's flash. Use a network you trust, and do
`wifi forget` before giving the board away.

## First power-up, calibration and walking

Do this in order. Keep a hand on the robot, and keep `x` (limp) and `s` (hold) in mind: they work
at any moment, including during a test or a walk. Do all of this with the legs off the ground until
the walking step.

1. **Power on and read the log.** Power the servo supply and the board, keep the robot still, and open the
   monitor. You should see `imu: MPU-6050 at 0x68 ...`, the pitch and roll, and `all servos limp`. If
   it says no MPU-6050 was found, check 3V3, GND, SDA, SCL and AD0, and type `imu`.

2. **Make the firmware yours: safe range and zero trim.** The compiled defaults are the author's.
   Send:

        unok lh
        unok lk
        unok la
        unok rh
        unok rk
        unok ra
        trim lh 0
        trim lk 0
        trim la 0
        trim rh 0
        trim rk 0
        trim ra 0
        show

   Every joint should now show `(until ok)` and a trim of 0.

3. **Centre the servos before fitting horns.** Send `c`. Each servo moves to 1500 us, the middle of
   its travel, one after another. Power off, then fit the horns so the legs are straight (hip and knee at 0, the foot
   flat, the ankles level). A horn can only be placed in steps of one spline tooth (about 17 degrees), so the rest is
   trimmed in step 5. Power on again and send `c` to see the result.

4. **Confirm the directions.** Hold the robot so its feet are off the ground. Send `test l`, then
   `test r`. For each joint it prints what it expects (for example `left hip thigh swings FORWARD`) and
   moves it there. If a joint moves the opposite way, send `flip lh` and then `test lh` until it
   is right. When a joint is right, send `ok lh`. A joint stays in the safe range until you do.
   When all six are right, check that nothing touches: `sweep 15`.

5. **Trim until the robot is straight.** Send `c`. With the robot held upright, nudge each joint
   with `trim lh 20`, `trim lk -15` and so on (microseconds, about 10 per degree) until the thighs and shins are
   vertical and the feet flat. Send `show` to read the values back. When a joint is straight, you can also
   use `zero lh` to make its present position the 0. Then:

        save

   If a trim hits the 200 us limit, the horn is a tooth out: refit it. Optionally measure and set
   `gain` per joint, if one covers too much or too little angle.

6. **IMU calibration.** With the MPU-6050 firmly mounted, do these in order:

   a. `acal`, then set the board on each of its six faces, still for a second each, until it says `6 of 6`
      and PASS. This is easier with the board unscrewed from the robot, but it must be repeated if
      you move the chip on its board.

   b. `mount set ...`: tell the firmware how the board sits. The rows are the robot's forward, left
      and up directions in board axes. As an example, a board with its +Y pointing to the front of the
      robot, +X to the robot's right and +Z up is `mount set 0 1 0 -1 0 0 0 0 1`; a board whose X points forward
      and Y to the left is `mount set 1 0 0 0 1 0 0 0 1`. The firmware's built-in mounting is the
      author's and will not match yours.

   c. Stand the robot still and level, and send `cal`, then `cal save`.

   d. Check with `imu on`: with the robot held upright, pitch and roll should be near 0. Tilt it
      forward, and pitch should go positive. Tilt it to its left, and roll should go positive. If a sign is
      wrong, the mount rows are wrong. `imu off` stops the stream.

7. **Stand.** Put the robot on the floor, supporting it lightly. Send `speed 40` and then `c`. `s` holds it where
   it is, `x` makes it limp. Try `lean 8`, then `lean -8`, then `lean 0`: the body should lean over one
   foot and then the other with the feet staying flat.

8. **Step in the air.** Hold the robot up: `leg l` and `leg r`.

9. **Walk.** Start small, on a floor with some grip, with your hand near:

        walk 2
        walk 6
        walk 6 12 20 150

   The robot stands up, stands still for half a second, and walks. Tune lean, swing and hold, and
   `speed`. Then try:

        rock 4
        rock 10

   If the robot drifts to one side, leave `heading on` and let it learn over a few walks; use
   `heading reset` when you change the floor. The numbers compiled into `src/walk.cpp` were
   tuned on the author's robot on a silicone mat, so expect your robot to want different values.

10. **Check it holds after a restart.** Power-cycle the board and send `show`: the trims should be your
    own and the calibration should read `as saved in flash`.

## Source layout

| File | Contents |
|------|----------|
| `src/main.cpp` | Start-up, the serial and WiFi command loop, `help` |
| `src/servos.cpp`, `servos.h` | The six servos: PWM, limits, guards, calibration in flash, tests |
| `src/imu.cpp`, `imu.h` | MPU-6050: lean, gyro, accelerometer and mounting calibration |
| `src/walk.cpp`, `walk.h` | The two gaits and the heading hold |
| `src/wifi_link.cpp`, `wifi_link.h` | WiFi client, command line over TCP, firmware update over WiFi |
| `src/board.h` | Pin maps for the S3 and the WROVER-B |
| `src/suite.h` | Shared declarations |

Data kept in the board's flash (the NVS partition): namespace `servo` (calibration), `imu` (gyro,
accelerometer, mounting), `walk` (the learned steer) and `wifi` (network name and password).
