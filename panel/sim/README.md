# The biped in MuJoCo

A model of the SG90 biped built from its CAD and its calibration, a checker that compares it with the
robot, and a training environment for learning to walk.

## Set up

    py -3.13 -m pip install -r requirements.txt

(`mujoco` 3.3.7 and what it needs, about 7 MB. `gymnasium` is optional: the environment subclasses
`gymnasium.Env` when it's installed.)

## Build the model

    py -3.13 build_model.py

writes `biped.xml` from two files:

- `cad_export.json` and `meshes/`: every body's mass, centre of mass and inertia, the joint positions
  and the parts to draw, from the CAD. They're already here. When the CAD changes, run
  `export_cad.py` again with the CAD's Python (the venv from [`cad/README.md`](../../cad/README.md)):
  `.venv/Scripts/python panel/sim/export_cad.py` from the repository root.
- `../biped_calibration.json`: the suite's export (its Export page). Joint ranges, and the trims, gains
  and directions that turn the sim's angles into this robot's pulses. Without it the firmware's
  defaults are used.

The Export page's **Build the sim model** button runs the same thing.

The model is 222.6 g with the centre of mass 68.2 mm up, as `cad/build.py`'s report says. Seven bodies
(the body, and thigh, shin and foot on each side), six position servos, and a play joint at each ankle
(`la_play`, `ra_play`: 5 degrees either way before the servo pushes back). The soles are the 80 x 41 mm
plates. The robot's parts touch the floor; only the soles also touch each other. Sensors: the
accelerometer and gyro at the MPU, the body's orientation, position and velocity, each joint's angle
and torque, and the load on each sole.

Fitted on 2026-12-07 to four of the robot's own walk recordings (each replayed in the sim, scored on how
well the sim's pitch and roll follow the MPU's): how stiff the servos are (kp 0.75 N m per radian, so
full torque about 14 degrees off target), how fast under load (3 rad/s) and the ankles' play (5
degrees). The datasheet numbers this model used before (kp 1.5, 10.5 rad/s, no play) leaned the body
four times further than the robot did; the fit cut the replay's roll error from 6.7 to about 2 degrees
rms. Still guesses, all in `build_model.py` (`SERVO`, `FLOOR`): the stall torque (0.18 N m), the
gearbox friction and reflected inertia, and the sole's grip on the silicone mat the robot walks on
(sliding 1.0 and torsional 0.02 since 2026-12-09; it was 0.6 and 0.005, PLA on a bare desk). The
training environment varies every one of them, the fitted ones and the play too.

The sim gets the rock's steering backwards. On the robot (2026-12-09) every lever turned the rock the
other way from here, lingering on one foot (time) the most, and neither the mat's grip, a softer
contact nor a trim 3 or 4 degrees off reverses them in the sim. The board's rock hold steers with time
and sign -1 (`walker.py`, SIGN_ROCK), which on this sim steers the wrong way. Trust the robot for the
rock's steering; the shuffle's agrees with the sim.

## Check it

    py -3.13 sim_check.py                    stand at 0 for 3 s: does it stand, how does it lean
    py -3.13 sim_check.py --pose crouch      a pose kept on the suite's Pose page
    py -3.13 sim_check.py --replay ..\recordings\rec_....csv
                                             the robot's recorded servo angles, played into the sim; prints
                                             how far the sim's pitch and roll are from the robot's, and
                                             writes both side by side to rec_..._sim.csv
    py -3.13 sim_check.py --gait             the board's walker, the shuffle (walk.cpp's "walk")
    py -3.13 sim_check.py --gait --rock      the rock (walk.cpp's "rock"); --tilt --freq --lift --noheading
    add --view to watch any of them, --at x,y to put the window somewhere

The replay is the model's real test: record the robot doing something on the Pose page (leaning
from side to side, crouching, a step), replay it, and compare. If the sim leans differently, the
guesses above are where to look.

## The board's walker

`walker.py` is `firmware/src/walk.cpp` line for line: both gaits, ticked every 20 ms on pitch, roll and
the gyro's heading, with heading hold. `sim_check.py --gait` runs it closed loop on this model, and the
suite's demo board walks with it too. Tune a number here, then copy it to walk.cpp. `BipedSim` keeps
the board's heading (`yaw`: the gyro summed, + = turned left) for it.

## Learn to walk

`biped_env.py` has two layers.

`BipedSim` is the model with the board between it and the commands: targets ramp at the firmware's
speed in 20 ms steps, the range limits and the fold guard apply, and pitch and roll come from the
same complementary filter the MPU code runs. Angles are the firmware's degrees, so what runs here
runs on the robot as `pose lh lk la rh rk ra` lines.

`BipedEnv` is a gymnasium-style environment on top. It sees only what the robot can sense: the
board's pitch and roll, the gyro, the accelerometer, and the angles it has sent (an SG90 reports
nothing back). It sets the six targets 25 times a second, the suite link's rate. Each episode varies
friction, servo stiffness and strength, gearbox inertia and friction, masses, the leftover trim
error, IMU noise and a frame of lag, so a learned gait doesn't depend on any one guess.

    py -3.13 biped_env.py                    a few random episodes: checks it end to end

A trainer (PPO from stable-baselines3, for instance) can use `BipedEnv` as it is. The policy's
output goes to the robot through the suite's link as `pose` lines at 25 Hz.
