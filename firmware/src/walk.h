// The walker: two gaits, both steered by the gyro so the robot keeps the heading it started on.
//
//   walk <steps> [lean] [swing] [hold ms]   the shuffle: lean over one foot with both ankles, swing
//                                           the legs (knee = hip), put the foot down, swap. Each pose
//                                           is held once every joint is there; speed sets the pace.
//   rock <steps> [swing] [tilt] [freq] [lift]   the robot rocks from side to side and swings its legs
//                                           with the rock. The ankles' size is set every half rock
//                                           from the lean the MPU measured, aiming for tilt degrees.
//   heading on | heading off                steer with the gyro (on after every restart)
//   heading reset                           forget the steer the last walks learned (kept in flash)
//   heading fixed <steer> [both|ankles|hips|time]   a test: every walk steers this much, no hold,
//                                           through one lever, both, or time on each foot; heading
//                                           on/off ends it (@fixed)
//   heading still <secs>                    stand still and report the gyro's heading creep (@still)
//
// Heading hold: the yaw since the walk started (the gyro, its drift measured in the half second the
// robot stands still first) sets a steer. The shuffle leans the whole walk a little to one side with
// both ankles and makes one leg's swing longer than the other's; the rock lingers on one foot (time),
// the lever that turned it most on the robot (2026-12-09), going no further than +0.5 toward the right
// foot, where it stops turning the rock left (2026-12-10). If steering against a turn only makes the turn faster,
// it has the sign wrong for how this robot walks on this floor, and it flips (@step shows the sign).
//
// A port of the Python simulation walker (not included in this repository), where the numbers were
// tuned on a simulation fitted to the author's robot's recordings. If you tune either, keep them
// in step.
#pragma once

namespace walk {

void init();                   // once at power-up: the learned steer from flash
void update();                 // call every loop
bool command(char *line);      // walk, rock, heading. False if it isn't one of those
bool active();                 // a walk is running (standing up for it counts)
void stop(const char *why);    // ends a walk where it is and goes back to standing
void uiState();                // @heading

}  // namespace walk
