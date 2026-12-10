// The six SG90s: limits, guards, calibration (direction, trim, gain) and the direction tests.
//
// Joint angles, in degrees, 0 = standing straight (the same as in the CAD model and the simulation):
//   hip   + swings the thigh forward
//   knee  + folds the shin back
//   ankle + rolls the sole outward, away from the other leg
// pulse_us = 1500 + trim_us + dir * gain * angle
#pragma once
#include <Print.h>

namespace servos {

const int N = 6;   // lh lk la rh rk ra

// Pins low, calibration loaded from flash (namespace "servo"). Nothing moves until a command.
void begin();

// Call every loop: powers servos up one at a time, ramps them, runs tests and sweeps.
void update();

// One command line (already split off from "ui on" and the IMU's). False if it isn't a servo command.
bool command(char *line);

void show();                 // human-readable angles, trims, pulses
void uiState();              // @joint lines and @servo
bool busy();                 // a test or sweep is running, or the walker is driving

// For the walker (walk.cpp). drive() stops any test or sweep, powers all six (one at a time, as
// always) and sends them to a[] (degrees, lh lk la rh rk ra), ramping at dps; the limits and the
// fold guard still apply. Any servo command takes the servos back: driving() is then false.
void drive(const float a[N], float dps);
bool driving();
void release();              // stop driving; the joints carry on to their targets at the speed setting
bool arrived();              // all six powered and at their targets
float speed();               // the speed setting, degrees per second
bool benchMode();
bool on(int i);
float angle(int i);          // where it is now, degrees
float target(int i);         // where it is going, after limits and guards
const char *name(int i);

}  // namespace servos
