// MPU-6050 on the biped: how far the body leans, in the robot's own directions, plus the gyro,
// accelerometer and mounting calibrations.
//
// pitch + is leaning forward, roll + is leaning left, both in degrees. 0, 0 is the robot's
// "up" as captured by the mounting step (forward, left, up rows in board axes).
#pragma once
#include <Print.h>

namespace imu {

// Finds the chip, loads the calibration and measures the gyro for 2 s. Call it while the robot
// is still and before any servo starts. False if no MPU-6050 answers; update() keeps looking.
bool begin(Print &log);

// Call every loop. Reads the chip at 200 Hz, keeps pitch and roll current, and runs the
// calibrations started by command(), without ever blocking the loop.
void update();

// One command line: cal, cal save, acal, acal clear, stop, avg, mount set/clear, imu [on|off].
// False if it isn't an IMU command.
bool command(const char *line);

void uiState();          // @wires @chip @gyro @accel @mount
void uiLive(Print &out); // the IMU part of the @live line: raw3 acc3 gyro3 pitch roll ok
void print(Print &out);  // one line: pitch, roll, gravity
void report(Print &out); // where each part of the calibration came from

bool ok();
bool busy();             // acal, a gyro calibration or an average is running
bool streaming();        // "imu on": print the lean 10 times a second
float pitch();
float roll();
float yaw();             // degrees turned about the robot's up axis since power-up, + = left (gyro only: it drifts)
float gravity();

}  // namespace imu
