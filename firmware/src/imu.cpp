// MPU-6050 (GY-521) on the biped. The chip settings, the tilt maths and the calibrations were
// checked on the board in a standalone IMU test sketch (2026-12-05); here they never block the
// loop, so the servos keep moving and STOP still works while the IMU calibrates.
//
// Wiring (ESP32-S3 build, see board.h for the WROVER): VCC 3V3 (not 5V), GND, SDA GPIO 8,
// SCL GPIO 9, AD0 GND (address 0x68).
//
// Calibration: whatever is saved in this board's flash (namespace "imu": acc_off, acc_scale,
// gyro_bias, mount) is used first. Anything missing there comes from the numbers below, which were
// measured on the author's own robot's MPU-6050 (2026-12-05 and 2026-12-07). They are NOT yours:
// every MPU-6050 has its own offsets and every build mounts the board differently. Run "acal",
// "cal save" and "mount set" (see the README) on your robot, or replace the numbers below.

#include "imu.h"

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <algorithm>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "suite.h"

namespace {

// accel_g = (raw_g - ACC_OFF) / ACC_SCALE;  robot = IMU_MOUNT * board (rows: forward, left, up)
const float ACC_OFF[3] = {-0.0090f, +0.0094f, +0.2009f};
const float ACC_SCALE[3] = {0.9696f, 0.9984f, 0.9876f};
const float GYRO_BIAS[3] = {-0.195f, -0.126f, +0.130f};   // deg/s (2026-12-07); when the power-up cal can't be done
const float IMU_MOUNT[3][3] = {{+0.02457f, +0.99939f, +0.02481f},
                               {-0.99737f, +0.02281f, +0.06878f},
                               {+0.06817f, -0.02644f, +0.99732f}};

const int PIN_SDA = board::SDA, PIN_SCL = board::SCL;   // board.h
const uint32_t I2C_HZ = 400000;
const uint8_t R_SMPLRT_DIV = 0x19, R_CONFIG = 0x1A, R_GYRO_CONFIG = 0x1B, R_ACCEL_CONFIG = 0x1C,
              R_ACCEL_XOUT_H = 0x3B, R_PWR_MGMT_1 = 0x6B, R_WHO_AM_I = 0x75;
const uint8_t DLPF_44HZ = 0x03, GYRO_500DPS = 0x08, ACCEL_4G = 0x08;
const float GYRO_LSB = 65.5f, ACCEL_LSB = 8192.0f;
const uint32_t SAMPLE_US = 5000;   // 200 Hz, the rate the chip is set to
const uint32_t RETRY_MS = 2000;
const float BLEND = 0.98f;         // the gyro's share each sample; the rest pulls toward the accelerometer
const float CAL_WILD_DPS = 2.0f;   // gyro cal: further than this from the median is a knock
const float STUCK_DPS = 0.002f;    // spread below this is frozen data (a live gyro jitters ~0.05)
const int LOST_AFTER = 20;         // failed reads in a row (100 ms) before it counts as lost
const int CAL_N = 400;             // 2 seconds
const int AVG_N = 200;             // 1 second
const float ACAL_STILL_DPS = 3.0f; // six-side cal: gyro under this on every sample
const float ACAL_DRIFT_G = 0.04f;  // and the accel within this of the spell's first sample
const int ACAL_SAMPLES = 200;      // for 1 second
const float ACAL_SQUARE = 0.35f;   // other axes under this share of gravity's (~19 deg)

enum { NONE, BUILT_IN, SAVED, MEASURED };
const char *const FROM[] = {"none", "built in", "saved by the panel", "measured"};
const char *const FACE[6] = {"X up", "X down", "Y up", "Y down", "Z up", "Z down"};

struct Reading {
  float raw[3];   // g, straight from the chip
  float a[3];     // g, calibrated, board axes
  float g[3];     // deg/s, offsets removed, board axes
};

Print *logTo = nullptr;
uint8_t addr = 0, whoami = 0;     // addr 0 while no chip answers
bool wireUp = false, wires[2] = {false, false};
float accOff[3], accScale[3], bias[3], M[3][3];
uint8_t accFrom = NONE, gyroFrom = NONE, mountFrom = NONE;
bool gyroStored = false;
float gyroStore[3] = {0, 0, 0};
float pitchDeg = 0, rollDeg = 0, gNow = 0;
float yawDeg = 0;   // the gyro alone, summed: + is turned left. Drifts; the walker measures the drift first
Reading last = {};
uint32_t lastUs = 0, lastRetryMs = 0, goodReads = 0, badReads = 0;
int badInARow = 0;
bool stream = false;

struct {
  bool done;
  float noise;
} gcal = {};
float calBuf[3][CAL_N];            // static: too big for the stack

enum Job { IDLE, GYRO, AVG };
Job job = IDLE;
int jobN = 0, jobGot = 0;
double avgSum[3];
float avgMost = 0;

struct {
  bool on;
  bool have[6];
  float face[6][3];   // average raw accel on each side, g
  int still;          // still samples in a row
  float first[3];     // first sample of this still spell
  double sum[3];
  bool needMove;      // just took (or turned down) a side: wait until it is picked up
  uint32_t newsMs;
} ac = {};

// ---------------------------------------------------------------- I2C and the chip

void startWire() {
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(10);
  wireUp = true;
}

// With the I2C driver off, pull both lines down weakly. The GY-521's own pull-ups win if the wire
// reaches a powered board, so a good line reads high and a loose one reads low.
void lineCheck() {
  if (wireUp) {
    Wire.end();
    wireUp = false;
  }
  pinMode(PIN_SDA, INPUT_PULLDOWN);
  pinMode(PIN_SCL, INPUT_PULLDOWN);
  delay(2);
  wires[0] = digitalRead(PIN_SDA);
  wires[1] = digitalRead(PIN_SCL);
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
  startWire();
}

bool answers(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool setupChip() {
  addr = answers(0x68) ? 0x68 : answers(0x69) ? 0x69 : 0;
  if (!addr) return false;
  writeReg(R_PWR_MGMT_1, 0x80);    // reset every register
  delay(100);
  writeReg(R_PWR_MGMT_1, 0x01);    // wake; clock from the X gyro
  delay(10);
  writeReg(R_CONFIG, DLPF_44HZ);
  writeReg(R_SMPLRT_DIV, 4);       // 1 kHz / 5 = 200 Hz
  writeReg(R_GYRO_CONFIG, GYRO_500DPS);
  writeReg(R_ACCEL_CONFIG, ACCEL_4G);
  delay(200);                      // let the gyro start and the filter settle
  whoami = 0;
  readRegs(R_WHO_AM_I, &whoami, 1);
  badInARow = 0;
  return true;
}

bool settingsOk() {
  uint8_t pm = 0xFF, c[3] = {0, 0, 0};
  if (!readRegs(R_PWR_MGMT_1, &pm, 1) || !readRegs(R_CONFIG, c, 3)) return false;
  return (pm & 0x40) == 0 && (c[0] & 0x07) == DLPF_44HZ && (c[1] & 0x18) == GYRO_500DPS && (c[2] & 0x18) == ACCEL_4G;
}

bool readSensor(Reading &r) {
  uint8_t b[14];
  if (!readRegs(R_ACCEL_XOUT_H, b, 14)) {
    badReads++;
    return false;
  }
  // Not called "word": the ESP32 core's Arduino.h has a word() macro that would replace it.
  auto be16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  for (int k = 0; k < 3; k++) {
    r.raw[k] = be16(2 * k) / ACCEL_LSB;
    r.a[k] = (r.raw[k] - accOff[k]) / accScale[k];
    r.g[k] = be16(8 + 2 * k) / GYRO_LSB - bias[k];
  }
  goodReads++;
  return true;
}

float mag(const float v[3]) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// ---------------------------------------------------------------- calibration in flash

bool accSane(const float off[3], const float scale[3]) {
  for (int k = 0; k < 3; k++)
    if (!(scale[k] > 0.8f && scale[k] < 1.2f && fabsf(off[k]) < 0.5f)) return false;
  return true;
}

// A mounting has to be a pure turn: three unit rows at right angles, not a mirror image.
bool mountSane(const float m[3][3]) {
  for (int i = 0; i < 3; i++)
    for (int j = i; j < 3; j++) {
      float d = m[i][0] * m[j][0] + m[i][1] * m[j][1] + m[i][2] * m[j][2];
      if (fabsf(d - (i == j ? 1.0f : 0.0f)) > 0.02f) return false;
    }
  float det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
              m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  return det > 0.9f;
}

void loadCalibration() {
  memcpy(accOff, ACC_OFF, sizeof accOff);
  memcpy(accScale, ACC_SCALE, sizeof accScale);
  memcpy(bias, GYRO_BIAS, sizeof bias);
  memcpy(M, IMU_MOUNT, sizeof M);
  accFrom = gyroFrom = mountFrom = BUILT_IN;
  Preferences p;
  if (!p.begin("imu", true)) return;   // nothing ever saved on this board
  // isKey first: getBytesLength on a key that isn't there prints an [E] line
  auto has = [&p](const char *key, size_t n) { return p.isKey(key) && p.getBytesLength(key) == n; };
  float o[3], s[3], g[3], m[3][3];
  if (has("acc_off", sizeof o) && has("acc_scale", sizeof s)) {
    p.getBytes("acc_off", o, sizeof o);
    p.getBytes("acc_scale", s, sizeof s);
    if (accSane(o, s)) {
      memcpy(accOff, o, sizeof o);
      memcpy(accScale, s, sizeof s);
      accFrom = SAVED;
    }
  }
  if (has("gyro_bias", sizeof g)) {
    p.getBytes("gyro_bias", g, sizeof g);
    if (fabsf(g[0]) < 50 && fabsf(g[1]) < 50 && fabsf(g[2]) < 50) {
      memcpy(bias, g, sizeof g);
      memcpy(gyroStore, g, sizeof g);
      gyroStored = true;
      gyroFrom = SAVED;
    }
  }
  if (has("mount", sizeof m)) {
    p.getBytes("mount", m, sizeof m);
    if (mountSane(m)) {
      memcpy(M, m, sizeof m);
      mountFrom = SAVED;
    }
  }
  p.end();
}

bool putBytes(const char *key, const void *v, size_t n) {
  Preferences p;
  if (!p.begin("imu", false)) return false;
  bool ok = p.putBytes(key, v, n) == n;
  p.end();
  return ok;
}

void removeKeys(const char *k1, const char *k2 = nullptr) {
  Preferences p;
  if (!p.begin("imu", false)) return;
  p.remove(k1);
  if (k2) p.remove(k2);
  p.end();
}

// ---------------------------------------------------------------- tilt

void toRobot(const float v[3], float out[3]) {
  for (int i = 0; i < 3; i++) out[i] = M[i][0] * v[0] + M[i][1] * v[1] + M[i][2] * v[2];
}

// Leaning forward tips "up" toward the robot's back, so forward reads negative: hence the minus.
float accelPitch(const float r[3]) { return atan2f(-r[0], sqrtf(r[1] * r[1] + r[2] * r[2])) * RAD_TO_DEG; }
float accelRoll(const float r[3]) { return atan2f(-r[1], r[2]) * RAD_TO_DEG; }

void seed() {
  Reading r;
  if (readSensor(r)) {
    float v[3];
    toRobot(r.a, v);
    pitchDeg = accelPitch(v);
    rollDeg = accelRoll(v);
    gNow = mag(r.a);
    last = r;
  }
  lastUs = micros();
}

// ---------------------------------------------------------------- gyro calibration

// The samples in calBuf are raw (offsets put back). Averaged around each axis's median so a knock
// is left out; if the robot moved for more than a tenth of the time, the old offsets stay.
void finishGyroCal(int got) {
  if (got < CAL_N / 2) {
    if (logTo) logTo->printf("gyro cal FAILED: only %d of %d reads came back; offsets (%s) kept\n", got, CAL_N, FROM[gyroFrom]);
    if (g_ui) con.printf("@cal fail %d\n", got);
    return;
  }
  float mean[3], noise = 0;
  int wild = 0;
  for (int k = 0; k < 3; k++) {
    float *v = calBuf[k];
    std::sort(v, v + got);
    float med = v[got / 2];
    double sum = 0, sq = 0;
    int n = 0;
    for (int i = 0; i < got; i++) {
      if (fabsf(v[i] - med) > CAL_WILD_DPS) continue;
      sum += v[i];
      sq += v[i] * v[i];
      n++;
    }
    wild = std::max(wild, got - n);
    mean[k] = sum / n;   // n >= 1: the median itself always counts
    noise = fmaxf(noise, sqrtf(fmaxf(0, sq / n - mean[k] * mean[k])));
  }
  gcal.noise = noise;
  if (noise < STUCK_DPS) {
    if (logTo) logTo->printf("gyro data frozen (the same numbers every read); offsets (%s) kept\n", FROM[gyroFrom]);
    if (g_ui) con.println("@cal stuck");
  } else if (wild > got / 10) {
    if (logTo) logTo->printf("gyro cal: it moved for %.1f of the 2 seconds; offsets (%s) kept\n", wild * 2.0f / got, FROM[gyroFrom]);
    if (g_ui) con.printf("@cal moved %.2f\n", wild * 2.0f / got);
  } else {
    memcpy(bias, mean, sizeof bias);
    gyroFrom = MEASURED;
    gcal.done = true;
    if (logTo) logTo->printf("gyro cal ok: offsets %+.2f %+.2f %+.2f deg/s, noise %.3f%s\n", bias[0], bias[1], bias[2], noise,
                             wild ? ", knocks left out" : "");
    if (g_ui) con.printf("@cal ok %.4f %.4f %.4f %.4f %d\n", bias[0], bias[1], bias[2], noise, wild);
  }
}

// ---------------------------------------------------------------- six-side accel calibration
//
// On each side one axis points straight up (+1 g) or down (-1 g). For each axis, the middle of
// its up and down readings is its offset, and half the distance between them is its scale.

int acCount() {
  int n = 0;
  for (bool h : ac.have) n += h;
  return n;
}

void acStart() {
  memset(&ac, 0, sizeof ac);
  ac.on = true;
  ac.newsMs = millis();
  con.println("ACCEL CALIBRATION: set it on each of its six sides, any order, still for a second each. stop gives up.");
  if (g_ui) con.println("@acal start");
}

void acStop(const char *why) {
  if (!ac.on) return;
  ac.on = false;
  con.printf("accel calibration stopped (%s); nothing changed\n", why);
  if (g_ui) con.println("@acal stop");
}

void acFinish() {
  ac.on = false;
  float off[3], scale[3];
  for (int k = 0; k < 3; k++) {
    float up = ac.face[2 * k][k], down = ac.face[2 * k + 1][k];
    off[k] = (up + down) / 2;
    scale[k] = (up - down) / 2;
  }
  con.printf("accel cal: offset %+.4f %+.4f %+.4f g, scale %.4f %.4f %.4f\n", off[0], off[1], off[2], scale[0], scale[1],
                scale[2]);
  if (!accSane(off, scale)) {
    con.println("accel cal FAILED: an MPU-6050's scale is 0.8 to 1.2 and its offset under 0.5 g. Nothing saved");
    if (g_ui)
      con.printf("@acal done FAIL %.5f %.5f %.5f %.5f %.5f %.5f 0 0\n", off[0], off[1], off[2], scale[0], scale[1], scale[2]);
    return;
  }
  // A square side reads exactly 1.000 after; more means that side sat at an angle.
  float worst = 0;
  for (int f = 0; f < 6; f++) {
    float a = 0;
    for (int k = 0; k < 3; k++) {
      float c = (ac.face[f][k] - off[k]) / scale[k];
      a += c * c;
    }
    worst = fmaxf(worst, fabsf(sqrtf(a) - 1));
  }
  memcpy(accOff, off, sizeof off);
  memcpy(accScale, scale, sizeof scale);
  accFrom = SAVED;
  bool saved = putBytes("acc_off", accOff, sizeof accOff) && putBytes("acc_scale", accScale, sizeof accScale);
  con.printf("accel cal %s, every side within %.3f g of square. %s\n", worst <= 0.02f ? "PASS" : "FAIR", worst,
                saved ? "Saved in flash." : "SAVE FAILED: in use until the next restart only");
  if (g_ui)
    con.printf("@acal done %s %.5f %.5f %.5f %.5f %.5f %.5f %.4f %d\n", worst <= 0.02f ? "PASS" : "FAIR", off[0], off[1],
                  off[2], scale[0], scale[1], scale[2], worst, saved);
  seed();
}

// The averaged side: which one it is, and keep it if it's new.
void acTake() {
  float v[3];
  for (int k = 0; k < 3; k++) v[k] = ac.sum[k] / ac.still;
  int k = 0;
  for (int i = 1; i < 3; i++)
    if (fabsf(v[i]) > fabsf(v[k])) k = i;
  float side = 0;
  for (int i = 0; i < 3; i++)
    if (i != k) side = fmaxf(side, fabsf(v[i]));
  ac.newsMs = millis();
  if (fabsf(v[k]) < 0.5f || side > ACAL_SQUARE * fabsf(v[k])) {
    con.printf("not square (x %+.2f  y %+.2f  z %+.2f g): set it flat on one side\n", v[0], v[1], v[2]);
    if (g_ui) con.printf("@acal square %.4f %.4f %.4f\n", v[0], v[1], v[2]);
    return;
  }
  int f = 2 * k + (v[k] > 0 ? 0 : 1);
  if (ac.have[f]) {
    con.printf("got %s already: turn it onto another side\n", FACE[f]);
    if (g_ui) con.printf("@acal dup %d\n", f);
    return;
  }
  memcpy(ac.face[f], v, sizeof v);
  ac.have[f] = true;
  con.printf("got %-7s x %+.3f   y %+.3f   z %+.3f g     %d of 6\n", FACE[f], v[0], v[1], v[2], acCount());
  if (g_ui) con.printf("@acal got %d %.5f %.5f %.5f %d\n", f, v[0], v[1], v[2], acCount());
  if (acCount() == 6) acFinish();
}

void acStep(const Reading &r) {
  float motion = mag(r.g);
  bool still = motion < ACAL_STILL_DPS;
  if (still && ac.still > 0)
    for (int k = 0; k < 3; k++)
      if (fabsf(r.raw[k] - ac.first[k]) > ACAL_DRIFT_G) still = false;
  if (!still) {
    if (g_ui && ac.still > 0) con.println("@acal hold 0");
    ac.still = 0;
    ac.needMove = false;
  } else if (!ac.needMove) {
    if (ac.still == 0)
      for (int k = 0; k < 3; k++) {
        ac.first[k] = r.raw[k];
        ac.sum[k] = 0;
      }
    for (int k = 0; k < 3; k++) ac.sum[k] += r.raw[k];
    ++ac.still;
    if (g_ui && ac.still % 20 == 0 && ac.still < ACAL_SAMPLES) con.printf("@acal hold %d\n", ac.still);
    if (ac.still >= ACAL_SAMPLES) {
      acTake();
      ac.still = 0;
      ac.needMove = true;
    }
  }
  if (ac.on && !g_ui && millis() - ac.newsMs > 4000) {
    ac.newsMs = millis();
    con.println(ac.needMove ? "waiting: turn it onto another side" : "waiting: hold it still");
  }
}

// ---------------------------------------------------------------- jobs that take a while

void startJob(Job j) {
  job = j;
  jobN = jobGot = 0;
  avgSum[0] = avgSum[1] = avgSum[2] = 0;
  avgMost = 0;
  if (j == GYRO) {
    con.println("gyro cal: keep the robot still for 2 seconds...");
    if (g_ui) con.println("@cal start");
  }
}

// One 5 ms slot of the running job; r is null if the read failed.
void jobStep(const Reading *r) {
  if (job == IDLE) return;
  if (r) {
    if (job == GYRO) {
      for (int k = 0; k < 3; k++) calBuf[k][jobGot] = r->g[k] + bias[k];   // raw: put the offset back
    } else {
      for (int k = 0; k < 3; k++) avgSum[k] += r->a[k];
      avgMost = fmaxf(avgMost, mag(r->g));
    }
    jobGot++;
  }
  jobN++;
  if (job == GYRO && jobN >= CAL_N) {
    job = IDLE;
    finishGyroCal(jobGot);
    seed();
  } else if (job == AVG && jobN >= AVG_N) {
    job = IDLE;
    if (!jobGot) {
      con.println("avg FAILED: no reads");
      if (g_ui) con.println("@avg fail");
      return;
    }
    float v[3] = {(float)(avgSum[0] / jobGot), (float)(avgSum[1] / jobGot), (float)(avgSum[2] / jobGot)};
    con.printf("avg x %+.4f  y %+.4f  z %+.4f g, turned at most %.1f deg/s (%d reads)\n", v[0], v[1], v[2], avgMost, jobGot);
    if (g_ui) con.printf("@avg %.5f %.5f %.5f %.2f %d\n", v[0], v[1], v[2], avgMost, jobGot);
  }
}

void uiMount() {
  con.printf("@mount %d", mountFrom != NONE);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) con.printf(" %.6f", M[i][j]);
  con.printf(" %d\n", mountFrom);
}

}  // namespace

namespace imu {

bool begin(Print &log) {
  logTo = &log;
  loadCalibration();
  startWire();
  lineCheck();
  lastRetryMs = millis();
  if (!setupChip()) {
    log.println("imu: no MPU-6050 at 0x68 or 0x69 (SDA 8, SCL 9, VCC to 3V3, GND); looking every 2 s");
    return false;
  }
  // power-up gyro calibration: the servos are still limp, so this can block
  int got = 0;
  for (int i = 0; i < CAL_N; i++) {
    Reading r;
    if (readSensor(r)) {
      for (int k = 0; k < 3; k++) calBuf[k][got] = r.g[k] + bias[k];
      got++;
    }
    delay(5);
  }
  finishGyroCal(got);
  seed();
  report(log);
  return true;
}

void update() {
  if (!addr) {
    if (millis() - lastRetryMs < RETRY_MS) return;
    lastRetryMs = millis();
    if (setupChip()) {   // found again: keep the gyro offsets, the robot may be moving now
      seed();
      if (logTo) logTo->println("imu: MPU-6050 found again");
      if (g_ui) uiState();
    }
    return;
  }
  uint32_t now = micros();
  if (now - lastUs < SAMPLE_US) return;
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  if (dt > 0.05f) dt = 0.05f;   // after a long pause don't integrate the gap

  Reading r;
  if (!readSensor(r)) {
    jobStep(nullptr);
    if (++badInARow >= LOST_AFTER) {
      addr = 0;
      lastRetryMs = millis();
      job = IDLE;
      acStop("lost the chip");
      if (logTo) logTo->println("imu: LOST the MPU-6050 (20 reads in a row failed); check the wires");
      if (g_ui) uiState();
    }
    return;
  }
  badInARow = 0;
  // Mostly gyro, pulled gently toward the accelerometer's answer every sample. Turning about the
  // left axis tips the front down (pitch +); turning about the forward axis lifts the left (roll -).
  float v[3], w[3];
  toRobot(r.a, v);
  toRobot(r.g, w);
  pitchDeg = BLEND * (pitchDeg + w[1] * dt) + (1 - BLEND) * accelPitch(v);
  rollDeg = BLEND * (rollDeg - w[0] * dt) + (1 - BLEND) * accelRoll(v);
  yawDeg += w[2] * dt;
  gNow = mag(r.a);
  last = r;
  jobStep(&r);
  if (ac.on) acStep(r);
}

bool command(const char *line) {
  if (!strcmp(line, "imu")) {
    report(con);
  } else if (!strcmp(line, "imu on") || !strcmp(line, "imu off")) {
    stream = !strcmp(line, "imu on");
  } else if (!strcmp(line, "cal")) {
    if (!addr) con.println(g_ui ? "@cal fail 0" : "no MPU-6050 to calibrate");
    else if (job != IDLE || ac.on) con.println("the IMU is busy with another calibration");
    else startJob(GYRO);
  } else if (!strcmp(line, "cal save")) {
    bool ok = gcal.done && putBytes("gyro_bias", bias, sizeof bias);
    if (ok) {
      memcpy(gyroStore, bias, sizeof bias);
      gyroStored = true;
    }
    con.println(ok ? "gyro offsets saved in flash: used whenever the power-up calibration fails"
                      : gcal.done ? "SAVE FAILED" : "nothing to save: no gyro calibration finished yet. cal first");
    if (g_ui) con.printf("@calsave %s\n", ok ? "ok" : "fail");
  } else if (!strcmp(line, "avg")) {
    if (!addr) con.println(g_ui ? "@avg fail" : "no MPU-6050");
    else if (job != IDLE) con.println("the IMU is busy with another calibration");
    else startJob(AVG);
  } else if (!strcmp(line, "acal")) {
    if (!addr) con.println("no MPU-6050 to calibrate");
    else if (job != IDLE) con.println("the IMU is busy with another calibration");
    else acStart();
  } else if (!strcmp(line, "acal clear")) {
    acStop("acal clear");
    removeKeys("acc_off", "acc_scale");
    for (int k = 0; k < 3; k++) {
      accOff[k] = 0;
      accScale[k] = 1;
    }
    accFrom = NONE;
    seed();
    con.println("accel calibration forgotten: raw readings until the next restart, then the built-in numbers");
    if (g_ui) uiState();
  } else if (!strcmp(line, "stop")) {
    if (ac.on) acStop("stop");
    else if (job != IDLE) {
      job = IDLE;
      con.println("stopped");
      if (g_ui) con.println("@cal stopped");
    } else con.println("nothing to stop");
  } else if (!strncmp(line, "mount set", 9)) {
    float m[3][3];
    int n = sscanf(line + 9, "%f %f %f %f %f %f %f %f %f", &m[0][0], &m[0][1], &m[0][2], &m[1][0], &m[1][1], &m[1][2],
                   &m[2][0], &m[2][1], &m[2][2]);
    if (n != 9) {
      con.println("usage: mount set fx fy fz lx ly lz ux uy uz   (forward, left, up in board axes)");
      if (g_ui) con.println("@mount bad count");
    } else if (!mountSane(m)) {
      con.println("mount refused: the rows must be unit length, at right angles, and not a mirror image");
      if (g_ui) con.println("@mount bad shape");
    } else {
      memcpy(M, m, sizeof m);
      mountFrom = SAVED;
      bool ok = putBytes("mount", M, sizeof M);
      seed();
      con.println(ok ? "mounting saved in flash" : "mounting in use, but SAVE FAILED");
      if (g_ui) uiMount();
    }
  } else if (!strcmp(line, "mount clear")) {
    removeKeys("mount");
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) M[i][j] = i == j;
    mountFrom = NONE;
    seed();
    con.println("mounting forgotten: forward, left and up are the board's X, Y and chip side until the next restart");
    if (g_ui) uiMount();
  } else {
    return false;
  }
  return true;
}

void uiState() {
  if (job == IDLE && !ac.on) lineCheck();   // pauses I2C for 2 ms; skipped while a calibration needs every sample
  uint8_t id = 0;
  bool idOk = addr && readRegs(R_WHO_AM_I, &id, 1);
  con.printf("@wires %d %d %d %d\n", wires[0], wires[1], PIN_SDA, PIN_SCL);   // pulled up?, then the pins
  con.printf("@chip %02x %02x %d %lu %lu\n", addr, idOk ? id : 0, addr ? settingsOk() : 0, (unsigned long)goodReads,
                (unsigned long)badReads);
  con.printf("@gyro %d %.4f %.4f %.4f %.4f %d %.4f %.4f %.4f %d\n", gcal.done, bias[0], bias[1], bias[2], gcal.noise,
                gyroStored, gyroStore[0], gyroStore[1], gyroStore[2], gyroFrom);
  con.printf("@accel %d %.5f %.5f %.5f %.5f %.5f %.5f %d\n", accFrom != NONE, accOff[0], accOff[1], accOff[2], accScale[0],
                accScale[1], accScale[2], accFrom);
  uiMount();
  lastUs = micros();
}

void uiLive(Print &out) {
  const Reading &r = last;
  out.printf("%.4f %.4f %.4f %.4f %.4f %.4f %.2f %.2f %.2f %.2f %.2f %d", r.raw[0], r.raw[1], r.raw[2], r.a[0], r.a[1],
             r.a[2], r.g[0], r.g[1], r.g[2], pitchDeg, rollDeg, addr != 0);
}

void print(Print &out) {
  if (!addr) out.println("imu   not found");
  else out.printf("imu   pitch %+6.1f   roll %+6.1f deg   |a| %.2f g\n", pitchDeg, rollDeg, gNow);
}

void report(Print &out) {
  out.printf("imu: MPU-6050 at 0x%02X (WHO_AM_I 0x%02X). accel cal %s, mounting %s, gyro offsets %s: %+.2f %+.2f %+.2f deg/s\n",
             addr, whoami, FROM[accFrom], FROM[mountFrom], FROM[gyroFrom], bias[0], bias[1], bias[2]);
  print(out);
}

bool ok() { return addr != 0; }
bool busy() { return job != IDLE || ac.on; }
bool streaming() { return stream; }
float pitch() { return pitchDeg; }
float roll() { return rollDeg; }
float yaw() { return yawDeg; }
float gravity() { return gNow; }

}  // namespace imu
