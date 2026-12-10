// The six SG90s on the biped: limits, guards and direction tests for both legs at once, plus a
// calibration that is kept in flash.
//
// Wiring (signal wires; red to the 5 V servo supply, brown to ground, grounds joined). The GPIO
// numbers depend on the board, see board.h:
//                ESP32-S3              ESP32-WROVER-B
//   left  hip    4  knee 5  ankle 6    32  knee 33  ankle 25
//   right hip    7  knee 15 ankle 16   26  knee 27  ankle 13
//
// Calibration in flash, namespace "servo", key "cal": direction, trim and gain of each joint, and
// whether its direction was confirmed. "save" writes it, "forget" clears it. Flashing other
// sketches leaves it alone.
//
// The defaults below are the author's own robot's calibration (directions as wired, gain 10, all
// six directions confirmed, trims in TRIM_DEFAULT). They depend on your servos, horns and
// assembly, so a new robot must calibrate its own: see the README (centre, zero or trim, test,
// ok, save) and then change TRIM_DEFAULT if you want the numbers compiled in. Until a direction
// is confirmed with "ok" a joint is held to a safe range; the defaults here start confirmed, so
// on a different build run "unok" on every joint and "test" it before trusting the full range.
// Reversing a joint (flip) takes its confirmation away until it is tested again.

#include "servos.h"

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <soc/gpio_periph.h>
#include <soc/io_mux_reg.h>

#include "board.h"
#include "suite.h"

namespace {

struct Joint {
  const char *name, *label;
  uint8_t pin;
  int8_t dir0;        // the direction before any flip; the left leg is the right leg's mirror
  float lo, hi;       // inside the CAD stops, once the direction is confirmed
  float safe;         // +/- limit until confirmed: clears the stops even if the direction is
                      // wrong and the horn is half a spline tooth (8.6 degrees) off
  int8_t dir;
  int16_t trimUs;
  float gain;         // microseconds per degree
  bool confirmed;
  bool want, on;      // asked for; actually getting pulses
  bool seen;          // has been powered since boot, so us is where it was left
  float target;       // degrees
  float us;           // pulse being sent now
};

Joint J[servos::N] = {
    {"lh", "left hip", board::LH, -1, -38, 60, 30},
    {"lk", "left knee", board::LK, -1, -38, 85, 30},
    {"la", "left ankle", board::LA, -1, -18, 25, 12},
    {"rh", "right hip", board::RH, +1, -38, 60, 30},
    {"rk", "right knee", board::RK, +1, -38, 85, 30},
    {"ra", "right ankle", board::RA, +1, -18, 25, 12},
};
const int N = servos::N;

const int PWM_HZ = 50, PWM_BITS = 14;
const float US_MIN = 600, US_MAX = 2400;
const float GAIN_DEFAULT = 10.0f;         // SG90: roughly 500-2400 us over 180 degrees
const float GAIN_MIN = 7.0f, GAIN_MAX = 13.0f;
const int TRIM_MAX = 200;
const uint32_t TICK_MS = 20;
const uint32_t STAGGER_MS = 300;          // gap between servos powering up
const uint32_t HOLD_MS = 900;             // pause at each test position
const uint32_t SWEEP_HOLD_MS = 200;
const float BENCH_MAX = 60;               // loose servos: inside the SG90's own stops
// Knee minus hip: at 102 degrees the foot is in the deck (from the CAD model, 2026-11-29). Ankle inward from
// 22 degrees can touch the other leg, which is why the ankles stop at -18.
const float FOLD_MAX = 85;

bool bench = false;                       // servos not mounted; always off after a restart
float degPerS = 60;
bool driven = false;                      // the walker (walk.cpp) is driving the targets
float driveDps = 60;                      // and ramping them this fast
uint32_t lastOnMs = 0;
bool stored = false;                      // flash holds a calibration

struct Saved {
  uint8_t ver;
  int8_t dir[N];
  int16_t trim[N];
  float gain[N];
  uint8_t ok[N];
};
Saved inFlash = {};                       // what flash holds (or the defaults), to tell if anything changed

// ---- the plan a test or sweep follows

struct Step {
  float a[N];
  uint8_t mask;        // the joints this step moves
  int8_t joint;        // named in the message, -1 for none
  const char *expect;
};
const int PLAN_MAX = 72;                  // a test of all six is 30 steps
Step plan[PLAN_MAX];
int planLen = 0, stepNow = -1, posed = -1;
const char *planKind = "";
uint32_t holdMs = HOLD_MS, arrivedAt = 0;
bool arrived = false;

// ---- PWM: the ledc calls changed in Arduino core 3.x

uint32_t dutyFor(float us) { return (uint32_t)lroundf(us * (float)(1u << PWM_BITS) * PWM_HZ / 1000000.0f); }

void pwmWrite(int i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(J[i].pin, dutyFor(J[i].us));
#else
  ledcWrite(i, dutyFor(J[i].us));
#endif
}

void pwmOn(int i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(J[i].pin, PWM_HZ, PWM_BITS);
  pwmWrite(i);
#else
  ledcSetup(i, PWM_HZ, PWM_BITS);
  ledcAttachPin(J[i].pin, i);
  pwmWrite(i);   // after attaching: core 2.0.17 on the S3 drops a width written before it
#endif
}

void pwmOff(int i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(J[i].pin);
#else
  ledcDetachPin(J[i].pin);
#endif
  pinMode(J[i].pin, OUTPUT);
  digitalWrite(J[i].pin, LOW);
}

// ---- joints

float loLimit(const Joint &j) { return bench ? -BENCH_MAX : j.confirmed ? j.lo : fmaxf(j.lo, -j.safe); }
float hiLimit(const Joint &j) { return bench ? BENCH_MAX : j.confirmed ? j.hi : fminf(j.hi, j.safe); }

float angleNow(const Joint &j) { return (j.us - 1500.0f - j.trimUs) / (j.dir * j.gain); }

// The target, held back so a knee never folds its foot into the deck. It works from where the
// other joint of the same leg is now, and assumes the worst while a direction is unconfirmed.
float allowed(int i) {
  float t = J[i].target;
  if (bench) return t;
  const Joint &hip = J[i / 3 * 3], &knee = J[i / 3 * 3 + 1];
  if (i % 3 == 0) {
    float k = knee.confirmed ? angleNow(knee) : fabsf(angleNow(knee));
    float back = k - FOLD_MAX;                       // furthest back the hip may go
    if (t < back) t = back;
    if (!hip.confirmed && t > -back) t = -back;      // + may really be backward
  } else if (i % 3 == 1) {
    float h = hip.confirmed ? angleNow(hip) : -fabsf(angleNow(hip));
    if (t > FOLD_MAX + h) t = FOLD_MAX + h;
  }
  return t;
}

float usFor(int i) {
  const Joint &j = J[i];
  return constrain(1500.0f + j.trimUs + j.dir * j.gain * allowed(i), US_MIN, US_MAX);
}

bool settled(int i) { return !J[i].want || (J[i].on && fabsf(usFor(i) - J[i].us) < 0.5f); }

int findJoint(const char *name) {
  for (int i = 0; name && i < N; i++)
    if (!strcmp(name, J[i].name)) return i;
  return -1;
}

// "l", "r", "all" or a joint name, as a bit mask of joints. 0 if it is none of those.
uint8_t findGroup(const char *s) {
  if (!s) return 0;
  if (!strcmp(s, "l")) return 0x07;
  if (!strcmp(s, "r")) return 0x38;
  if (!strcmp(s, "all")) return 0x3F;
  int i = findJoint(s);
  return i < 0 ? 0 : 1 << i;
}

// Whole-string number, so "20abc", "nan" and "inf" are refused.
bool number(const char *s, float &out) {
  if (!s || !*s) return false;
  char *end = nullptr;
  out = strtof(s, &end);
  return *end == 0 && isfinite(out);
}

Saved snapshot() {
  Saved s = {};
  s.ver = 1;
  for (int i = 0; i < N; i++) {
    s.dir[i] = J[i].dir;
    s.trim[i] = J[i].trimUs;
    s.gain[i] = J[i].gain;
    s.ok[i] = J[i].confirmed;
  }
  return s;
}

bool dirty() {
  Saved s = snapshot();
  for (int i = 0; i < N; i++)
    if (s.dir[i] != inFlash.dir[i] || s.trim[i] != inFlash.trim[i] || fabsf(s.gain[i] - inFlash.gain[i]) > 1e-4f ||
        s.ok[i] != inFlash.ok[i])
      return true;
  return false;
}

// The author's robot's trims (microseconds), lh lk la rh rk ra: they belong to its servos and horns,
// not to the ESP32, so they come along to a new board. YOUR robot needs its own: calibrate with
// the zero/trim commands and "save", or replace these numbers.
const int16_t TRIM_DEFAULT[servos::N] = {-115, -10, +23, -5, -100, +38};

void defaults() {
  for (int i = 0; i < N; i++) {
    Joint &j = J[i];
    j.dir = j.dir0;
    j.trimUs = TRIM_DEFAULT[i];
    j.gain = GAIN_DEFAULT;
    j.confirmed = true;     // all six were watched and confirmed on the author's robot, 2026-12-05
  }
}

bool sane(const Saved &s) {
  if (s.ver != 1) return false;
  for (int i = 0; i < N; i++)
    if (abs(s.dir[i]) != 1 || abs(s.trim[i]) > TRIM_MAX || !(s.gain[i] >= GAIN_MIN && s.gain[i] <= GAIN_MAX) ||
        s.ok[i] > 1)
      return false;
  return true;
}

void load() {
  defaults();
  stored = false;
  Preferences p;
  if (p.begin("servo", true)) {
    Saved s;
    if (p.isKey("cal") && p.getBytesLength("cal") == sizeof s) {
      p.getBytes("cal", &s, sizeof s);
      if (sane(s)) {
        for (int i = 0; i < N; i++) {
          J[i].dir = s.dir[i];
          J[i].trimUs = s.trim[i];
          J[i].gain = s.gain[i];
          J[i].confirmed = s.ok[i];
        }
        stored = true;
      }
    }
    p.end();
  }
  inFlash = snapshot();
}

bool save() {
  Preferences p;
  if (!p.begin("servo", false)) return false;
  Saved s = snapshot();
  bool ok = p.putBytes("cal", &s, sizeof s) == sizeof s;
  p.end();
  if (ok) {
    inFlash = s;
    stored = true;
  }
  return ok;
}

void forget() {
  Preferences p;
  if (p.begin("servo", false)) {
    p.remove("cal");
    p.end();
  }
  defaults();
  stored = false;
  inFlash = snapshot();
}

// Every servo command starts here, so it also takes the servos back from the walker.
void cancelPlan() {
  if (stepNow >= 0) {
    con.printf("%s stopped\n", planKind);
    if (g_ui) con.printf("@done %s stopped\n", planKind);
  }
  stepNow = -1;
  driven = false;
}

void startPlan(const char *kind, uint32_t hold) {
  planKind = kind;
  holdMs = hold;
  stepNow = 0;
  posed = -1;
  arrived = false;
  for (int k = 0; k < planLen; k++)
    for (int i = 0; i < N; i++)
      if (plan[k].mask & (1 << i)) J[i].want = true;
  con.println("moving to the start position. x cuts the signal, s stops and holds.");
}

void addStep(uint8_t mask, int8_t joint, const char *expect, float a0 = 0, float a1 = 0, float a2 = 0, int leg = -1) {
  if (planLen >= PLAN_MAX) return;
  Step &s = plan[planLen++];
  memset(s.a, 0, sizeof s.a);
  s.mask = mask;
  s.joint = joint;
  s.expect = expect;
  if (leg >= 0) {           // a0..a2 are hip, knee, ankle of that leg
    s.a[leg * 3] = a0;
    s.a[leg * 3 + 1] = a1;
    s.a[leg * 3 + 2] = a2;
  } else if (joint >= 0) {  // a0 is that joint's angle
    s.a[joint] = a0;
  }
}

// Every angle in these stays inside the "safe" limits.
void addJointTest(int i) {
  uint8_t m = 1 << i;
  switch (i % 3) {
    case 0:
      addStep(m, i, "+20     thigh swings FORWARD", 20);
      addStep(m, i, "0       back to straight", 0);
      addStep(m, i, "-20     thigh swings BACK", -20);
      addStep(m, i, "0       back to straight", 0);
      break;
    case 1:
      addStep(m, i, "+25     shin folds BACK", 25);
      addStep(m, i, "0       back to straight", 0);
      addStep(m, i, "-15     shin swings FORWARD", -15);
      addStep(m, i, "0       back to straight", 0);
      break;
    default:
      addStep(m, i, "+12     sole rolls OUTWARD, away from the other leg", 12);
      addStep(m, i, "0       back to flat", 0);
      addStep(m, i, "-12     sole rolls INWARD", -12);
      addStep(m, i, "0       back to flat", 0);
  }
}

// A slow step in the air with one leg: the robot has to be held up or lying down for this.
void addLegStep(int leg) {
  uint8_t m = 0x07 << (leg * 3);
  addStep(m, -1, "lift        thigh forward, shin folded back", 15, 30, 0, leg);
  addStep(m, -1, "reach       thigh forward, shin upright, foot flat", 20, 20, 0, leg);
  addStep(m, -1, "stand       straight", 0, 0, 0, leg);
  addStep(m, -1, "push off    thigh back, shin upright, foot flat", -15, -15, 0, leg);
  addStep(m, -1, "lean        straight leg, sole rolled outward", 0, 0, 12, leg);
  addStep(m, -1, "stand       straight", 0, 0, 0, leg);
}

// Passes of +deg, -deg, then centre, every joint in the mask at the same time.
void sweep(uint8_t mask, float deg) {
  cancelPlan();
  planLen = 0;
  float d[N];
  for (int i = 0; i < N; i++) {
    d[i] = 0;
    if (!(mask & (1 << i))) continue;
    d[i] = fminf(deg, fminf(hiLimit(J[i]), -loLimit(J[i])));
    con.printf("%s %+.1f to %+.1f%s\n", J[i].name, d[i], -d[i], d[i] < deg ? "  (held to its limit)" : "");
  }
  for (int k = 0; k < 11; k++) {
    Step &s = plan[planLen++];
    for (int i = 0; i < N; i++) s.a[i] = k == 10 ? 0 : k % 2 ? -d[i] : d[i];
    s.mask = mask;
    s.joint = -1;
    s.expect = k ? nullptr : "sweeping";
  }
  startPlan("sweep", SWEEP_HOLD_MS);
}

void allOff() {
  cancelPlan();
  for (int i = 0; i < N; i++) {
    J[i].want = false;
    if (J[i].on) pwmOff(i);
    J[i].on = false;
  }
}

// Power up at most one waiting servo at a time, so six never jump together.
void powerUp() {
  if (millis() - lastOnMs < STAGGER_MS) return;
  for (int i = 0; i < N; i++) {
    Joint &j = J[i];
    if (!j.want || j.on) continue;
    if (!j.seen) j.us = 1500.0f + j.trimUs;   // first time: its position is unknown, start at centre
    j.seen = true;
    j.on = true;
    pwmOn(i);
    lastOnMs = millis();
    return;
  }
}

void moveServos() {
  for (int i = 0; i < N; i++) {
    Joint &j = J[i];
    if (!j.on) continue;
    float step = (driven ? driveDps : degPerS) * j.gain * TICK_MS / 1000.0f;
    float d = usFor(i) - j.us;
    if (d == 0) continue;
    j.us += constrain(d, -step, step);
    pwmWrite(i);
  }
}

void runPlan() {
  if (stepNow < 0) return;
  const Step &s = plan[stepNow];
  for (int i = 0; i < N; i++)
    if ((s.mask & (1 << i)) && !settled(i)) {
      arrived = false;
      return;
    }
  if (!arrived) {
    arrived = true;
    arrivedAt = millis();
    return;
  }
  if (millis() - arrivedAt < holdMs) return;
  if (posed == stepNow) {   // this step is done
    if (stepNow == planLen - 1) {
      stepNow = -1;
      con.printf("%s finished\n", planKind);
      if (g_ui) con.printf("@done %s finished\n", planKind);
      return;
    }
    stepNow++;
  }
  posed = stepNow;
  arrived = false;
  const Step &n = plan[stepNow];
  if (n.expect) {
    if (n.joint >= 0) con.printf("%s %s\n", J[n.joint].label, n.expect);
    else con.println(n.expect);
    if (g_ui) {
      if (n.joint >= 0) con.printf("@doing %s %s %s\n", planKind, J[n.joint].label, n.expect);
      else con.printf("@doing %s %s\n", planKind, n.expect);
    }
  }
  for (int i = 0; i < N; i++)
    if (n.mask & (1 << i)) J[i].target = n.a[i];
}

void check() {
  for (auto &j : J) {
    if (!j.on) {
      con.printf("%s GPIO %2d  limp, no pulses asked for\n", j.name, j.pin);
      continue;
    }
    PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[j.pin]);
    unsigned long hi = pulseIn(j.pin, HIGH, 60000), lo = pulseIn(j.pin, LOW, 60000);
    if (hi && lo)
      con.printf("%s GPIO %2d  pulses %lu us every %.1f ms at the pin (asked for %d us)\n", j.name, j.pin, hi,
                    (hi + lo) / 1000.0f, (int)lroundf(j.us));
    else
      con.printf("%s GPIO %2d  NO PULSES at the pin, asked for %d us, pin reads %d\n", j.name, j.pin,
                    (int)lroundf(j.us), digitalRead(j.pin));
  }
}

void changed() {
  if (g_ui) servos::uiState();
}

}  // namespace

namespace servos {

void begin() {
  for (auto &j : J) {
    pinMode(j.pin, OUTPUT);
    digitalWrite(j.pin, LOW);
    j.us = 1500;
  }
  load();
}

void update() {
  powerUp();
  static uint32_t last = 0;
  if (millis() - last < TICK_MS) return;
  last = millis();
  moveServos();
  runPlan();
}

bool busy() { return stepNow >= 0 || driven; }

void drive(const float a[N], float dps) {
  if (!driven) cancelPlan();
  driven = true;
  driveDps = dps;
  for (int i = 0; i < N; i++) {
    J[i].target = constrain(a[i], loLimit(J[i]), hiLimit(J[i]));
    J[i].want = true;
  }
}
bool driving() { return driven; }
void release() { driven = false; }
bool arrived() {
  for (int i = 0; i < N; i++)
    if (!J[i].on || !settled(i)) return false;
  return true;
}
float speed() { return degPerS; }
bool benchMode() { return bench; }
bool on(int i) { return J[i].on; }
float angle(int i) { return angleNow(J[i]); }
float target(int i) { return allowed(i); }
const char *name(int i) { return J[i].name; }

void show() {
  for (auto &j : J)
    con.printf("%s %-11s GPIO %2d  %-4s angle %+6.1f  trim %+4d us  gain %.2f  dir %+d  pulse %4d us  range %+.0f..%+.0f%s\n",
                  j.name, j.label, j.pin, j.on ? "on" : "limp", angleNow(j), j.trimUs, j.gain, j.dir,
                  (int)lroundf(j.us), loLimit(j), hiLimit(j),
                  bench ? " (BENCH)" : j.confirmed ? "" : " (until ok)");
  con.printf("speed %.0f deg/s   calibration %s\n", degPerS,
                dirty() ? "CHANGED, not saved (save keeps it)" : stored ? "as saved in flash" : "defaults, nothing saved");
}

void uiState() {
  for (int i = 0; i < N; i++) {
    const Joint &j = J[i];
    con.printf("@joint %d %s %d %d %d %.3f %.0f %.0f %.0f %.0f %d %d %d\n", i, j.name, j.pin, j.dir, j.trimUs, j.gain,
                  j.lo, j.hi, loLimit(j), hiLimit(j), j.confirmed, j.want, j.on);
  }
  con.printf("@servo %d %.0f %d %d\n", bench, degPerS, dirty(), stored);
}

bool command(char *line) {
  char *save_ = nullptr;
  char *cmd = strtok_r(line, " \t", &save_);
  char *a = strtok_r(nullptr, " \t", &save_);
  char *b = strtok_r(nullptr, " \t", &save_);
  if (!cmd) return false;
  int i;
  float v;

  if (!strcmp(cmd, "x")) {
    allOff();
    con.println("signal cut, all six limp");
  } else if (!strcmp(cmd, "s")) {
    cancelPlan();
    for (auto &j : J) {
      if (!j.on) j.want = false;
      else j.target = constrain(angleNow(j), loLimit(j), hiLimit(j));
    }
    con.println("holding");
  } else if (!strcmp(cmd, "c")) {
    uint8_t m = a ? findGroup(a) : 0x3F;
    if (!m) { con.println("usage: c, c l, c r or c lh"); return true; }
    cancelPlan();
    for (int k = 0; k < N; k++)
      if (m & (1 << k)) { J[k].target = 0; J[k].want = true; }
    con.println("centring");
  } else if (!strcmp(cmd, "pose")) {
    // pose a0 .. a5: every joint at once (lh lk la rh rk ra), for poses and gaits from the desktop panel
    float p[N];
    char *t[N] = {a, b};
    for (int k = 2; k < N; k++) t[k] = strtok_r(nullptr, " \t", &save_);
    for (int k = 0; k < N; k++)
      if (!number(t[k], p[k])) { con.println("usage: pose lh lk la rh rk ra   (6 angles)"); return true; }
    cancelPlan();
    for (int k = 0; k < N; k++) {
      J[k].target = constrain(p[k], loLimit(J[k]), hiLimit(J[k]));
      J[k].want = true;
    }
  } else if (!strcmp(cmd, "test")) {
    uint8_t m = a ? findGroup(a) : 0x3F;
    if (!m) { con.println("usage: test, test l, test r or test lh"); return true; }
    cancelPlan();
    planLen = 0;
    for (int k = 0; k < N; k++)
      if (m & (1 << k)) addJointTest(k);
    startPlan("test", HOLD_MS);
  } else if (!strcmp(cmd, "leg")) {
    int leg = a && !strcmp(a, "l") ? 0 : a && !strcmp(a, "r") ? 1 : -1;
    if (leg < 0) { con.println("usage: leg l, or leg r"); return true; }
    cancelPlan();
    planLen = 0;
    addLegStep(leg);
    startPlan("leg", HOLD_MS);
  } else if (!strcmp(cmd, "sweep")) {
    uint8_t m = findGroup(a);
    if (!m || !number(b, v) || v <= 0) {
      if (!m && number(a, v) && v > 0) m = 0x3F;   // "sweep 30" sweeps all six
      else { con.println("usage: sweep 30, or sweep l 30, sweep r 30, sweep lh 30"); return true; }
    }
    sweep(m, v);
  } else if (!strcmp(cmd, "bench")) {
    bool onArg = a && !strcmp(a, "on");
    if (!onArg && !(a && !strcmp(a, "off"))) { con.println("usage: bench on, or bench off"); return true; }
    cancelPlan();
    for (auto &j : J) j.target = 0;
    bench = onArg;
    con.println(onArg ? "BENCH MODE: limits are +/-60 and the leg guards are OFF. Not with servos in the legs."
                         : "bench mode off, leg limits back");
    changed();
  } else if (!strcmp(cmd, "speed")) {
    if (!number(a, v)) { con.println("usage: speed 10 to 120"); return true; }
    degPerS = constrain(v, 10.0f, 120.0f);
    if (!g_ui) con.printf("speed %.0f degrees per second\n", degPerS);
    changed();
  } else if (!strcmp(cmd, "trim")) {
    i = findJoint(a);
    if (i < 0 || !number(b, v)) { con.println("usage: trim lh -30   (microseconds)"); return true; }
    J[i].trimUs = (int16_t)lroundf(constrain(v, (float)-TRIM_MAX, (float)TRIM_MAX));
    if (!g_ui) con.printf("%s trim %+d us\n", J[i].name, J[i].trimUs);
    changed();
  } else if (!strcmp(cmd, "gain")) {
    i = findJoint(a);
    if (i < 0 || !number(b, v)) { con.println("usage: gain lh 10.5   (microseconds per degree)"); return true; }
    J[i].gain = constrain(v, GAIN_MIN, GAIN_MAX);
    if (!g_ui) con.printf("%s gain %.2f us per degree\n", J[i].name, J[i].gain);
    changed();
  } else if (!strcmp(cmd, "flip")) {
    i = findJoint(a);
    if (i < 0) { con.println("usage: flip lh"); return true; }
    cancelPlan();
    J[i].dir = -J[i].dir;
    J[i].confirmed = false;
    J[i].target = 0;
    con.printf("%s direction now %+d, going back to centre. run: test %s\n", J[i].name, J[i].dir, J[i].name);
    changed();
  } else if (!strcmp(cmd, "ok") || !strcmp(cmd, "unok")) {
    i = findJoint(a);
    if (i < 0) { con.printf("usage: %s lh\n", cmd); return true; }
    J[i].confirmed = !strcmp(cmd, "ok");
    if (J[i].confirmed) con.printf("%s full range unlocked: %+.0f to %+.0f degrees\n", J[i].name, J[i].lo, J[i].hi);
    else con.printf("%s back to the safe range until its direction is confirmed\n", J[i].name);
    changed();
  } else if (!strcmp(cmd, "zero")) {
    // zero | zero l | zero lh: where the joint is now becomes its 0. Its trim takes the pulse it
    // is getting, so nothing moves, and c, Stand and every pose start from there after this.
    uint8_t m = a ? findGroup(a) : 0x3F;
    if (!m) { con.println("usage: zero, zero l, zero r or zero lh"); return true; }
    cancelPlan();
    for (int k = 0; k < N; k++) {
      if (!(m & (1 << k))) continue;
      Joint &j = J[k];
      if (!j.on) {
        con.printf("%s is limp, so where it is isn't known: left as it was\n", j.name);
        continue;
      }
      float was = angleNow(j);
      int t = (int)lroundf(constrain(j.us - 1500.0f, (float)-TRIM_MAX, (float)TRIM_MAX));
      j.trimUs = (int16_t)t;
      float rest = (j.us - 1500.0f - t) / (j.dir * j.gain);   // left over only past the trim limit
      j.target = constrain(rest, loLimit(j), hiLimit(j));
      con.printf("%s was at %+.1f: that is its 0 now (trim %+d us)%s\n", j.name, was, t,
                    fabsf(rest) > 0.05f ? "  TRIM LIMIT: refit the horn a spline tooth" : "");
    }
    changed();
  } else if (!strcmp(cmd, "save")) {
    bool ok = save();
    con.println(ok ? "servo calibration saved in flash: it loads at every power-up"
                      : "SAVE FAILED: the calibration is in use until the next restart only");
    if (g_ui) con.printf("@saved %s\n", ok ? "ok" : "fail");
    changed();
  } else if (!strcmp(cmd, "forget")) {
    cancelPlan();
    forget();
    for (auto &j : J) j.target = 0;
    con.println("servo calibration forgotten: directions, trims and gains are back to the defaults");
    changed();
  } else if (!strcmp(cmd, "check")) {
    check();
  } else if ((i = findJoint(cmd)) >= 0) {
    Joint &j = J[i];
    if (!number(a, v)) { con.printf("usage: %s 15\n", j.name); return true; }
    cancelPlan();
    j.target = constrain(v, loLimit(j), hiLimit(j));
    j.want = true;
    if (!g_ui || j.target != v) con.printf("%s going to %+.1f%s\n", j.name, j.target, j.target != v ? "  (held to its limit)" : "");
    if (fabsf(allowed(i) - j.target) > 0.5f)
      con.printf("  %s stopping at %+.1f for now: hip back plus knee folded puts the foot in the deck\n", j.name,
                    allowed(i));
  } else {
    return false;
  }
  return true;
}

}  // namespace servos
