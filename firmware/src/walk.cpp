// The walker (walk.h). The author tuned the gaits in a Python simulation (not included here) fitted
// to recordings of the robot, then copied the numbers here. The gait numbers below were tuned on
// the author's robot on a silicone mat; another robot or floor will want different ones.
#include "walk.h"

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>

#include "imu.h"
#include "servos.h"
#include "suite.h"

namespace {

const int N = servos::N;
const uint32_t TICK_MS = 20;
const float TICK = TICK_MS / 1000.0f;

// heading hold. It steers on the stride: the mean of this step's heading and the last one's. The body
// twists about 5 degrees each way every shuffle step (10 every rock), so one step's heading swings with
// the side it ended on; steering on that flipped the steer every step and spent it on the twist
// (the first real walks, 2026-12-07). A pair of steps cancels the twist and keeps the drift.
const float KP_HEAD = 0.05f;        // steer per degree of heading error
const float KI_HEAD = 0.015f;       // steer added per step, per degree still off
const float STEER_MAX = 1.0f;
const float SWING_STEER = 0.4f;     // at full steer one leg swings 40 % less and the other 40 % more
// At full steer both ankles lean the walk this many degrees. It was 4: on the robot (2026-12-07) full
// steer only just stopped the shuffle's drift, with nothing left to bring it back, and steers under
// about 0.8 did nothing at all (likely the ankles' 5 degrees of play). Lean 12 + 6 = 18, the ankle's
// inward limit.
const float BIAS_STEER = 6.0f;
// Which way a steer turns depends on how the robot walks. On the robot a + steer turns the shuffle
// right, as the sim says for sliding feet. The rock ignored the hold's ankles and hips on 2026-12-08
// (448 steps: 0.06 +- 0.12 degrees a step per unit of steer). On 2026-12-09 "heading fixed" tried one
// lever at a time on the robot's silicone mat, rock 10 30 11 1.3 0, two walks each, + = left: hold off
// +1.99 degrees a step; time +1 +2.36, time -1 -0.13 (straight); ankles +1 +4.10, -1 +1.36; hips +1
// +1.60, -1 +0.59. Every lever turns the rock the other way from the sim (which keeps its sign even
// with the mat's grip in it), and time the most. So the rock's hold steers with time on each foot
// (ROCK_LEVER) and sign -1; "heading rocksign 1" tries the sim's way. Flipping the sign on its own
// (steering hard against a turn that keeps speeding up) misfired on the shuffle and the rock when the
// steer was only too weak, so it runs only when the feet really step: the rock with lift.
const int SIGN_SHUFFLE = 1;
const int SIGN_ROCK = -1;
int rockSign = SIGN_ROCK;           // "heading rocksign 1|-1", until a restart
const int FLIP_STEPS = 4;           // steps compared, and the fewest between two flips
const float FLIP_PUSH = 0.5f;       // steering at least this hard the whole time
const float FLIP_FASTER = 1.0f;     // and the heading ran away this many degrees more than before
// rock
const float ANKLE_MAX = 18;         // the inward limit: further in, the soles touch
const float ANKLE_START = 8, AMP_MIN = 4;
const float K_AMP = 0.6f;           // degrees of ankle per degree the peak lean was short
const float AMP_STEP = 2.5f;        // most the ankle size changes in one half rock
const float CATCH_OVER = 3;         // leaning this far past tilt: the catch starts
const float K_CATCH = 1.5f;         // degrees of ankle back per degree past that
const int WARM_HALVES = 2;          // rock in place this many half rocks before stepping
const float ROCK_DPS = 1000;        // the rock's targets are smooth already: no ramp on top
// safety
const float FALL_ROLL = 30, FALL_PITCH = 40;
const uint32_t STILL_MS = 500;      // standing still before the walk: the gyro's drift is measured
const uint32_t STANDUP_MS = 6000;   // powering up one servo at a time and standing takes under 3 s
const int MAX_STEPS = 40;

enum Gait { SHUFFLE, ROCK };
enum State { IDLE, STANDUP, STILL, WALKING, STOPPING, SETTLING };

// The steer carries over: each walk starts with the integral (and sign) the last walk of that gait
// ended on, so a robot that always pulls one way walks straight from the first step instead of
// drifting while the steer builds up. A fall doesn't teach it; "heading reset" forgets it. It is kept
// in flash (NVS "walk") so a restart keeps it too: on 2026-12-08 the first walk after a restart,
// starting from 0, drifted 13.5 degrees left where the next three, starting at full steer, held 1 to 5.
// Flash is written only when the value moved, so a robot that always ends at full steer never writes.
float learned[2] = {0, 0};
int learnedSign[2] = {SIGN_SHUFFLE, SIGN_ROCK};
float savedL[2] = {0, 0};
int savedS[2] = {SIGN_SHUFFLE, SIGN_ROCK};

bool headingOn = true;              // the setting ("heading on|off")
bool steering = true;               // this walk: the setting, unless there is no MPU
// A fixed steer, for measuring what a steer does: "heading fixed <steer> [both|ankles|hips|time]" walks
// every step with that steer and no heading hold, through both levers (ankle bias and swing
// difference) or one. On 2026-12-08 the rock ignored the hold's steer in either sign; this tells
// which lever, if any, turns it. Nothing is learned from it. "heading on" or "off" ends it.
// "time" is a third lever: the robot lingers on one foot. The rock's half towards the turn's side runs
// slower and the other faster; the shuffle holds its lean and swing longer on that foot (it scales
// Hold, so Hold 0 gives it nothing to work with). The robot pivots on the foot that carries more
// weight, and in the rock the ankles are already at their stop, so leaning more can't shift it there;
// time can. The rock's heading hold steers with it (ROCK_LEVER); the shuffle's with both.
enum Lever { BOTH, ANKLES, HIPS, TIME };
const char *LEVER_NAME[] = {"both", "ankles", "hips", "time"};
const char *LEVER_SAY[] = {"the ankles and the hips", "the ankles only", "the hips only", "time on each foot"};
const Lever ROCK_LEVER = TIME;
// At steer 1 one side runs at 0.4 x speed (lingers 2.5 x as long), the other at 1.6 x. It was 0.4: on
// 2026-12-09 time -1 only just cancelled the rock's drift (+1.99 to -0.13 degrees a step), with nothing
// left for the hold to bring it back. 24 randomized sim robots at 0.6, steer +-1: none fell.
const float TIME_STEER = 0.6f;
// The hold's time lever goes no further than this toward the right foot (steer +). On 2026-12-09/10
// (16 rocks, + = left, against +1.65 degrees a step with the hold off) time +0.5 added +1.05 (all four
// walks left) and time +1 -0.78: lingering on the right foot turns the rock left up to about +0.5 and
// stops past it. The first time-hold walk sat at +1 and ran 28 degrees right. Its integral stops here too,
// so it can't wind up past it, nor carry more than this into the next walk. Fixed steers still go to 1.
const float TIME_TOP = 0.5f;
const float FIXED_MAX = 2.0f;       // twice full steer: beyond it the ankles sit on their stops anyway
bool fixedOn = false;
float fixedSteer = 0;
Lever lever = BOTH;
bool fixedWalk = false;             // this walk runs on the fixed steer
Lever leverNow = BOTH;              // the levers this walk uses (the gait's, unless fixed)

Gait gait = SHUFFLE;
State state = IDLE;
uint32_t stateMs = 0, lastTick = 0;
int steps = 6;
float swing = 20, lean = 12, tilt = 9, freq = 1.3f, lift = 0;
uint32_t holdMs = 150;
const float LAG = -30 * DEG_TO_RAD; // the legs swing this far behind the rock (minus: ahead)

// heading and lean, from the half second standing still
float yaw0 = 0, yawDrift = 0, roll0 = 0, pitch0 = 0, sumRoll = 0, sumPitch = 0;
int nStill = 0;
uint32_t yawMs = 0;
float steer = 0, integ = 0;
float steerLo = -STEER_MAX, steerHi = STEER_MAX;   // this walk's steer limits (TIME_TOP for the time hold)
int sign = 1, sinceFlip = 0;
float lastYaw = 0, stride = 0;      // the last step's heading (0: where it stood), and the pair's mean
float yaws[MAX_STEPS + 1], pushes[MAX_STEPS + 1];   // stride means, and the steer each step walked with
int nYaws = 0, doneSteps = 0;
float peak = 0;
// shuffle
int poseI = 0;
bool atPose = false;
uint32_t atMs = 0;
// rock
float phase = 0, amp[2] = {ANKLE_START, ANKLE_START}, lastPeaks[2] = {0, 0};
int half = 0, nPeaks = 0;
float swinging = 0, settleS = 0;
bool caught = false;

float heading() { return imu::yaw() - yaw0 - yawDrift * (millis() - yawMs) / 1000.0f; }

void say(const char *text) {
  con.println(text);
  if (g_ui) con.printf("@doing walk %s\n", text);
}

void sayLearned() {
  if (g_ui) con.printf("@learned %.3f %d %.3f %d\n", learned[SHUFFLE], learnedSign[SHUFFLE], learned[ROCK], learnedSign[ROCK]);
}

void sayFixed() {
  if (!g_ui) return;
  if (fixedOn) con.printf("@fixed %.2f %s\n", fixedSteer, LEVER_NAME[lever]);
  else con.println("@fixed off");
}

// flash: the learned steer per gait, read once at power-up, written when it moved
void loadLearned() {
  Preferences p;
  if (!p.begin("walk", true)) return;   // nothing saved on this board yet
  for (int g = 0; g < 2; g++) {
    char kl[] = "l0", ks[] = "s0";
    kl[1] = ks[1] = '0' + g;
    float l = p.getFloat(kl, 0);
    int s = p.getChar(ks, 0);
    if (isfinite(l) && fabsf(l) <= STEER_MAX && (s == 1 || s == -1)) {
      learned[g] = savedL[g] = l;
      learnedSign[g] = savedS[g] = s;
    }
  }
  p.end();
}

void saveLearned() {
  bool moved = false;
  for (int g = 0; g < 2; g++)
    if (fabsf(learned[g] - savedL[g]) > 0.005f || learnedSign[g] != savedS[g]) moved = true;
  if (!moved) return;
  Preferences p;
  if (!p.begin("walk", false)) {
    con.println("heading hold: couldn't open flash, the learned steer lasts until a restart");
    return;
  }
  for (int g = 0; g < 2; g++) {
    char kl[] = "l0", ks[] = "s0";
    kl[1] = ks[1] = '0' + g;
    p.putFloat(kl, learned[g]);
    p.putChar(ks, (int8_t)learnedSign[g]);
    savedL[g] = learned[g];
    savedS[g] = learnedSign[g];
  }
  p.end();
}

void finish(const char *how, const char *why) {
  if (steering && !fixedWalk && state != STANDUP && strcmp(how, "fell")) {   // what this walk learned, for the next one
    learned[gait] = integ;
    learnedSign[gait] = sign;
  }
  state = IDLE;
  con.printf("walk %s%s%s%s\n", how, why ? " (" : "", why ? why : "", why ? ")" : "");
  if (g_ui) con.printf("@done walk %s\n", how);
  sayLearned();
  saveLearned();   // after the lines: a flash write stalls the loop for a few ms
}

void stand() {
  float zero[N] = {0, 0, 0, 0, 0, 0};
  servos::drive(zero, servos::speed());
  servos::release();   // the ramp carries on to standing at the speed setting
}

// ---- steering
// The integral's limits: steer is sign * integral, so sign -1 turns the steer's limits round.
float integLo() { return sign > 0 ? steerLo : -steerHi; }
float integHi() { return sign > 0 ? steerHi : -steerLo; }

void updateSteer(float raw) {
  float yaw = (raw + lastYaw) / 2;   // the stride: this step and the last (the first pairs with the start)
  lastYaw = raw;
  stride = yaw;
  if (fixedWalk) {
    steer = fixedSteer;
    return;
  }
  if (!steering) {
    steer = 0;
    return;
  }
  if (nYaws <= MAX_STEPS) {
    yaws[nYaws] = yaw;
    pushes[nYaws] = steer;   // what steered the step that just ended
    nYaws++;
  }
  sinceFlip++;
  const int n = FLIP_STEPS;
  if (gait == ROCK && lift > 0 && nYaws > 2 * n && sinceFlip >= n) {   // only when the feet really step
    const float *y = yaws + nYaws - 1;   // y[0] is this step, y[-k] k steps before
    float recent = y[0] - y[-n], before = y[-n] - y[-2 * n];
    bool sameWay = true, pushing = true;
    for (int k = 0; k <= n; k++)
      if (y[-k] * yaw <= 0) sameWay = false;
    for (int k = 0; k < n; k++) {
      float p = pushes[nYaws - 1 - k];
      if (fabsf(p) < FLIP_PUSH || p * sign * yaw <= 0) pushing = false;
    }
    if (sameWay && pushing && recent * yaw > 0 && fabsf(recent) > fabsf(before) + FLIP_FASTER) {
      sign = -sign;
      integ = 0;
      sinceFlip = 0;
      con.println("heading hold: steering made the turn worse on this floor, so it flipped its sign");
    }
  }
  integ = constrain(integ + KI_HEAD * yaw, integLo(), integHi());
  steer = constrain(sign * (KP_HEAD * yaw + integ), steerLo, steerHi);
}

void legAmps(float &aL, float &aR) {
  bool hips = leverNow == BOTH || leverNow == HIPS;
  float a = swing / 2, k = hips ? SWING_STEER * steer : 0;
  k = constrain(k, -1.0f, 1.0f);   // a fixed steer past 2.5 would swing a leg backwards
  aL = a * (1 + k);
  aR = a * (1 - k);
}

// + leans the walk left (la +, ra -)
float bias() { return leverNow == BOTH || leverNow == ANKLES ? -BIAS_STEER * steer : 0; }

// the time lever: how much faster this side goes (side +1 leaning left, -1 leaning right). Steer +
// is meant to turn right, so the robot lingers on its right foot: the left side speeds up, the right
// slows down. On the mat the rock turns left from it instead, which SIGN_ROCK takes care of.
float timeRate(int side) {
  if (leverNow != TIME) return 1;
  return constrain(1 + TIME_STEER * steer * side, 0.4f, 1.6f);
}

void stepDone(char side, float got, float ankle) {
  doneSteps++;
  float y = heading(), used = steer;
  updateSteer(y);
  // @step n side lean ankle heading steer sign stride lever: the steer this step walked with, the sign the
  // hold steers with (1 for a fixed steer, which has none), the stride mean (this step and the last) that
  // sets the next one, and the lever the steer goes through
  if (g_ui) con.printf("@step %d %c %.2f %.2f %.2f %.3f %d %.2f %s\n", doneSteps, side, got, ankle, y, used,
                       fixedWalk ? 1 : sign, stride, LEVER_NAME[leverNow]);
  else con.printf("step %d %c: lean %.1f, ankle %.1f, heading %+.1f (stride %+.1f), steer %+.2f\n", doneSteps, side, got,
                  ankle, y, stride, used);
}

// ---- the shuffle: poses, each held once every joint is there
// Pose i: 0 standing, then 3 a step (lean, swing, foot down), then standing again.
const char *shufflePose(int i, float *p) {
  for (int k = 0; k < N; k++) p[k] = 0;
  if (i == 0) return "standing, about to walk";
  if (i > 3 * steps) return "standing";
  int k = (i - 1) / 3, part = (i - 1) % 3;
  bool left = k % 2 == 0;                  // stand on the left foot, step with the right
  float al = left ? lean : -lean;          // la = +v, ra = -v leans the body over the left foot
  float aL, aR;
  legAmps(aL, aR);
  // the legs: where this step's swing leaves them, or the last step's before the swing
  int kk = part == 0 ? k - 1 : k;
  float hl = 0, hr = 0;
  if (kk >= 0) {
    bool lft = kk % 2 == 0;                // stood on the left: the left leg went back, the right forward
    hl = lft ? -aL : aL;
    hr = lft ? aR : -aR;
  }
  float ank = (part == 2 ? 0 : al) + bias();
  p[0] = p[1] = hl;
  p[3] = p[4] = hr;
  p[2] = ank;
  p[5] = -ank;
  if (part == 0) return left ? "lean onto the left foot" : "lean onto the right foot";
  if (part == 1) return left ? "swing the right leg forward" : "swing the left leg forward";
  return left ? "right foot down" : "left foot down";
}

bool tickShuffle(float roll) {   // false once it has finished
  if (fabsf(roll) > fabsf(peak)) peak = roll;
  if (!atPose && servos::arrived()) {
    atPose = true;
    atMs = millis();
  }
  uint32_t hold = holdMs;
  if (poseI >= 1 && poseI <= 3 * steps && (poseI - 1) % 3 != 2) {   // leaning on a foot or swinging over it
    bool onLeft = ((poseI - 1) / 3) % 2 == 0;
    hold = (uint32_t)(holdMs / timeRate(onLeft ? 1 : -1));
  }
  if (atPose && millis() - atMs >= hold) {
    if (poseI % 3 == 0 && poseI > 0) {   // a foot just went down: a step
      stepDone(doneSteps % 2 == 0 ? 'L' : 'R', fabsf(peak), lean);
      peak = 0;
    }
    poseI++;
    if (poseI > 3 * steps + 1) return false;
    atPose = false;
    float p[N];
    say(shufflePose(poseI, p));
    servos::drive(p, servos::speed());
  }
  return true;
}

// ---- the rock: a sine at the ankles, sized from the MPU every half rock; the legs swing with it
bool tickRock(float roll) {   // false once it has finished
  float prev = phase;
  phase += 2 * PI * freq * TICK * timeRate(sinf(prev) >= 0 ? 1 : -1);
  int side = sinf(prev) >= 0 ? 0 : 1;      // 0 leaning left, 1 leaning right
  peak = side == 0 ? fmaxf(peak, roll) : fminf(peak, roll);
  bool crossed = floorf(phase / PI) != floorf(prev / PI);
  if (crossed) {                           // a half rock ended: set that side's size
    caught = false;
    float got = side == 0 ? peak : -peak;
    lastPeaks[0] = lastPeaks[1];
    lastPeaks[1] = got;
    nPeaks++;
    if (state == WALKING) {
      float d = constrain(K_AMP * (tilt - got), -AMP_STEP, AMP_STEP);
      amp[side] = constrain(amp[side] + d, AMP_MIN, ANKLE_MAX);
    }
    half++;
    peak = 0;
    if (swinging > 0.99f && state == WALKING) {
      stepDone(side == 0 ? 'L' : 'R', got, amp[side]);
      if (doneSteps >= steps) {
        state = STOPPING;
        say("rocking to a stop");
      }
    }
  }
  float s = sinf(phase);
  // legs in after the warm-up (once the peaks are most of the way there), out when stopping
  bool ready = half >= WARM_HALVES &&
               (nPeaks < 2 || fminf(lastPeaks[0], lastPeaks[1]) >= 0.6f * tilt || half >= WARM_HALVES + 4);
  float in = TICK * 2 * freq;              // in or out over half a rock
  if (state == WALKING && ready) {
    if (swinging == 0) say("walking");
    swinging = fminf(1, swinging + in);
  } else if (state == STOPPING) {
    swinging = fmaxf(0, swinging - in);
  }
  float fade = 1;
  if (state == STOPPING && swinging <= 0) {
    state = SETTLING;
    settleS = 0;
  }
  if (state == SETTLING) {
    settleS += TICK;
    fade = fmaxf(0, 1 - settleS * freq);   // the ankles come back in over a rock
    if (fade <= 0) return false;
  }
  float a = (s >= 0 ? amp[0] : amp[1]) * s * fade + bias() * fade;
  // the catch: leaning further than asked, the ankles roll the body back at once, and the free
  // foot stays down for the rest of that rock
  float over = fabsf(roll) - (tilt + CATCH_OVER);
  if (over > 0) {
    a -= copysignf(K_CATCH * over, roll);
    caught = true;
  }
  float aL, aR;
  legAmps(aL, aR);
  float c = cosf(phase - LAG) * swinging;
  float hl = aL * c, hr = -aR * c;
  // lift: the free foot comes up at the top of each rock, thigh forward and shin back twice as far
  float u = caught ? 0 : s * lift * swinging;
  float ul = fmaxf(0, -u), ur = fmaxf(0, u);   // leaning left (u > 0): the right foot is the free one
  float p[N] = {hl + ul, hl + 2 * ul, a, hr + ur, hr + 2 * ur, -a};
  servos::drive(p, ROCK_DPS);
  return true;
}

void begin(Gait g) {
  gait = g;
  fixedWalk = fixedOn;
  steering = headingOn && !fixedWalk && imu::ok();
  leverNow = fixedWalk ? lever : g == ROCK && steering ? ROCK_LEVER : BOTH;   // hold off: no lever (both, at 0)
  if (headingOn && !fixedWalk && !imu::ok()) con.println("no MPU-6050: walking without heading hold");
  // start from what the last walk of this gait learned; a sliding walk always has its gait's own sign
  int fixed = g == SHUFFLE ? SIGN_SHUFFLE : rockSign;
  bool canFlip = g == ROCK && lift > 0;
  sign = canFlip ? learnedSign[g] : fixed;
  steerLo = -STEER_MAX;
  steerHi = steering && leverNow == TIME ? TIME_TOP : STEER_MAX;
  integ = sign == learnedSign[g] ? learned[g] : 0;   // learned under the other sign: start afresh
  integ = constrain(integ, integLo(), integHi());
  steer = steering ? constrain(sign * integ, steerLo, steerHi) : 0;
  if (fixedWalk) {
    steer = fixedSteer;
    con.printf("fixed steer %+.2f through %s, no heading hold (heading on ends the test)\n", steer,
               LEVER_SAY[lever]);
  } else if (steering && steer != 0) {
    con.printf("heading hold starts at steer %+.2f, from the last walk (heading reset forgets it)\n", steer);
  }
  if (steering && g == ROCK) con.printf("the rock's heading hold steers with %s, sign %+d, steer %+.1f to %+.1f\n",
                                        LEVER_SAY[leverNow], sign, steerLo, steerHi);
  lastYaw = stride = 0;
  sinceFlip = nYaws = doneSteps = 0;
  peak = 0;
  poseI = 0;
  atPose = false;
  phase = 0;
  amp[0] = amp[1] = ANKLE_START;
  lastPeaks[0] = lastPeaks[1] = 0;
  half = nPeaks = 0;
  swinging = settleS = 0;
  caught = false;
  float zero[N] = {0, 0, 0, 0, 0, 0};
  servos::drive(zero, servos::speed());
  state = STANDUP;
  stateMs = millis();
  say("standing up");
}

bool number(const char *s, float &out) {
  if (!s || !*s) return false;
  char *end = nullptr;
  out = strtof(s, &end);
  return *end == 0 && isfinite(out);
}

// the gyro still test ("heading still <s>"): the robot stands still while the board measures the gyro's
// drift for half a second, the way every walk starts, then keeps reading for <s> seconds. Whatever
// heading builds up is the gyro's creep, not turning: it tells whether a walk's drift is real.
int stillPhase = 0;                 // 0 off, 1 measuring the drift, 2 the test itself
uint32_t stillMs = 0, stillLen = 0;
float stillYaw0 = 0, stillDrift = 0, stillPitch = 0, stillRoll = 0;
const float STILL_MOVED = 3;        // degrees of pitch or roll that end the test: the robot was moved

bool canWalk() {
  if (stillPhase) {
    con.println("the gyro still test is running: walk once it has finished");
    return false;
  }
  if (servos::benchMode()) {
    con.println("not in bench mode: the servos are meant to be loose");
    return false;
  }
  if (imu::busy()) {
    con.println("the MPU is busy calibrating: walk once it has finished");
    return false;
  }
  return true;
}

}  // namespace

namespace walk {

bool active() { return state != IDLE || stillPhase; }

void stop(const char *why) {
  if (stillPhase) {
    stillPhase = 0;
    con.printf("gyro still test stopped: %s\n", why);
    if (g_ui) con.println("@still stopped");
  }
  if (state == IDLE) return;
  stand();
  finish("stopped", why);
  con.println("back to standing");
}

void init() { loadLearned(); }

void uiState() {
  con.printf("@heading %d\n", headingOn);
  sayLearned();
  sayFixed();
}

bool command(char *line) {
  char *save = nullptr;
  char *cmd = strtok_r(line, " \t", &save);
  if (!cmd) return false;
  char *arg[5];
  for (int k = 0; k < 5; k++) arg[k] = strtok_r(nullptr, " \t", &save);

  if (!strcmp(cmd, "heading")) {
    if (arg[0] && !strcmp(arg[0], "reset")) {
      learned[SHUFFLE] = learned[ROCK] = 0;
      learnedSign[SHUFFLE] = SIGN_SHUFFLE;
      learnedSign[ROCK] = rockSign;
      saveLearned();
      con.println("heading hold forgot the steer it learned: the next walks start from 0");
      sayLearned();
      return true;
    }
    if (arg[0] && !strcmp(arg[0], "still")) {   // heading still [seconds]: the gyro's creep, standing still
      float secs = 10;
      if (arg[1] && (!number(arg[1], secs) || secs < 1 || secs > 120)) {
        con.println("usage: heading still 10   (1 to 120 seconds; the robot must not move)");
        return true;
      }
      if (state != IDLE || stillPhase) {
        con.println("not now: a walk or a still test is running");
        return true;
      }
      if (!imu::ok() || imu::busy()) {
        con.println(imu::ok() ? "the MPU is busy calibrating: test once it has finished"
                              : "the still test needs the MPU-6050");
        return true;
      }
      stillLen = (uint32_t)(secs * 1000);
      stillYaw0 = imu::yaw();
      stillPitch = imu::pitch();
      stillRoll = imu::roll();
      stillMs = millis();
      stillPhase = 1;
      con.printf("gyro still test: keep the robot still for %.1f s\n", secs + STILL_MS / 1000.0f);
      if (g_ui) con.printf("@still run %.1f\n", secs + STILL_MS / 1000.0f);
      return true;
    }
    if (arg[0] && !strcmp(arg[0], "fixed")) {   // heading fixed <steer> [both|ankles|hips|time] | heading fixed off
      float v = 0;
      int lv = -1;
      if (arg[1] && !strcmp(arg[1], "off")) {
        fixedOn = false;
        con.printf("fixed steer off: heading hold is %s\n", headingOn ? "on" : "off");
        sayFixed();
        return true;
      }
      if (!arg[2]) lv = BOTH;
      for (int k = 0; k < 4 && arg[2]; k++)
        if (!strcmp(arg[2], LEVER_NAME[k])) lv = k;
      if (!arg[1] || !number(arg[1], v) || fabsf(v) > FIXED_MAX || lv < 0) {
        con.printf("usage: heading fixed 1 (ankles and hips), heading fixed -0.5 ankles, heading fixed 1 hips, "
                   "heading fixed 1 time, heading fixed off. Steer -%.0f to %.0f, + turns right; 1 is full steer.\n",
                   FIXED_MAX, FIXED_MAX);
        return true;
      }
      fixedOn = true;
      fixedSteer = v;
      lever = (Lever)lv;
      con.printf("every walk now steers a fixed %+.2f through %s, with no heading hold: a test. heading on (or off) "
                 "ends it\n", v, LEVER_SAY[lv]);
      sayFixed();
      return true;
    }
    if (arg[0] && !strcmp(arg[0], "rocksign")) {   // which way a + steer is taken in the rock (until a restart)
      if (!arg[1] || (strcmp(arg[1], "1") && strcmp(arg[1], "-1"))) {
        con.printf("the rock steers with sign %+d. usage: heading rocksign 1, or heading rocksign -1\n", rockSign);
        return true;
      }
      rockSign = atoi(arg[1]);
      learned[ROCK] = 0;   // learned the other way round: start afresh
      learnedSign[ROCK] = rockSign;
      saveLearned();
      con.printf("the rock now steers with sign %+d%s; its learned steer is forgotten\n", rockSign,
                 rockSign < 0 ? " (reversed)" : "");
      sayLearned();
      return true;
    }
    if (!arg[0] || (strcmp(arg[0], "on") && strcmp(arg[0], "off"))) {
      con.printf("heading hold is %s%s, learned steer: shuffle %+.2f, rock %+.2f, rock sign %+d. usage: heading on, "
                 "heading off, heading reset, heading rocksign 1|-1, heading fixed <steer> [both|ankles|hips|time], heading still <secs>\n",
                 headingOn ? "on" : "off", fixedOn ? " (but a fixed steer is set)" : "",
                 learnedSign[SHUFFLE] * learned[SHUFFLE], learnedSign[ROCK] * learned[ROCK], rockSign);
      return true;
    }
    headingOn = !strcmp(arg[0], "on");
    if (fixedOn) con.println("fixed steer off");
    fixedOn = false;
    con.printf("heading hold %s\n", headingOn ? "on: the gyro steers every walk" : "off");
    if (g_ui) uiState();
  } else if (!strcmp(cmd, "walk")) {
    // walk <steps> [lean] [swing] [hold ms]: the robot on the floor, standing; speed sets the pace
    float v[4] = {6, 12, 20, 150};
    for (int k = 0; k < 4; k++)
      if (arg[k] && !number(arg[k], v[k])) {
        con.println("usage: walk 6, or walk <steps> <lean> <swing> <hold ms>   (6 12 20 150)");
        return true;
      }
    if (!canWalk()) return true;
    steps = (int)constrain(v[0], 1.0f, (float)MAX_STEPS);
    lean = constrain(v[1], 3.0f, 18.0f);
    swing = constrain(v[2], 4.0f, 40.0f);
    holdMs = (uint32_t)constrain(v[3], 0.0f, 1000.0f);
    con.printf("walking %d steps: lean %.0f, swing %.0f, hold %u ms, at %.0f deg/s, heading hold %s. s holds, c stands, x limp\n",
               steps, lean, swing, (unsigned)holdMs, servos::speed(), headingOn ? "on" : "off");
    begin(SHUFFLE);
  } else if (!strcmp(cmd, "rock")) {
    // rock <steps> [swing] [tilt] [freq] [lift]
    float v[5] = {10, 30, 9, 1.3f, 0};
    for (int k = 0; k < 5; k++)
      if (arg[k] && !number(arg[k], v[k])) {
        con.println("usage: rock 10, or rock <steps> <swing> <tilt> <freq> <lift>   (10 30 9 1.3 0)");
        return true;
      }
    if (!canWalk()) return true;
    if (!imu::ok()) {
      con.println("the rock needs the MPU-6050: it sizes every rock from the lean it measures");
      return true;
    }
    steps = (int)constrain(v[0], 1.0f, (float)MAX_STEPS);
    swing = constrain(v[1], 0.0f, 40.0f);
    tilt = constrain(v[2], 4.0f, 14.0f);
    freq = constrain(v[3], 0.6f, 2.0f);
    lift = constrain(v[4], 0.0f, 25.0f);
    con.printf("rocking %d steps: swing %.0f, tilt %.1f, %.2f a second, lift %.0f, heading hold %s. s holds, c stands, x limp\n",
               steps, swing, tilt, freq, lift, headingOn ? "on" : "off");
    begin(ROCK);
  } else {
    return false;
  }
  return true;
}

void update() {
  if (stillPhase && (servos::busy() || fabsf(imu::pitch() - stillPitch) > STILL_MOVED ||
                     fabsf(imu::roll() - stillRoll) > STILL_MOVED))
    stop("the robot moved, and the test needs it still");
  if (stillPhase == 1 && millis() - stillMs >= STILL_MS) {
    stillDrift = (imu::yaw() - stillYaw0) * 1000.0f / (millis() - stillMs);
    stillYaw0 = imu::yaw();
    stillMs = millis();
    stillPhase = 2;
  } else if (stillPhase == 2 && millis() - stillMs >= stillLen) {
    float secs = (millis() - stillMs) / 1000.0f;
    float raw = imu::yaw() - stillYaw0, crept = raw - stillDrift * secs;
    stillPhase = 0;
    con.printf("gyro still test, %.0f s: the heading crept %+.2f deg the way a walk corrects it (%+.2f a second), "
               "%+.2f deg raw. A 10-step rock takes about 4 s.\n", secs, crept, crept / secs, raw);
    if (g_ui) con.printf("@still %.1f %.3f %.3f\n", secs, crept, raw);
  }
  if (state == IDLE) return;
  if (millis() - lastTick < TICK_MS) return;
  lastTick = millis();
  if (!servos::driving()) {   // another command took the servos: it wins
    finish("stopped", "the servos were given another command");
    return;
  }
  float roll = imu::roll() - roll0, pitch = imu::pitch() - pitch0;
  if (state == STANDUP) {
    if (servos::arrived()) {
      state = STILL;
      stateMs = millis();
      yaw0 = imu::yaw();
      sumRoll = sumPitch = 0;
      nStill = 0;
      say("standing still: measuring the gyro");
    } else if (millis() - stateMs > STANDUP_MS) {
      stand();
      finish("stopped", "the servos never got to standing");
    }
    return;
  }
  if (state == STILL) {
    sumRoll += imu::roll();
    sumPitch += imu::pitch();
    nStill++;
    if (millis() - stateMs < STILL_MS) return;
    roll0 = sumRoll / nStill;
    pitch0 = sumPitch / nStill;
    yawDrift = (imu::yaw() - yaw0) * 1000.0f / (millis() - stateMs);
    yaw0 = imu::yaw();
    yawMs = millis();
    state = WALKING;
    if (gait == ROCK) say("rocking in place");
    return;
  }
  if (imu::ok() && (fabsf(roll) > FALL_ROLL || fabsf(pitch) > FALL_PITCH)) {
    char x[] = "x";
    servos::command(x);   // limp: nothing strains against the floor
    char why[48];
    snprintf(why, sizeof why, "pitch %+.0f, roll %+.0f", pitch, roll);
    finish("fell", why);
    return;
  }
  bool going = gait == SHUFFLE ? tickShuffle(roll) : tickRock(roll);
  if (!going) {
    stand();
    float h = steering ? heading() : 0;
    char why[48];
    snprintf(why, sizeof why, "%d steps, heading %+.1f", doneSteps, h);
    finish("finished", why);
  }
}

}  // namespace walk
