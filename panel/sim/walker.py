"""The walker the firmware runs (firmware/src/walk.cpp), line for line, so a gait tuned here runs the
same on the robot. Angles are the firmware's degrees; it is ticked every 20 ms like the board.

Two gaits:

    shuffle   the old walk: lean over one foot with both ankles, swing the legs (knee = hip), put
              the foot down, swap; each pose held `hold` ms once the joints are there
    rock      the robot rocks from side to side in rhythm, so its own swing carries the weight over
              each foot in turn (a slow lean can't: the free foot's edge props the body up). The
              ankles follow a sine; each side's size is set from the peak lean the MPU measured on
              that side last time, aiming for `tilt`, and a lean past tilt + 3 is caught at once.
              It rocks in place first, then the legs swing with the rock (knee = hip, `lag` degrees
              behind it), and it rocks to a stop. `lift` also raises the free foot at the top of each
              rock (thigh forward, shin folded back twice as far): real steps, but see FLIP below.

On the fitted sim (2026-12-07: soft, slow servos, 5 degrees of ankle play) neither gait lifts a foot
without `lift`: they slide. Over 12 randomized robots, 16 steps, swing 30: the shuffle goes 237 mm,
the rock (1.3 Hz, lag -30) 199 mm in about two thirds of the time, nothing falls.

Both steer with the gyro (heading hold). The yaw since the start of the walk sets a steer, -1..1
(+ turns right), which does two things: it leans the whole walk a little to one side with both ankles
(the strong one: the foot that carries more weight is the one the robot pivots on, which is why a
3 degree ankle error turns the robot about 13 degrees in 16 steps), and it shortens one leg's swing
and lengthens the other's (weak, but it doesn't change the lean). That is the shuffle's. The rock's
steer lingers on one foot instead (ROCK_LEVER, time), with its sign reversed (SIGN_ROCK): on the robot
that is what turned it, the other way from this sim.

It steers on the stride: the mean of this step's heading and the last one's (the first step pairs with
the start, 0). The real robot's body twists about 5 degrees each way every shuffle step and 10 every
rock (the first real walks, 2026-12-07), so one step's heading swings with the side it ended on, and
steering on it flipped the steer every step. stride=False is that old way, kept to compare.

The steer carries over between walks: pass the last walk's learned() as integ and sign, and the walk
starts with that steer instead of building it up from 0 while the robot drifts (walk.cpp keeps it per
gait, in flash so a restart keeps it; "heading reset" forgets it).

A fixed steer is heading=False with steer=<value>: every step walks with it and nothing is learned
(walk.cpp "heading fixed <steer> [both|ankles|hips|time]"). lever="ankles" or "hips" uses one lever only,
to tell which one turns the robot: on the robot (2026-12-08) the rock ignored the hold's steer in either
sign. lever="time" is a third: the robot lingers on one foot (the rock's half towards the turn runs
slower, the shuffle holds its lean and swing longer on that foot). The rock's hold steers with it, sign
-1 (2026-12-09, see SIGN_ROCK): on the robot it turned the rock most, the other way from this sim.
"""
import math

TICK = 0.020
# heading hold
KP_HEAD = 0.05          # steer per degree of heading error
KI_HEAD = 0.015         # steer added per step, per degree still off
STEER_MAX = 1.0
SWING_STEER = 0.4       # at full steer one leg swings 40 % less and the other 40 % more
# the time lever at steer 1: one side runs at 0.4 x speed, the other at 1.6 x. It was 0.4: on the robot
# (2026-12-09) time -1 only just cancelled the rock's drift. 24 randomized robots here at 0.6: none fell.
TIME_STEER = 0.6
ROCK_LEVER = "time"     # what the rock's heading hold steers with (walk.cpp ROCK_LEVER); the shuffle's: both
# The hold's time lever goes no further than this toward the right foot (steer +), and its integral stops
# there too: on the robot (2026-12-10) time +0.5 turned the rock left 1 degree a step more than none, time +1
# not at all. Fixed steers still go to 1 (walk.cpp TIME_TOP).
TIME_TOP = 0.5
# At full steer both ankles lean the walk this many degrees to the turn's side. It was 4: on the robot
# (2026-12-07) full steer only just stopped the shuffle's drift, and steers under about 0.8 did nothing.
BIAS_STEER = 6.0
# Which way a steer turns depends on how the robot walks. On the robot a + steer turns the shuffle right
# (sliding feet: the loaded foot is the pivot). The rock is unsettled: on the robot it turned left faster
# at full + steer in 4 runs of 6 (late in the walk, when its drift speeds up anyway); here a reversed
# rock (-1) steers the wrong way, worst 43 degrees over four walks, so it keeps +1 (walk.cpp:
# "heading rocksign -1" tries the other). 2026-12-08: on the robot the rock ignored the steer in either
# sign (448 steps, 0.06 +- 0.12 degrees a step per unit of steer); the sim is wrong there.
# 2026-12-09, one lever at a time on the robot's silicone mat (rock 10 30 11 1.3 0, + = left): hold off
# +1.99 degrees a step, time +1 +2.36, time -1 -0.13 (straight), ankles +1.36 to +4.10, hips +0.59 to
# +1.60. Every lever turns the robot's rock the other way from here, time the most, so the rock's hold
# steers with time and sign -1. Here that steers the wrong way: on this sim time turns the rock the way
# it was meant to (-0.44 degrees a step per unit at TIME_STEER 0.4, the ankles -0.83), on the mat's
# grip, on a softer floor, and with any one trim off by 3 or 4 degrees. The sim can't be trusted for
# the rock's steering.
# The walker flips the sign itself (steering hard against a
# turn that keeps speeding up) only when the feet really step, the rock with lift: on the shuffle and
# the rock it misfired when the steer was only too weak.
SIGN_SHUFFLE, SIGN_ROCK = 1, -1
FLIP_STEPS = 4          # steps compared, and the fewest between two flips
FLIP_PUSH = 0.5         # steering at least this hard the whole time
FLIP_FASTER = 1.0       # and the heading ran away this many degrees more than in the steps before
# rock
ANKLE_MAX = 18.0        # the inward limit: further in, the soles touch
ANKLE_START = 8.0
AMP_MIN = 4.0
K_AMP = 0.6             # degrees of ankle per degree the peak lean was short
AMP_STEP = 2.5          # most the ankle size changes in one half-cycle
CATCH_OVER = 3.0        # leaning this far past tilt: the catch starts
K_CATCH = 1.5           # degrees of ankle back per degree past that
WARM_HALVES = 2         # rock in place this many half-cycles before stepping
# safety
FALL_ROLL = 30.0
FALL_PITCH = 40.0


class Walker:
    """Ticked every 20 ms with the board's pitch, roll and yaw (deg; yaw + = turned left since start).
    tick() returns the six targets (lh lk la rh rk ra), or None when it has finished or given up."""

    def __init__(self, gait="rock", steps=10, swing=20.0, lean=12.0, hold_ms=150, speed=120.0,
                 tilt=9.0, freq=1.3, lag_deg=-30.0, heading=True, steer=0.0, lift=0.0, lift_lag_deg=0.0, sign=None,
                 stride=True, integ=0.0, lever="both"):
        self.gait, self.steps, self.swing, self.lean = gait, steps, swing, lean
        self.hold, self.speed = hold_ms / 1000.0, speed
        self.tilt, self.freq, self.lag = tilt, freq, math.radians(lag_deg)
        self.heading, self.steer0 = heading, steer
        assert lever in ("both", "ankles", "hips", "time"), lever
        # walk.cpp begin(): the hold steers the rock with ROCK_LEVER; a fixed steer (heading off) with lever
        self.lever = ROCK_LEVER if heading and gait == "rock" else lever
        self.lift, self.lift_lag = lift, math.radians(lift_lag_deg)
        # walk.cpp begin(): the last walk's integral and sign; a sliding walk always has its gait's own sign
        fixed = SIGN_SHUFFLE if gait == "shuffle" else SIGN_ROCK
        self.can_flip = gait == "rock" and lift > 0
        learned_sign = fixed if sign is None else sign
        self.sign = learned_sign if self.can_flip else fixed
        self.steer_lo = -STEER_MAX
        self.steer_hi = TIME_TOP if heading and self.lever == "time" else STEER_MAX
        self.integ = integ if self.sign == learned_sign else 0.0
        self.integ = max(self.integ_lo(), min(self.integ_hi(), self.integ))
        self.steer = steer + (max(self.steer_lo, min(self.steer_hi, self.sign * self.integ)) if heading else 0.0)
        self.yaws, self.pushes, self.since_flip, self.flips = [], [], 0, 0   # yaws: stride means
        self.use_stride, self.last_yaw, self.stride = stride, 0.0, 0.0
        self.done_steps = 0
        self.state = "start"
        self.why = ""
        self.log = []           # (step, side, peak lean, ankle, yaw, steer)
        # shuffle
        self.pose_i, self.at_since, self.target = 0, None, [0.0] * 6
        # rock
        self.phase = 0.0
        self.amp = [ANKLE_START, ANKLE_START]     # ankle size leaning left, leaning right
        self.peak = 0.0
        self.half = 0                             # half-cycles started
        self.swinging = 0.0                       # 0..1, eases the legs in and out
        self.peaks = []
        self.caught = False
        self.settle = 0.0

    # ---- steering
    def integ_lo(self):
        """The integral's limits (walk.cpp integLo/integHi): steer is sign * integral."""
        return self.steer_lo if self.sign > 0 else -self.steer_hi

    def integ_hi(self):
        return self.steer_hi if self.sign > 0 else -self.steer_lo

    def update_steer(self, raw):
        yaw = (raw + self.last_yaw) / 2 if self.use_stride else raw   # walk.cpp: the stride
        self.last_yaw = raw
        self.stride = yaw
        if not self.heading:
            self.steer = self.steer0
            return
        self.yaws.append(yaw)
        self.pushes.append(self.steer)        # what steered the step that just ended
        self.since_flip += 1
        n = FLIP_STEPS
        if self.can_flip and len(self.yaws) > 2 * n and self.since_flip >= n:   # only when the feet really step
            y, p = self.yaws, self.pushes[-n:]
            recent, before = y[-1] - y[-1 - n], y[-1 - n] - y[-1 - 2 * n]
            same_way = all(v * yaw > 0 for v in y[-n - 1:])
            pushing = all(abs(v) >= FLIP_PUSH and v * self.sign * yaw > 0 for v in p)
            if same_way and pushing and recent * yaw > 0 and abs(recent) > abs(before) + FLIP_FASTER:
                self.sign = -self.sign
                self.integ = 0.0
                self.since_flip = 0
                self.flips += 1
        self.integ += KI_HEAD * yaw
        self.integ = max(self.integ_lo(), min(self.integ_hi(), self.integ))
        self.steer = max(self.steer_lo, min(self.steer_hi, self.steer0 + self.sign * (KP_HEAD * yaw + self.integ)))

    def learned(self):
        """What the next walk of this gait starts from (walk.cpp finish()): None after a fall."""
        return None if self.state == "fell" or not self.heading else (self.integ, self.sign)

    def leg_amps(self):
        a = self.swing / 2
        k = SWING_STEER * self.steer if self.lever in ("both", "hips") else 0.0
        k = max(-1.0, min(1.0, k))          # walk.cpp: a fixed steer past 2.5 would swing a leg backwards
        return a * (1 + k), a * (1 - k)     # left, right

    def bias(self):
        return -BIAS_STEER * self.steer if self.lever in ("both", "ankles") else 0.0   # + leans left (la +, ra -)

    def time_rate(self, side):
        """The time lever: how much faster this side goes (+1 leaning left, -1 leaning right). Steer + turns
        right, so the robot lingers on its right foot (walk.cpp timeRate)."""
        if self.lever != "time":
            return 1.0
        return max(0.4, min(1.6, 1 + TIME_STEER * self.steer * side))

    # ---- one tick
    def tick(self, pitch, roll, yaw, angles):
        if abs(roll) > FALL_ROLL or abs(pitch) > FALL_PITCH:
            self.state, self.why = "fell", f"fell over (pitch {pitch:+.0f}, roll {roll:+.0f})"
            return None
        if self.gait == "shuffle":
            return self.tick_shuffle(roll, yaw, angles)
        return self.tick_rock(roll, yaw)

    # ---- shuffle: poses, each held once every joint is there
    def shuffle_pose(self, i):
        """Pose i of the walk: 0 stand, then 3 per step (lean, swing, down), then stand."""
        n = self.steps
        if i == 0 or i > 3 * n:
            return [0.0] * 6, "standing"
        k, part = divmod(i - 1, 3)
        left = k % 2 == 0
        al = self.lean if left else -self.lean
        aL, aR = self.leg_amps()
        # the legs: where this step's swing leaves them (or the last step's, before the swing)
        def legs(after):
            kk = k if after else k - 1
            if kk < 0:
                return 0.0, 0.0
            lft = kk % 2 == 0          # stood on the left: the left leg went back, the right forward
            return (-aL, aR) if lft else (aL, -aR)
        b = self.bias()
        if part == 0:
            hl, hr = legs(False)
            return [hl, hl, al + b, hr, hr, -al - b], "lean onto the left foot" if left else "lean onto the right foot"
        if part == 1:
            hl, hr = legs(True)
            return [hl, hl, al + b, hr, hr, -al - b], "swing the right leg forward" if left else "swing the left leg forward"
        hl, hr = legs(True)
        return [hl, hl, b, hr, hr, -b], "right foot down" if left else "left foot down"

    def tick_shuffle(self, roll, yaw, angles):
        if self.state == "start":
            self.state = "walking"
            self.target, _ = self.shuffle_pose(0)
        if abs(roll) > abs(self.peak):
            self.peak = roll
        there = all(abs(a - t) < 0.3 for a, t in zip(angles, self.target))
        if there and self.at_since is None:
            self.at_since = 0.0
        if self.at_since is not None:
            self.at_since += TICK
            hold = self.hold
            if 1 <= self.pose_i <= 3 * self.steps and (self.pose_i - 1) % 3 != 2:   # on a foot, or swinging over it
                hold = self.hold / self.time_rate(1 if ((self.pose_i - 1) // 3) % 2 == 0 else -1)
            if self.at_since >= hold:
                if self.pose_i % 3 == 0 and self.pose_i > 0:          # a foot just went down: a step
                    self.done_steps += 1
                    self.log.append((self.done_steps, "L" if self.done_steps % 2 else "R", abs(self.peak), self.lean, yaw, self.steer))
                    self.peak = 0.0
                    self.update_steer(yaw)
                self.pose_i += 1
                if self.pose_i > 3 * self.steps + 1:
                    self.state = "done"
                    return None
                self.at_since = None
                self.target, _ = self.shuffle_pose(self.pose_i)
        return list(self.target)

    # ---- rock: a sine at the ankles, the legs a quarter cycle behind
    def tick_rock(self, roll, yaw):
        if self.state == "start":
            self.state = "walking"
        prev = self.phase
        self.phase += 2 * math.pi * self.freq * TICK * self.time_rate(1 if math.sin(prev) >= 0 else -1)
        side = 0 if math.sin(prev) >= 0 else 1                 # 0 leaning left, 1 leaning right
        self.peak = max(self.peak, roll) if side == 0 else min(self.peak, roll)
        crossed = math.floor(self.phase / math.pi) != math.floor(prev / math.pi)
        if crossed:                                             # a half-cycle ended: set that side's size
            self.caught = False
            got = self.peak if side == 0 else -self.peak
            self.peaks.append(got)
            if self.state == "walking":
                d = max(-AMP_STEP, min(AMP_STEP, K_AMP * (self.tilt - got)))
                self.amp[side] = max(AMP_MIN, min(ANKLE_MAX, self.amp[side] + d))
            self.half += 1
            self.peak = 0.0
            if self.swinging > 0.99 and self.state == "walking":
                self.done_steps += 1
                self.log.append((self.done_steps, "LR"[side], got, self.amp[side], yaw, self.steer))
                self.update_steer(yaw)
                if self.done_steps >= self.steps:
                    self.state = "stopping"
        s = math.sin(self.phase)
        # legs in after the warm-up (once the peaks are most of the way there), out when stopping
        ready = self.half >= WARM_HALVES and (len(self.peaks) < 2 or min(self.peaks[-2:]) >= 0.6 * self.tilt
                                                or self.half >= WARM_HALVES + 4)
        step = TICK * 2 * self.freq                             # in or out over half a cycle
        if self.state == "walking" and ready:
            self.swinging = min(1.0, self.swinging + step)
        elif self.state == "stopping":
            self.swinging = max(0.0, self.swinging - step)
        fade = 1.0
        if self.state == "stopping" and self.swinging <= 0.0:
            self.state = "settling"
            self.settle = 0.0
        if self.state == "settling":
            self.settle += TICK
            fade = max(0.0, 1.0 - self.settle * self.freq)      # ankles out over a cycle
            if fade <= 0.0:
                self.state = "done"
                return None
        a = (self.amp[0] if s >= 0 else self.amp[1]) * s * fade + self.bias() * fade
        # the catch: leaning further than asked, the ankles roll the body back at once, and the free
        # foot stays down for the rest of that rock
        over = abs(roll) - (self.tilt + CATCH_OVER)
        if over > 0:
            a -= math.copysign(K_CATCH * over, roll)
            self.caught = True
        aL, aR = self.leg_amps()
        c = math.cos(self.phase - self.lag) * self.swinging
        hl, hr = aL * c, -aR * c
        # the free foot comes up at the top of each rock: thigh forward, shin folded back twice as far
        u = 0.0 if self.caught else math.sin(self.phase - self.lift_lag) * self.lift * self.swinging
        ul, ur = max(0.0, -u), max(0.0, u)     # leaning left (u > 0): the right foot is the free one
        return [hl + ul, hl + 2 * ul, a, hr + ur, hr + 2 * ur, -a]
