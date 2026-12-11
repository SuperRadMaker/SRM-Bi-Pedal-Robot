"""The biped in MuJoCo, wired the way the real one is, and a training environment for walking.

Two layers:

    BipedSim   the model (biped.xml) plus what the board does between a command and the servos:
               the firmware's ramp (targets move at "speed" degrees per second, a step every 20 ms),
               its range limits and fold guard (knee - hip <= 85), and the MPU's complementary filter
               (the same pitch and roll the board reports). Angles in and out are the firmware's,
               in degrees, so anything that runs here runs on the robot as "pose ..." lines.

    BipedEnv   a reinforcement-learning environment on top (the gymnasium API: reset() and step()).
               It sees only what the robot can sense: the board's pitch and roll, the gyro, the
               accelerometer and the angles it has sent the servos (an SG90 reports nothing back).
               It acts by setting the six joint targets 25 times a second, the rate the Biped Suite
               link runs at. Every episode varies the guessed physics (friction, servo stiffness and
               strength, gearbox inertia and friction, masses, calibration error, IMU noise, a frame
               of lag) so a gait can't lean on any one guess.

    py -3.13 biped_env.py            # a short random-action run: checks the environment end to end

Needs the mujoco and numpy packages; gymnasium is optional (the env subclasses gymnasium.Env when
it's installed, so trainers that want one get one).
"""
import math
import os

import mujoco
import numpy as np

try:
    import gymnasium as gym
    from gymnasium import spaces
except ImportError:      # the env still works, it just isn't a gymnasium.Env
    gym = spaces = None

HERE = os.path.dirname(os.path.abspath(__file__))
XML = os.path.join(HERE, "biped.xml")
KEYS = ["lh", "lk", "la", "rh", "rk", "ra"]
G = 9.81

FIRMWARE_TICK = 0.020     # servos.cpp: TICK 20 ms
IMU_TAU = 0.005 * 0.98 / 0.02   # imu.cpp: BLEND 0.98 at 200 Hz, as a time constant (0.245 s)
FOLD_MAX = 85.0


def quat_to_pitch_roll(q):
    """Body pitch (+ nose down) and roll (+ left side down) in degrees, from a w x y z quaternion."""
    w, x, y, z = q
    # robot "up" (0 0 1) and "forward" (1 0 0) in world coordinates
    up = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
    fwd = np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])
    left = np.cross(up, fwd)
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, -fwd[2]))))
    roll = math.degrees(math.asin(max(-1.0, min(1.0, -left[2]))))
    return pitch, roll


class BipedSim:
    """The model and the board's behaviour. Angles in degrees, the firmware's convention."""

    def __init__(self, xml=XML, speed_dps=120.0):
        self.model = mujoco.MjModel.from_xml_path(xml)
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.dt = m.opt.timestep
        self.speed_dps = speed_dps
        self.jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, k) for k in KEYS]
        self.qadr = np.array([m.jnt_qposadr[j] for j in self.jid])
        self.vadr = np.array([m.jnt_dofadr[j] for j in self.jid])
        self.lo = np.degrees(m.jnt_range[self.jid, 0])
        self.hi = np.degrees(m.jnt_range[self.jid, 1])
        self.imu_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "imu")
        self.body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "body")

        def sensor(name):
            i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, name)
            return slice(m.sensor_adr[i], m.sensor_adr[i] + m.sensor_dim[i])
        self.s_acc, self.s_gyro = sensor("imu_acc"), sensor("imu_gyro")
        self.s_quat, self.s_vel = sensor("body_quat"), sensor("body_vel")
        self.s_touch = [sensor("L_touch"), sensor("R_touch")]
        self.s_torque = [sensor(f"{k}_torque") for k in KEYS]
        self.weight = float(sum(m.body_mass)) * G
        # extra error between what the board sends and where the joint goes (calibration residual)
        self.offset = np.zeros(6)
        self.imu_noise = (0.0, 0.0)     # accel (g), gyro (deg/s) standard deviations
        self.gyro_bias = np.zeros(3)
        self.rng = np.random.default_rng()
        self.reset()

    # -- the board
    def clip(self, target):
        """The firmware's limits: each joint's range, and the knee never folds past hip + 85."""
        t = np.clip(np.asarray(target, dtype=float), self.lo, self.hi)
        for h, k in ((0, 1), (3, 4)):
            t[k] = min(t[k], t[h] + FOLD_MAX)
        return t

    def reset(self, pose=None, height=0.0005):
        mujoco.mj_resetData(self.model, self.data)
        pose = np.zeros(6) if pose is None else self.clip(pose)
        self.data.qpos[2] = height
        self.data.qpos[self.qadr] = np.radians(pose + self.offset)
        self.angle = pose.copy()       # what the board is sending now
        self.target = pose.copy()      # where it is ramping to
        self.data.ctrl[:] = np.radians(pose + self.offset)
        self.since_tick = 0.0
        mujoco.mj_forward(self.model, self.data)
        self.pitch, self.roll = quat_to_pitch_roll(self.data.sensordata[self.s_quat])
        self.yaw = 0.0
        self.time = 0.0

    def command(self, target):
        """Like "pose a b c d e f": the board ramps there at speed_dps."""
        self.target = self.clip(target)

    def step(self, seconds):
        n = max(1, int(round(seconds / self.dt)))
        for _ in range(n):
            self.since_tick += self.dt
            if self.since_tick >= FIRMWARE_TICK - 1e-9:
                self.since_tick -= FIRMWARE_TICK
                move = self.speed_dps * FIRMWARE_TICK
                self.angle = self.angle + np.clip(self.target - self.angle, -move, move)
                self.data.ctrl[:] = np.radians(self.angle + self.offset)
            mujoco.mj_step(self.model, self.data)
            self.time += self.dt
            self.imu_update()

    # -- the MPU, as the board sees it
    def imu_raw(self):
        """Accelerometer (g) and gyro (deg/s) in the robot's axes, with the IMU's noise."""
        d = self.data.sensordata
        acc = d[self.s_acc] / G
        gyro = np.degrees(d[self.s_gyro]) + self.gyro_bias
        if self.imu_noise[0]:
            acc = acc + self.rng.normal(0, self.imu_noise[0], 3)
            gyro = gyro + self.rng.normal(0, self.imu_noise[1], 3)
        return acc, gyro

    def imu_update(self):
        acc, gyro = self.imu_raw()
        blend = IMU_TAU / (IMU_TAU + self.dt)
        a_pitch = math.degrees(math.atan2(-acc[0], math.hypot(acc[1], acc[2])))
        a_roll = math.degrees(math.atan2(-acc[1], acc[2]))
        self.pitch = blend * (self.pitch + gyro[1] * self.dt) + (1 - blend) * a_pitch
        self.roll = blend * (self.roll - gyro[0] * self.dt) + (1 - blend) * a_roll
        self.yaw += gyro[2] * self.dt      # imu.cpp: the heading, gyro only (+ = turned left)

    # -- the truth, which only the sim knows
    def true_pitch_roll(self):
        return quat_to_pitch_roll(self.data.sensordata[self.s_quat])

    def joint_deg(self):
        return np.degrees(self.data.qpos[self.qadr])

    def body_pos(self):
        return self.data.xpos[self.body].copy()

    def body_vel(self):
        """Body velocity in world coordinates, m/s."""
        return self.data.sensordata[self.s_vel].copy()

    def imu_height(self):
        return float(self.data.site_xpos[self.imu_site][2])

    def foot_load(self):
        """Fraction of the robot's weight on the left and right soles."""
        return [float(self.data.sensordata[s][0]) / self.weight for s in self.s_touch]

    def torques(self):
        return np.array([float(self.data.sensordata[s][0]) for s in self.s_torque])


class _Base(gym.Env if gym else object):
    pass


class BipedEnv(_Base):
    """Walk forward at a commanded speed without falling, on the robot's own senses.

    observation (23): board pitch and roll (rad), gyro (rad/s, 3), accelerometer (g, 3), the six
        angles the board is sending (rad), the previous action (6), a gait clock (sin, cos) and the
        commanded speed (m/s)
    action (6): each joint's target as an offset from standing straight, -1..1 times SCALE degrees
    """

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 25}
    SCALE = np.array([35.0, 50.0, 18.0, 35.0, 50.0, 18.0])   # degrees per unit of action

    def __init__(self, xml=XML, control_hz=25, speed_dps=120.0, episode_s=12.0, gait_hz=1.25,
                 target_speed=(0.02, 0.06), randomize=True, render_mode=None, seed=None):
        self.sim = BipedSim(xml, speed_dps)
        self.control_dt = 1.0 / control_hz
        self.episode_steps = int(episode_s * control_hz)
        self.gait_hz = gait_hz
        self.target_speed = target_speed
        self.randomize = randomize
        self.render_mode = render_mode
        self.rng = np.random.default_rng(seed)
        self.sim.rng = self.rng
        m = self.sim.model
        self.nominal = {
            "friction": m.geom_friction[:, 0].copy(), "mass": m.body_mass.copy(), "inertia": m.body_inertia.copy(),
            "kp": m.actuator_gainprm[:, 0].copy(), "kv": -m.actuator_biasprm[:, 2].copy(),
            "force": m.actuator_forcerange.copy(), "armature": m.dof_armature.copy(),
            "frictionloss": m.dof_frictionloss.copy(),
        }
        # the ankles' play (build_model.py fits it to the robot); none in a model built without it
        self.play_ids = [j for j in (mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, k + "_play") for k in ("la", "ra")) if j >= 0]
        self.nominal["play"] = m.jnt_range[self.play_ids].copy()
        if spaces:
            self.observation_space = spaces.Box(-np.inf, np.inf, shape=(23,), dtype=np.float32)
            self.action_space = spaces.Box(-1.0, 1.0, shape=(6,), dtype=np.float32)
        self.viewer = self.renderer = None

    # -- the varied physics
    def vary(self):
        m, n, r = self.sim.model, self.nominal, self.rng
        if not self.randomize:
            return
        m.geom_friction[:, 0] = n["friction"] * r.uniform(0.67, 1.67)       # 0.67 .. 1.67 on the silicone mat
        scale = r.uniform(0.9, 1.1, size=len(n["mass"]))
        m.body_mass[:] = n["mass"] * scale
        m.body_inertia[:] = n["inertia"] * scale[:, None]
        kp = n["kp"] * r.uniform(0.7, 1.3, size=6)
        kv = n["kv"] * r.uniform(0.7, 1.3, size=6)
        m.actuator_gainprm[:, 0] = kp
        m.actuator_biasprm[:, 1] = -kp
        m.actuator_biasprm[:, 2] = -kv
        m.actuator_forcerange[:] = n["force"] * r.uniform(0.85, 1.1, size=(6, 1))
        m.dof_armature[:] = n["armature"] * r.uniform(0.5, 2.0, size=len(n["armature"]))
        m.dof_frictionloss[:] = n["frictionloss"] * r.uniform(0.5, 2.0, size=len(n["frictionloss"]))
        if self.play_ids:
            m.jnt_range[self.play_ids] = n["play"] * r.uniform(0.6, 1.4, size=(len(self.play_ids), 1))
        self.sim.offset = r.normal(0, 1.5, size=6)        # degrees the trims are still off by
        self.sim.imu_noise = (0.01, 0.3)
        self.sim.gyro_bias = r.normal(0, 0.2, size=3)
        self.lag = int(r.integers(0, 2))                  # control steps between the PC and the servos

    # -- gymnasium API
    def reset(self, seed=None, options=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
            self.sim.rng = self.rng
        self.lag = 0
        self.vary()
        pose = self.rng.normal(0, 1.5, size=6) if self.randomize else np.zeros(6)
        self.sim.reset(pose)
        self.sim.step(0.4)                 # let it settle on its feet
        self.steps = 0
        self.prev_action = np.zeros(6)
        self.queue = [np.zeros(6)] * self.lag
        self.speed_cmd = float(self.rng.uniform(*self.target_speed))
        self.start_x = self.sim.body_pos()[0]
        return self.observe(), {"speed_cmd": self.speed_cmd}

    def observe(self):
        s = self.sim
        acc, gyro = s.imu_raw()
        phase = 2 * math.pi * self.gait_hz * self.steps * self.control_dt
        return np.concatenate([
            np.radians([s.pitch, s.roll]), np.radians(gyro), acc, np.radians(s.angle),
            self.prev_action, [math.sin(phase), math.cos(phase)], [self.speed_cmd],
        ]).astype(np.float32)

    def step(self, action):
        a = np.clip(np.asarray(action, dtype=float), -1, 1)
        self.queue.append(a)
        sent = self.queue.pop(0)
        self.sim.command(sent * self.SCALE)
        self.sim.step(self.control_dt)
        self.steps += 1

        s = self.sim
        v = s.body_vel()
        pitch, roll = s.true_pitch_roll()
        tilt = math.radians(math.hypot(pitch, roll))
        yaw_rate = float(s.data.qvel[5])
        power = float(np.sum(np.abs(s.torques() * s.data.qvel[s.vadr])))
        reward = (
            1.0 * math.exp(-((v[0] - self.speed_cmd) / 0.03) ** 2)   # walk at the commanded speed
            + 0.5 * math.exp(-(tilt / 0.2) ** 2)                      # stay upright
            + 0.2                                                     # still standing
            - 2.0 * abs(v[1])                                         # no sideways drift
            - 0.05 * yaw_rate ** 2                                    # no spinning
            - 0.05 * float(np.sum((a - self.prev_action) ** 2))       # smooth targets
            - 0.1 * power                                             # don't burn the battery
        )
        self.prev_action = a
        fell = abs(pitch) > 50 or abs(roll) > 50 or s.imu_height() < 0.06
        terminated = bool(fell)
        truncated = self.steps >= self.episode_steps
        if fell:
            reward -= 5.0
        info = {"x": float(s.body_pos()[0] - self.start_x), "vx": float(v[0]), "pitch": pitch, "roll": roll,
                "foot_load": s.foot_load(), "speed_cmd": self.speed_cmd}
        if self.render_mode == "human":
            self.render()
        return self.observe(), float(reward), terminated, truncated, info

    def render(self):
        if self.render_mode == "human":
            if self.viewer is None:
                import mujoco.viewer
                self.viewer = mujoco.viewer.launch_passive(self.sim.model, self.sim.data)
            self.viewer.sync()
        elif self.render_mode == "rgb_array":
            if self.renderer is None:
                self.renderer = mujoco.Renderer(self.sim.model, 480, 640)
            self.renderer.update_scene(self.sim.data, camera="side")
            return self.renderer.render()

    def close(self):
        if self.viewer:
            self.viewer.close()
            self.viewer = None
        if self.renderer:
            self.renderer.close()
            self.renderer = None


def pose_line(angles):
    """What to send the board for these joint angles (degrees)."""
    return "pose " + " ".join(f"{a:.1f}" for a in angles)


if __name__ == "__main__":
    env = BipedEnv(seed=1)
    obs, info = env.reset()
    print(f"observation {obs.shape}, commanded speed {info['speed_cmd']:.3f} m/s")
    total, steps = 0.0, 0
    for episode in range(3):
        obs, info = env.reset()
        done = False
        while not done:
            obs, r, term, trunc, info = env.step(env.rng.uniform(-0.3, 0.3, size=6))
            total += r
            steps += 1
            done = term or trunc
        print(f"episode {episode + 1}: {env.steps} steps, {'fell' if term else 'stood'}, "
              f"moved {info['x'] * 1000:+.0f} mm, last pitch {info['pitch']:+.1f} roll {info['roll']:+.1f}")
    print(f"mean reward per step {total / steps:.3f}")
