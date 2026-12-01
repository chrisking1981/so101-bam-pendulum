"""Walking environment for the rough 6-servo biped sketches (model.py), to compare leg layouts.

From docs/training-checklist.md: BAM 12 V m5 in the loop on all joints (kp_fw 32), 2 ms physics, policy 50 Hz; servo speed one step
late and quantised to 0.0767 rad/s; IMU (Nano on the torso) as projected gravity with a slow +-1 deg wander and gyro noise +-0.03;
randomized BAM friction x0.7-1.3, supply 11-12.6 V, link masses +-10 %, floor friction 0.5-1.2, extra delay 0-10 ms, pushes.
Action (6): joint goals = default pose + 0.6 rad * a. Observation (31): joint pos (6), 0.1 x joint speed (6), projected gravity (3),
0.2 x gyro (3), last action (6), gait clock sin/cos (2), command (1), 1, foot contacts (2) are NOT observed (no foot sensors), pad (3).
Reward: forward speed up to the command, alive, upright, straight heading, alternating feet on the gait clock, smooth actions, power,
duty cycle above 0.5. Goals are clipped inside the joint range (servo angle limits).
"""
import os, sys
import numpy as np
import gymnasium as gym
import mujoco
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from model import build as build_sketch
import model_v2, model_v3, model_v4, model_v5

# v3 layouts: which joint types get the C044 (1:191, 5 V); all others are 12 V followers
C044_AT = {"v3_12v": (), "v3_knee": ("knee",), "v3_roll": ("roll",), "v3_pitch": ("pitch",), "v3_ankle": ("ankle",),
           "v4": ("pitch",), "v4_lock": ("pitch",), "v5": ("pitch",), "v5_lock": ("pitch",)}
# v5 (10 servos, legs on the sides of the box): hip yaw is a C046 (1:147, 5 V); "v5_lock" holds the yaw at 0 (learn to walk straight first)
C046_AT = {"v4": ("yaw",), "v4_lock": ("yaw",), "v5": ("yaw",), "v5_lock": ("yaw",)}
KIND = lambda j: "yaw" if "yaw" in j else "roll" if "roll" in j else "pitch" if "pitch" in j else "knee" if "knee" in j else "ankle"


def build(variant, visual=False):
    if variant.startswith("v5"):
        return model_v5.build(visual=visual)
    if variant.startswith("v4"):
        return model_v4.build(visual=visual)
    if variant.startswith("v3"):
        return model_v3.build(masses={k: 0.057 for k in C044_AT[variant]}, visual=visual)
    if variant.startswith("v2"):              # "v2" or "v2_50" (50 g on top of the torso)
        top = float(variant.split("_")[1]) / 1000 if "_" in variant else 0.0
        return model_v2.build(top)
    return build_sketch(variant)
from bam.model import load_model
from bam.mujoco import MujocoController

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PARAMS = os.path.join(REPO, "fits", "STS3215-12V", "m5.json")
PARAMS_C044 = os.path.join(REPO, "fits", "C044", "m4.json")
PARAMS_C046 = os.path.join(REPO, "fits", "C046", "m4.json")
VIN = {"12v": (12.0, 11.0, 12.6), "c044": (5.0, 4.8, 5.4), "c046": (5.0, 4.8, 5.4)}   # nominal, randomized range
QD_Q, SUB, PERIOD = 0.0767, 10, 0.6
BREATH_T, BREATH_A = 3.0, 0.015   # idle: one breath every 3 s, torso 15 mm down and up
DEFAULT = {"roll": np.zeros(6), "knee": np.array([-0.35, 0.7, -0.35, -0.35, 0.7, -0.35]),
           "knee8": np.array([0, -0.3, 0.6, -0.3, 0, -0.3, 0.6, -0.3])}
for _v in C044_AT: DEFAULT[_v] = DEFAULT["knee8"]
for _v in C046_AT: DEFAULT[_v] = np.array([0, 0, -0.3, 0.6, -0.3, 0, 0, -0.3, 0.6, -0.3])


class Biped6Env(gym.Env):
    def __init__(self, variant="knee", randomize=True, episode_s=10.0, v_cmd=0.15, render=False, sym=False, imu2=False, idle=False):
        super().__init__()
        self.idle = idle   # stand still and 'breathe': torso height follows a slow knee dip (BREATH_T, BREATH_A); command 0
        if idle: self.v_cmd = 0.0
        self.imu2 = imu2   # Nano IMU errors from docs/training-checklist.md: mounting error up to 6 deg, 0-20 ms IMU delay, +-2 deg slow tilt wander
        self.sym = sym   # extra reward terms against a one-legged gait: swing-foot lift on the clock, foot slip, sideways drift
        self.variant, self.randomize, self.max_steps, self.v_cmd = variant, randomize, int(episode_s * 50), v_cmd
        self.m, self.joints = build(variant, visual=render) if variant.startswith(("v3", "v4", "v5")) else build(variant); self.d = mujoco.MjData(self.m)
        # one BAM model + controller per servo type ("12v" / "c044"), each on its own joints
        c044 = C044_AT.get(variant, ())
        c046 = C046_AT.get(variant, ())
        self.types = ["c046" if KIND(j) in c046 else "c044" if KIND(j) in c044 else "12v" for j in self.joints]
        self.lock = [i for i, j in enumerate(self.joints) if variant.endswith("_lock") and KIND(j) == "yaw"]
        self.groups = {}
        for t in sorted(set(self.types)):
            mdl = load_model({"c044": PARAMS_C044, "c046": PARAMS_C046}.get(t, PARAMS)); mdl.actuator.kp = 32
            js = [j for j, tj in zip(self.joints, self.types) if tj == t]
            self.groups[t] = (mdl, MujocoController(mdl, js, self.m, self.d), js, [self.joints.index(j) for j in js])
        self.duty = np.zeros(len(self.joints))
        self.jq = np.array([self.m.joint(j).qposadr[0] for j in self.joints]); self.jv = np.array([self.m.joint(j).dofadr[0] for j in self.joints])
        self.nj = len(self.joints)
        self.default = DEFAULT.get(variant, np.zeros(self.nj))
        # goals are clipped 0.05 rad inside the joint range, like the angle limits in the servo EEPROM, so a goal can never push a
        # joint into its end stop (earlier policies parked the ankle on its stop at stall torque: zero power, but a hot servo)
        rng = self.m.jnt_range[[self.m.joint(j).id for j in self.joints]]; self.qlo, self.qhi = rng[:, 0] + 0.05, rng[:, 1] - 0.05
        self.floor = self.m.geom("floor").id; self.feet = [self.m.geom("foot_l").id, self.m.geom("foot_r").id]
        self.base_mass = self.m.body_mass.copy(); self.base_fric = self.m.geom_friction[self.floor].copy()
        self.action_space = gym.spaces.Box(-1, 1, (self.nj,), np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (3 * self.nj + 10,), np.float32)
        self._renderer = None

    # helpers
    def _contacts(self):
        c = [False, False]
        for i in range(self.d.ncon):
            g = {self.d.contact[i].geom1, self.d.contact[i].geom2}
            if self.floor in g:
                for k, f in enumerate(self.feet):
                    if f in g: c[k] = True
        return c

    def _grav(self):
        R = np.zeros(9); mujoco.mju_quat2Mat(R, self.d.qpos[3:7]); return R.reshape(3, 3).T @ np.array([0, 0, -1.0])

    def _obs(self):
        r = self.np_random; q = self.d.qpos[self.jq].copy(); qd = self.d.qvel[self.jv].copy()
        g = self._grav(); gyro = self.d.qvel[3:6].copy()
        if self.randomize:
            self.tilt_err = self.tilt_err * 0.99 + np.radians(2.0 if self.imu2 else 1.0) * np.sqrt(0.02) * r.standard_normal(2)
            g = g + np.array([self.tilt_err[0], self.tilt_err[1], 0]) + r.uniform(-0.01, 0.01, 3); g /= np.linalg.norm(g)
            q = q + r.uniform(-0.001, 0.001, self.nj); gyro = gyro + r.uniform(-0.03, 0.03, 3)
            if self.imu2:
                g, gyro = self.R_mount @ g, self.R_mount @ gyro
                self.imu_q.append((g, gyro)); g, gyro = self.imu_q.pop(0)
        qdn = np.round(self.qd_prev / QD_Q) * QD_Q; self.qd_prev = qd
        ph = 2 * np.pi * self.t / (BREATH_T if self.idle else PERIOD)
        return np.concatenate([q - self.default, 0.1 * qdn, g, 0.2 * gyro, self.last_a, [np.sin(ph), np.cos(ph), self.v_cmd * 5, 1.0]]).astype(np.float32)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed); r = self.np_random
        mujoco.mj_resetData(self.m, self.d)
        if self.randomize:
            self.m.body_mass[:] = self.base_mass * r.uniform(0.9, 1.1, self.base_mass.shape)
            self.m.geom_friction[self.floor] = self.base_fric * [r.uniform(0.5, 1.2), 1, 1]
            self.fscale, self.delay = r.uniform(0.7, 1.3), int(r.integers(0, 6))
            vin = {t: r.uniform(*VIN[t][1:]) for t in self.groups}
        else:
            self.m.body_mass[:] = self.base_mass; self.m.geom_friction[self.floor] = self.base_fric
            self.fscale, self.delay = 1.0, 0
            vin = {t: VIN[t][0] for t in self.groups}
        for t, (mdl, *_rest) in self.groups.items(): mdl.actuator.vin = vin[t]
        self.d.qpos[self.jq] = self.default
        mujoco.mj_forward(self.m, self.d)
        low = min(self.d.geom_xpos[f][2] - 0.004 for f in self.feet)
        self.d.qpos[2] += 0.001 - low; mujoco.mj_forward(self.m, self.d)
        self.h0 = self.d.qpos[2]; self.xy0 = self.d.qpos[0:2].copy()
        self.foot_z0 = np.array([self.d.geom_xpos[f][2] for f in self.feet]); self.foot_prev = np.array([self.d.geom_xpos[f][:2] for f in self.feet])
        for _m, ctrl, _j, _i in self.groups.values(): ctrl.reset()
        self.t, self.steps = 0.0, 0
        self.last_a, self.qd_prev, self.tilt_err = np.zeros(self.nj), np.zeros(self.nj), np.zeros(2)
        self.R_mount = np.eye(3); self.imu_q = []
        if self.randomize and self.imu2:
            ax = r.standard_normal(3); ax /= np.linalg.norm(ax); ang = np.radians(r.uniform(0, 6)); K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
            self.R_mount = np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K
            self.imu_q = [(self._grav(), np.zeros(3))] * int(r.integers(0, 2))   # 0 or 1 policy step (0 / 20 ms) behind
        self.queue = [self.default.copy()] * (self.delay + 1)
        self.next_push = r.uniform(2, 5)
        return self._obs(), {}

    def step(self, action):
        a = np.clip(np.asarray(action, float), -1, 1)
        goal = np.clip(self.default + 0.6 * a, self.qlo, self.qhi)
        if self.lock: goal[self.lock] = self.default[self.lock]
        x0, y0 = self.d.qpos[0], self.d.qpos[1]; power = 0.0; duty = np.zeros(self.nj)
        if self.randomize and self.t >= self.next_push:
            self.d.qvel[0:2] += self.np_random.uniform(-0.2, 0.2, 2); self.next_push = self.t + self.np_random.uniform(3, 6)
        for _ in range(SUB):
            self.queue.append(goal); g = self.queue.pop(0)
            for mdl, ctrl, js, idx in self.groups.values():
                for j, k in zip(js, idx): ctrl.set_q_target(j, g[k])
                ctrl.update(); duty[idx] = np.maximum(duty[idx], np.abs(np.atleast_1d(mdl.actuator.duty_cycle)))
            if self.fscale != 1.0: self.m.dof_frictionloss[self.jv] *= self.fscale
            mujoco.mj_step(self.m, self.d)
            power += float(np.sum(np.abs(self.d.qfrc_actuator[self.jv] * self.d.qvel[self.jv])))
        power /= SUB; self.t += 0.02; self.steps += 1
        vx = (self.d.qpos[0] - x0) / 0.02; vy = (self.d.qpos[1] - y0) / 0.02
        g = self._grav(); tilt = np.arccos(np.clip(-g[2], -1, 1))
        w, x, y, z = self.d.qpos[3:7]; yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        cl, cr = self._contacts(); phase = (self.t / PERIOD) % 1.0
        gait = 0.3 * ((phase < 0.5 and cl and not cr) or (phase >= 0.5 and cr and not cl))
        fell = self.d.qpos[2] < 0.6 * self.h0 or tilt > 0.8
        reward = (3.0 * min(vx, self.v_cmd) + 0.3 - 1.0 * abs(vy) - 0.5 * yaw ** 2 - 1.0 * tilt ** 2 + gait
                  - 0.3 * float(np.sum((a - self.last_a) ** 2)) - 0.02 * float(np.sum(a ** 2)) - 0.003 * power
                  - 1.0 * float(np.mean(np.maximum(duty - 0.5, 0.0))))   # servo working above half its voltage: heat, no reserve
        if self.idle:   # replaces the walking reward
            fp = np.array([self.d.geom_xpos[f] for f in self.feet]); fv = np.linalg.norm(fp[:, :2] - self.foot_prev, axis=1) / 0.02
            self.foot_prev = fp[:, :2].copy()
            z_t = self.h0 - BREATH_A * 0.5 * (1 - np.cos(2 * np.pi * self.t / BREATH_T))
            reward = (0.3 + 1.0 * np.exp(-((self.d.qpos[2] - z_t) / 0.006) ** 2) + 0.2 * (cl and cr)
                      - 1.0 * tilt ** 2 - 0.5 * yaw ** 2 - 2.0 * float(np.hypot(self.d.qpos[0] - self.xy0[0], self.d.qpos[1] - self.xy0[1]))
                      - 1.0 * float(fv.sum()) - 0.3 * float(np.sum((a - self.last_a) ** 2)) - 0.02 * float(np.sum(a ** 2)) - 0.003 * power
                      - 1.0 * float(np.mean(np.maximum(duty - 0.5, 0.0))))
        elif self.sym:
            fp = np.array([self.d.geom_xpos[f] for f in self.feet]); fv = np.linalg.norm(fp[:, :2] - self.foot_prev, axis=1) / 0.02
            self.foot_prev = fp[:, :2].copy(); lift = fp[:, 2] - self.foot_z0
            swing = 1 if phase < 0.5 else 0      # the clock wants the left foot down in the first half, so the right one swings
            reward += 0.6 * min(lift[swing], 0.02) / 0.02 - 0.6 * max(lift[1 - swing], 0.0) / 0.02 * 0.5
            reward -= 1.0 * float(sum(v for v, c in zip(fv, (cl, cr)) if c))   # stance foot sliding = dragging
            reward -= 1.0 * abs(self.d.qpos[1]) + 1.0 * yaw ** 2                  # sideways drift from the start line (no cap) and heading
        if fell: reward -= 10.0
        self.last_a = a
        return self._obs(), float(reward), bool(fell), self.steps >= self.max_steps, {"x": self.d.qpos[0], "y": self.d.qpos[1], "power": power, "duty": duty,
                                                                                    "tau": self.d.qfrc_actuator[self.jv].copy()}

    def render(self):
        if self._renderer is None:
            big = self.m.vis.global_.offwidth >= 1280
            self._renderer = mujoco.Renderer(self.m, 720 if big else 540, 1280 if big else 960); self._cam = mujoco.MjvCamera()
            self._cam.distance, self._cam.azimuth, self._cam.elevation = (0.65 if big else 0.9), 125, -14
        self._cam.lookat[:] = [self.d.qpos[0], self.d.qpos[1], 0.12]
        self._renderer.update_scene(self.d, camera=self._cam); return self._renderer.render()
