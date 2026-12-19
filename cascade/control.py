import mujoco as mj
import numpy as np

from .scene import ROBOT


class Servo:
    """Computed-torque tracking of finite difference references, with hard motor limits."""

    def __init__(self, m):
        self.m = m
        self.order = m.actuator_trnid[:, 0].copy()
        self.perm = self.order.argsort()
        cfg = ROBOT["servo"]
        joint_rates = [cfg["arm_natural_frequency_rad_s"]] * 5 + [
            cfg["finger_natural_frequency_rad_s"]
        ] * 7
        self.freq = np.r_[
            np.tile(joint_rates, 2), [cfg["head_natural_frequency_rad_s"]] * 2
        ]
        self.kp = self.freq**2
        self.kd = 2 * cfg["damping_ratio"] * self.freq
        self.acc = np.zeros(m.nv)
        self.tau = np.zeros(m.nv)
        self.bounds = m.actuator_ctrlrange[:, 1].copy()
        self.limit = np.r_[
            np.tile(cfg["speed_limit_rad_s"], 2), [cfg["head_speed_limit_rad_s"]] * 2
        ]
        self.brake = self.bounds[self.perm] / (self.limit * 0.10)
        self.speed = self.limit * cfg["brake_threshold"]

    def step(self, d, q, v, a):
        m = self.m
        mj.mj_step1(m, d)
        dq = d.qvel[:26]
        self.acc[:26] = a + self.kp * (q - d.qpos[:26]) + self.kd * (v - dq)
        mj.mj_mulM(m, d, self.tau, self.acc)
        tau = self.tau[:26] + d.qfrc_bias[:26] - d.qfrc_passive[:26]
        tau -= self.brake * (dq - np.clip(dq, -self.speed, self.speed))
        d.ctrl[:] = np.clip(tau[self.order], -self.bounds, self.bounds)
        mj.mj_step2(m, d)
