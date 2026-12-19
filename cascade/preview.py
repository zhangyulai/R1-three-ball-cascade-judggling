"""Adjust the receiving arm from the falling ball's measured free-flight state."""

import mujoco as mj
import numpy as np

from .ballistics import predict_landing
from .scene import DT, SIDES


def smooth(u):
    t = np.clip(u, 0.0, 1.0)
    return t**3 * (10 + t * (-15 + 6 * t))


class Preview:
    def __init__(self, m, phase, gain):
        self.m = m
        self.n = (m.nv - 26) // 6
        self.target = (
            np.array([0.323, 0.165, 0.834])
            if phase == 2
            else np.array([0.323, 0.220, 0.852])
        )
        self.gain = gain
        self.used = np.full(self.n, -1000)
        self.g = np.zeros((3, m.nv))
        self.shadow = mj.MjData(m)
        self.sites = [m.site(s + "_center").id for s in SIDES]
        self.history = []

    def update(self, i, states, q, v, a):
        # Sample at 200 Hz, lock the aim once on descent. Replan only future
        # robot references. No reference or correction is ever applied to a ball.
        for b in range(self.n):
            if i - self.used[b] < 300:
                continue
            p, u = states[b, :3], states[b, 3:]
            if not np.isfinite(u[2]) or u[2] >= 0 or p[2] < self.target[2]:
                continue
            prediction = predict_landing(p, u, self.target[2])
            if prediction is None:
                continue
            landing, dt = prediction
            if not 0.130 < dt <= 0.145:
                continue
            k = i + round(dt / DT)
            if k >= len(q) - 1:
                continue
            self.used[b] = i
            arm = int(landing[1] < 0)
            cols = slice(12 * arm, 12 * arm + 5)
            # Find the receiver's nominal position at the estimated impact time.
            sd = self.shadow
            sd.qpos[:26] = q[k]
            mj.mj_kinematics(self.m, sd)
            mj.mj_comPos(self.m, sd)
            site = self.sites[arm]
            error = landing[:2] - sd.site_xpos[site, :2]
            if np.linalg.norm(error) > 0.065:
                continue
            mj.mj_jacSite(self.m, sd, self.g, None, site)
            j = self.g[:, cols]
            offset = self.gain * np.clip(error, -0.016, 0.016)
            dq = j.T @ np.linalg.solve(j @ j.T + np.eye(3) * 0.0003, np.r_[offset, 0.0])
            hi = min(len(q) - 1, k + 165)
            t = np.arange(i, hi)
            # Move toward the interception, then ease out during the scoop.
            w = smooth((t - i) / (k - i)) - smooth((t - k) / 165)
            q[i:hi, cols] += w[:, None] * dq
            v[i : hi + 1, cols] = np.diff(q[i - 1 : hi + 1, cols], axis=0) / DT
            a[i - 1 : hi, cols] = np.diff(v[i - 1 : hi + 1, cols], axis=0) / DT
            self.history.append((i, b, arm, *error))
