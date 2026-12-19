"""References planned for the left hand, mirrored for the right."""

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline

from .ballistics import Quintic, launch_velocity
from .scene import DT, FINGERS, HAND, ROBOT

IK = ROBOT["ik"]


class ArmIK:
    def __init__(self, m):
        self.m = m
        self.d = mj.MjData(m)
        self.site = m.site("left_center").id
        self.Jp = np.empty((3, m.nv))
        self.Jr = self.Jp.copy()
        self.J = np.zeros((6, 5))
        self.J[5, 1] = IK["shoulder_roll_weight"]
        self.lo, self.hi = m.jnt_range[:5].T
        self.q = np.array([-0.12, 0.115, 0, 0.13, -1.68])

    def solve(self, p, side_lean=0.0):
        m, d = self.m, self.d
        for iteration in range(10):
            d.qpos[:5] = self.q
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            mj.mj_camlight(m, d)
            mj.mj_jacSite(m, d, self.Jp, self.Jr, self.site)
            R = d.site_xmat[self.site].reshape(3, 3)
            nx, ny, nz = -R[:, 1]
            # Position and lateral palm normal first. Pitch is mechanically coupled
            # to height. Regularize shoulder roll to stay on a smooth IK branch.
            J = self.J
            J[:3] = self.Jp[:, :5]
            wx, wy, wz = self.Jr[:, :5]
            J[3] = IK["normal_x"] * (nz * wy - ny * wz)
            J[4] = IK["normal_y"] * (nx * wz - nz * wx)
            e = np.empty(6)
            e[:3] = p - d.site_xpos[self.site]
            e[3:] = (
                -IK["normal_x"] * nx,
                IK["normal_y"] * (side_lean - ny),
                IK["shoulder_roll_weight"] * (IK["shoulder_roll_rad"] - self.q[1]),
            )
            delta = np.linalg.solve(J.T @ J + np.eye(5) * IK["damping"] ** 2, J.T @ e)
            self.q = np.clip(self.q + delta, self.lo + 0.008, self.hi - 0.008)
            if max(abs(delta)) < 2e-8:
                break
        return self.q.copy()

    def sample(self, path):
        ticks = np.arange(0, len(path), 4)
        if ticks[-1] != len(path) - 1:
            ticks = np.append(ticks, len(path) - 1)
        anchors = np.array([self.solve(path[i]) for i in ticks])
        return CubicSpline(
            ticks,
            anchors,
            bc_type="periodic"
            if np.array_equal(anchors[0], anchors[-1])
            else "not-a-knot",
        )(np.arange(len(path)))


def segment(t, p, q, v=None, w=None, a=None, b=None):
    z = np.zeros(len(p))
    v, w, a, b = [x if x is not None else z for x in (v, w, a, b)]
    coeff = Quintic.between(0, t * DT, p, v, a, q, w, b).coefficients
    return np.polynomial.polynomial.polyval(np.linspace(0, 1, t + 1), coeff).T


def cycle(m, cross=False, bias=(0.0, 0.0, 0.0), F=590, D=460, recover=None, **kw):
    if recover is None:
        recover = F
    # One period begins at the neutral, low position before the throw.
    y0 = 0.11 if cross else 0.165
    y1 = 0.220 if cross else 0.165
    height = 0.852 if cross else 0.834
    rel = np.array([0.323, y0, height])
    target = np.array([0.323, (-1 if cross else 1) * y1, height])
    catch = np.abs(target)
    vel = launch_velocity(rel, target, F * DT) + bias
    cv = np.array([0.0, 0.39 if cross else 0.0, -1.8 if cross else -1.5])
    S = 96
    start = rel - np.array([0.0, vel[1] * 0.048, 0.125 if cross else 0.129])
    end = catch + np.array([0.0, cv[1] * 0.046, -0.109 if cross else -0.105])
    release_a = np.array([0.0, 0.0, -16.0])
    work = segment(S, start, rel, w=vel, b=release_a)
    # Brake and swing out toward the next interception.
    peak = rel + np.array([0.0, vel[1] * 0.026, 0.097])
    peak[1] += 0.018 if cross else 0.0
    peak_v = np.array([0.0, 0.8 if cross else 0.0, 0.0])
    peak_a = np.array([0.0, 5 if cross else 0.0, -20.0])
    withdraw = segment(68, rel, peak, vel, peak_v, release_a, peak_a)
    glide = segment(
        recover - 68, peak, catch, peak_v, cv, peak_a, np.array([0.0, 0.0, -8.0])
    )
    if recover > 510 and cross:
        home = np.array([0.32, 0.176, 0.80])
        pre = catch + np.array([0.0, -0.018, 0.103])
        first = segment(170, peak, home, peak_v, a=peak_a)
        second = segment(recover - 68 - 170 - 116, home, pre)
        last = segment(116, pre, catch, w=cv, b=np.array([0.0, 0.0, -8.0]))
        glide = np.vstack((first[:-1], second[:-1], last))
    damp = segment(120, catch, end, cv, a=np.array([0.0, 0.0, -8.0]))
    collect = segment(D - S - 120, end, start)
    path = np.vstack([x[:-1] for x in (work, withdraw, glide, damp, collect)] + [start])
    ik = ArmIK(m)
    q = ik.sample(path)
    q = np.column_stack((q, np.tile(FINGERS, (len(q), 1))))[:-1]
    # Open the two proximal finger joints around release. Close before impact.
    z = np.arange(len(q))
    opened = HAND["open_after_ms"]
    duration = HAND["opening_ms"]
    up = np.clip((z - opened) / duration, 0, 1)
    down = np.clip((z - opened - duration) / HAND["closing_ms"], 0, 1)

    def smooth(t):
        return t**3 * (10 + t * (-15 + 6 * t))

    q[:, [8, 10]] += (smooth(up) - smooth(down))[:, None] * HAND["open_rad"]
    return q, path[:-1], vel
