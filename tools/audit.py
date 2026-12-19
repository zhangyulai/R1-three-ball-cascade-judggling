"""Independent physical audit of saved 1 kHz traces.

Run from the project root after sourcing local.env. Only the initial state and
recorded motor commands are inputs to the second, uninterrupted simulation.
The logged states, palm positions and contact records are comparison targets.
"""

import argparse
import json
import re
from itertools import combinations
from pathlib import Path

import mujoco as mj
import numpy as np

from cascade.control import Servo
from cascade.scene import DT, RADIUS, SIDES, build


def replay(model, data):
    """Recompute the entire path with no controller and no ball state updates."""
    d = mj.MjData(model)
    d.qpos[:] = data["q"][0]
    d.qvel[:] = data["v"][0]
    mj.mj_forward(model, d)
    sites = [model.site(s + "_center").id for s in SIDES]
    balls = {model.geom(f"ball{b}").id: b for b in range(data["touch"].shape[1])}
    kind = {}
    for g, body_id in enumerate(model.geom_bodyid):
        name = model.body(int(body_id)).name
        kind[g] = next(
            (1 << k for k, s in enumerate(SIDES) if name.startswith(s + "_hand_")), 4
        )
    masks = np.zeros_like(data["touch"])
    forces = np.zeros_like(data["contact_force"])
    force = np.empty(6)
    errors = np.zeros(3)
    for i, motor in enumerate(data["torque"]):
        mj.mj_step1(model, d)
        errors = np.maximum(
            errors,
            [
                np.max(np.abs(d.qpos - data["q"][i])),
                np.max(np.abs(d.qvel - data["v"][i])),
                np.max(np.abs(d.site_xpos[sites] - data["palms"][i])),
            ],
        )
        d.ctrl[:] = motor
        mj.mj_step2(model, d)
        for j, contact in enumerate(d.contact):
            if contact.efc_address < 0:
                continue
            a, b = contact.geom
            if a not in balls and b not in balls:
                continue
            mj.mj_contactForce(model, d, j, force)
            if force[0] <= 1e-5:
                continue
            for ball, other in ((a, b), (b, a)):
                if ball in balls:
                    masks[i, balls[ball]] |= 8 if other in balls else kind[other]
                    forces[i, balls[ball]] += force[0]
    return {
        "q_error": float(errors[0]),
        "v_error": float(errors[1]),
        "palm_error_m": float(errors[2]),
        "contact_mask_mismatches": int(np.count_nonzero(masks != data["touch"])),
        "normal_force_error_N": float(np.max(np.abs(forces - data["contact_force"]))),
    }


def audit(path, phase=None):
    with np.load(path, allow_pickle=False) as trace:
        x = {
            k: trace[k] for k in ("q", "v", "torque", "palms", "touch", "contact_force")
        }
    if not all(np.all(np.isfinite(a)) for a in x.values()):
        raise ValueError(f"{path}: non-finite samples")
    steps, n = x["touch"].shape
    if phase is None:
        match = re.search(r"phase[_-]?([2-5])", path.stem)
        if match:
            phase = int(match[1])
        elif n > 1:
            phase = n + 2
        else:
            raise ValueError(
                "Use --phase 2 or --phase 3 to identify this one-ball run."
            )
    if n != max(phase - 2, 1):
        raise ValueError(f"{path}: unexpected ball count for phase {phase}")
    m = build(n)
    if (
        m.opt.timestep != DT
        or DT != 0.001
        or not np.allclose(m.opt.gravity, [0, 0, -9.81])
    ):
        raise ValueError("Expected 1 ms samples and Earth gravity")
    if any(m.body_gravcomp[m.body(f"ball{k}").id] != 0 for k in range(n)):
        raise ValueError("Ball gravity compensation detected")
    check = replay(m, x)
    failures = []
    if max(check.values()) > 1e-7:
        failures.append("replay diverged")
    q, v, tau = x["q"][:, : m.nu], x["v"][:, : m.nu], x["torque"]
    lo, hi = m.jnt_range[: m.nu].T
    tl, th = m.actuator_ctrlrange.T
    margins = {
        "angle_rad": float(np.minimum(q - lo, hi - q).min()),
        "speed_rad_s": float((Servo(m).limit - np.abs(v)).min()),
        "motor_Nm": float(np.minimum(tau - tl, th - tau).min()),
    }
    if min(margins.values()) < -1e-7:
        failures.append("joint or motor limit violation")

    # q[k+1] uses the new velocity in MuJoCo's semi-implicit update.
    pos = x["q"][:, m.nu :].reshape(steps, n, 7)[:, :, :3]
    vel = x["v"][:, m.nu :].reshape(steps, n, 6)[:, :, :3]
    kin_err = float(np.abs(np.diff(pos, axis=0) - DT * vel[1:]).max())
    free = x["touch"][:-1] == 0
    gravity_err = float(
        np.abs(np.diff(vel, axis=0)[free] / DT - m.opt.gravity).max(initial=0)
    )
    if max(kin_err, gravity_err) > 1e-7:
        failures.append("invalid free-flight dynamics or discontinuity")
    clearance = min(
        (
            float(np.linalg.norm(pos[:, i] - pos[:, j], axis=1).min() - 2 * RADIUS)
            for i, j in combinations(range(n), 2)
        ),
        default=None,
    )
    if np.any(x["touch"] > 2) or (clearance is not None and clearance < 0):
        failures.append("collision outside a single receiving hand")
    if np.min(pos[:, :, 2]) < 0.5:
        failures.append("drop below 0.5 m")

    releases, catches, feed_count = [], [], 0
    counts = [0] * n
    launch_impulses, catch_impulses = [], []
    for b in range(n):
        hand = x["touch"][:, b]
        load = x["contact_force"][:, b]
        # Use gaps between samples with nonzero hand force, including startup
        # and an unfinished final flight. Ignore short contact chatter.
        loaded = np.r_[-1, np.flatnonzero((hand == 1) | (hand == 2)), steps]
        for a, c in zip(loaded[:-1], loaded[1:]):
            s = a + 1
            if c - s < 120:
                continue
            feed = a < 0
            if feed:
                feed_count += 1
                if b != 2 or np.linalg.norm(vel[0, b]) > 1e-7:
                    failures.append(f"unexpected airborne start for ball {b}")
            else:
                pre = slice(max(0, s - 100), s)
                impulse = float(load[pre].sum() * DT)
                launch_impulses.append(impulse)
                releases.append((s, int(hand[a])))
                if (
                    np.count_nonzero(hand[pre] == hand[a]) < 40
                    or impulse < 0.05
                    or vel[s, b, 2] <= 1
                    or pos[s:c, b, 2].max() - pos[s, b, 2] < 0.10
                ):
                    failures.append(f"unsupported launch at {s} ms")
            if c >= steps:
                continue
            rec = int(hand[c])
            if not feed and rec != (hand[a] if phase == 2 else 3 - int(hand[a])):
                failures.append(f"wrong receiver at {c} ms")
            after = slice(c, min(c + 240, steps))
            hold = hand[after] == rec
            impulse = float(load[after].sum() * DT)
            delta = pos[after, b] - x["palms"][after, rec - 1]
            relative_speed = np.linalg.norm(np.diff(delta, axis=0), axis=1) / DT
            stable = (
                hold[1:]
                & (np.linalg.norm(delta[1:], axis=1) < 0.012)
                & (relative_speed < 0.22)
            )
            if (
                vel[c, b, 2] >= -0.45
                or impulse < 0.05
                or hold.sum() < 40
                or stable.sum() < 18
            ):
                if c + 240 <= steps:
                    failures.append(f"unconfirmed catch at {c} ms")
                continue
            if not feed:
                counts[b] += 1
                catches.append(int(c))
                catch_impulses.append(impulse)
    releases.sort()
    catches.sort()
    if phase > 2 and any(a[1] == b[1] for a, b in zip(releases, releases[1:])):
        failures.append("non-alternating launches")
    span = (catches[-1] - catches[0]) * DT if catches else 0.0
    if phase < 4:
        if len(catches) < 20:
            failures.append("fewer than 20 confirmed catches")
    elif span < 30 or min(counts) < 1 or np.max(np.diff(catches)) >= 1500:
        failures.append("cascade shorter than 30 s or interrupted")
    return {
        "file": str(path),
        "phase": phase,
        "seconds": steps * DT,
        "replay": check,
        "min_limit_margin": margins,
        "max_position_step_error_m": kin_err,
        "max_free_acceleration_error_m_s2": gravity_err,
        "min_ball_surface_gap_m": clearance,
        "min_ball_z_m": float(pos[:, :, 2].min()),
        "min_launch_normal_impulse_Ns": min(launch_impulses, default=None),
        "min_catch_normal_impulse_Ns": min(catch_impulses, default=None),
        "excluded_initial_feeds": feed_count,
        "confirmed_per_ball": counts,
        "confirmed_catches": sum(counts),
        "catch_span_s": span,
        "pass": not failures,
        "failures": failures,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("traces", nargs="+", type=Path)
    parser.add_argument("--phase", type=int, choices=[2, 3, 4, 5])
    args = parser.parse_args()
    reports = [audit(p, args.phase) for p in args.traces]
    print(json.dumps(reports, indent=2, allow_nan=False))
    raise SystemExit(0 if all(r["pass"] for r in reports) else 1)
