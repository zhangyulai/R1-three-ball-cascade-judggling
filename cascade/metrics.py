"""Evaluate only realized, force-bearing contacts. No dependency on commanded phase."""

import numpy as np

from .ballistics import predict_landing
from .control import Servo
from .scene import DT
from .vision import summary


def evaluate(m, x, phase):
    n = x.touch.shape[1]
    events = []
    violations = []
    first_fail = len(x.q)

    def fail(t, kind):
        nonlocal first_fail
        first_fail = min(first_fail, int(t))
        violations.append([int(t), kind])

    limits = Servo(m)
    for name, bad in [
        (
            "angle",
            (x.q[:, :26] < m.jnt_range[:26, 0] - 1e-7)
            | (x.q[:, :26] > m.jnt_range[:26, 1] + 1e-7),
        ),
        ("speed", np.abs(x.v[:, :26]) > limits.limit + 1e-7),
        ("torque", np.abs(x.torque) > limits.bounds + 1e-7),
        ("invalid state", ~np.isfinite(x.q)),
    ]:
        times = np.flatnonzero(np.any(bad, axis=1))
        if len(times):
            fail(times[0], name + " limit")
    for b in range(n):
        pos = x.q[:, 26 + 7 * b : 29 + 7 * b]
        vel = x.v[:, 26 + 6 * b : 29 + 6 * b]
        for cond, kind in [
            (pos[:, 2] < 0.5, "drop"),
            ((x.touch[:, b] & 4) > 0, "body/floor"),
            ((x.touch[:, b] & 8) > 0, "ball collision"),
        ]:
            hit = np.flatnonzero(cond)
            if len(hit):
                fail(hit[0], f"ball {b} {kind}")
        # A flight is a continuous interval without load from *either* hand.
        free = (x.touch[:, b] & 3) == 0
        changes = np.diff(np.r_[0, free.astype(int), 0])
        for start, end in zip(np.where(changes == 1)[0], np.where(changes == -1)[0]):
            if end - start < 120:
                continue
            feed = start == 0
            if feed and b != 2:
                fail(start, "unexpected free start")
            src = None if feed else int(x.touch[start - 1, b] & 3) - 1
            if not feed and (
                src not in (0, 1)
                or vel[start, 2] < 1.0
                or pos[start:end, 2].max() - pos[start, 2] < 0.10
            ):
                fail(start, "lost support without a throw")
                continue
            ev = dict(
                ball=int(b),
                release_ms=int(start),
                source=src,
                apex_m=round(float(pos[start:end, 2].max()), 6),
                v0_mps=vel[start].round(6).tolist(),
                flight_ms=int(end - start),
                catch_ms=None,
            )
            events.append(ev)
            pred = predict_landing(
                pos[start], vel[start], 0.834 if phase == 2 else 0.852
            )
            if pred is not None:
                ev["forecast_m"] = pred[0].round(6).tolist()
            if end == len(pos):
                continue
            rec = int(x.touch[end, b] & 3) - 1
            if (
                rec not in (0, 1)
                or vel[end, 2] > -0.45
                or (not feed and rec != (src if phase == 2 else 1 - src))
            ):
                fail(end, "unexpected receiver / direction")
                continue
            # Require real support for >= 40 ms and quiet relative motion over 20 ms.
            stop = min(len(pos), end + 240)
            idx = slice(end, stop)
            delta = pos[idx] - x.palms[idx, rec]
            support = (x.touch[idx, b] & (1 << rec)) > 0
            speed = np.linalg.norm(np.diff(delta, axis=0) / DT, axis=1)
            settled = (
                (np.linalg.norm(delta[1:], axis=1) < 0.012)
                & (speed < 0.22)
                & support[1:]
            )
            quiet = (
                np.flatnonzero(
                    np.convolve(settled.astype(int), np.ones(20, dtype=int), "full")
                    >= 18
                )
                if len(settled)
                else []
            )
            ev.update(
                receiver=rec,
                impact_ms=int(end),
                incoming_mps=vel[end].round(5).tolist(),
                support_ms=int(support.sum()),
                impact_offset_mm=np.round(1000 * delta[0], 3).tolist(),
            )
            if support.sum() >= 40 and len(quiet):
                ev["catch_ms"] = int(end)
            elif stop - end >= 240:
                fail(end, "unsettled catch")
    events.sort(key=lambda e: e["release_ms"])
    launches = [e for e in events if e["source"] is not None]
    for a, b in zip(launches, launches[1:]):
        if phase != 2 and a["source"] == b["source"]:
            fail(b["release_ms"], "throw order")
    good = [
        e for e in launches if e["catch_ms"] is not None and e["catch_ms"] < first_fail
    ]
    duration = round(len(x.q) * DT, 4)
    report = dict(
        phase=phase,
        duration_s=duration,
        throws=len(launches),
        consecutive_catches=len(good),
        per_ball=[sum(e["ball"] == b for e in good) for b in range(n)],
        peak_speed_rad_s=np.abs(x.v[:, :26]).max(axis=0).round(5).tolist(),
        peak_motor_Nm=np.abs(x.torque).max(axis=0).round(5).tolist(),
        peak_ball_force_N=x.contact_force.max(axis=0).round(4).tolist(),
        violations=sorted(violations),
        events=events,
    )
    report["catch_span_s"] = (
        (good[-1]["catch_ms"] - good[0]["catch_ms"]) * DT if good else 0.0
    )
    success = len(good) >= 20
    if phase >= 4:
        success = (
            len(good) >= 2
            and (good[-1]["catch_ms"] - good[0]["catch_ms"]) >= 30000
            and all(k > 0 for k in report["per_ball"])
            and max(np.diff([e["catch_ms"] for e in good])) < 1500
        )
    report["pass"] = bool(not violations and success)
    if x.vision_mode != "off":
        report["vision"] = summary(x)
    return report
