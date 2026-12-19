"""Audit recorded vision samples offline. No MuJoCo or controller runs here.

At each preview decision compare the estimated and true ballistic intersections
with the same horizontal plane. The logged arm correction is a different
quantity: it includes the nominal hand position and must not be used as the
sensor error. Timing and record integrity are checked independently of accuracy.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from cascade.ballistics import predict_landing

CONFIG = Path(__file__).resolve().parents[1] / "configs" / "vision.json"
ESTIMATE_MS = 5


def _errors(vectors):
    """Per-axis signed bias, population std, and Euclidean error statistics."""
    a = np.asarray(vectors, dtype=float)
    if not len(a):
        return {"samples": 0, "rmse": None, "p95": None, "max": None}
    norm = np.linalg.norm(a, axis=1)
    return {
        "samples": len(a),
        "axis_bias": a.mean(axis=0).tolist(),
        "axis_std": a.std(axis=0).tolist(),
        "rmse": float(np.sqrt(np.mean(norm**2))),
        "p95": float(np.percentile(norm, 95)),
        "max": float(norm.max()),
    }


def _flight_age(touch):
    """Identify sustained unsupported intervals, excluding contact chatter."""
    age = np.full_like(touch, -1, dtype=int)
    for ball, column in enumerate(touch.T):
        supported = np.r_[-1, np.flatnonzero(column), len(column)]
        for i, j in zip(supported[:-1], supported[1:]):
            if j - i - 1 >= 120:
                age[i + 1 : j, ball] = np.arange(j - i - 1)
    return age[::ESTIMATE_MS]


def _state_errors(estimate, truth, ready, mask):
    valid = mask & ready
    delta = estimate[valid] - truth[valid]
    total = int(mask.sum())
    return {
        "eligible_ball_ticks": total,
        "valid_ball_ticks": len(delta),
        "coverage": len(delta) / total if total else None,
        "position_mm": _errors(1000 * delta[:, :3]),
        "velocity_m_s": _errors(delta[:, 3:]),
    }


def _fit(sample_ms, observations, tick, variance):
    """Batch equivalent of the constant-gravity Kalman filter, without truth.

    Subtract gravity from each sample and fit an intercept and velocity.
    The velocity prior is zero with variance 100 (m/s)^2. Time starts at
    the first valid exposure, not the first possible delivery time.
    """
    t = (sample_ms - sample_ms[0]) / 1000
    z = observations.copy()
    z[:, 2] += 4.905 * t * (t + 0.001)
    center = t.mean()
    x = t - center
    slope = (x @ z) / (x @ x + variance / 100.0)
    dt = (tick - sample_ms[0]) / 1000
    pred = z.mean(axis=0) + slope * (dt - center)
    pred[2] -= 4.905 * dt * (dt + 0.001)
    slope[2] -= 9.81 * dt
    return pred, slope


def _causality(
    ticks, touch, capture, delivery, obs, est, valid, ready, profile, failures
):
    """Independently refit estimates using only information available then."""
    counts, ages = [], []
    max_p = max_v = 0.0
    variance = (np.asarray(profile["sigma_mm"]) / 1000) ** 2
    for b in range(touch.shape[1]):
        when = ticks[ready[:, b]]
        if not len(when):
            continue
        contact = np.flatnonzero(touch[:, b] & 3)
        # The impulse of step i cannot be observed until the next tick.
        last = np.r_[-1, contact][np.searchsorted(contact, when)]
        captured = capture[valid[:, b]]
        arrived = delivery[valid[:, b]]
        measurements = obs[valid[:, b], b]
        after = np.searchsorted(captured, last, side="right")
        stop = np.searchsorted(arrived, when, side="right")
        for tick, lo, hi in zip(when, after, stop):
            counts.append(max(0, int(hi - lo)))
            if hi - lo < 3:
                continue
            ages.append(int(tick - captured[hi - 1]))
            p, v = _fit(captured[lo:hi], measurements[lo:hi], tick, variance)
            recorded = est[tick // ESTIMATE_MS, b]
            max_p = max(max_p, float(np.max(np.abs(p - recorded[:3]))))
            max_v = max(max_v, float(np.max(np.abs(v - recorded[3:]))))
    missing = sum(c < 3 for c in counts)
    if missing:
        failures.append("estimate before three valid post-contact deliveries")
    if max(ages, default=0) > 120:
        failures.append("estimate after the 120 ms tracking timeout")
    if max(max_p, max_v) > 1e-7:
        failures.append("logged estimate differs from causal measurement-only refit")
    return {
        "ready_estimates": len(counts),
        "insufficient_evidence": missing,
        "min_available_samples": min(counts, default=None),
        "max_newest_sample_age_ms": max(ages, default=None),
        "max_refit_position_difference_m": max_p,
        "max_refit_velocity_difference_m_s": max_v,
    }


def _preview(rows, phase, estimated, truth, ready, age, failures):
    plane = 0.834 if phase == 2 else 0.852
    error, time_error = [], []
    missing, wrong_side, off_flight = 0, 0, 0
    for tick, ball, arm, _, _ in rows:
        k, b = int(tick) // ESTIMATE_MS, int(ball)
        if (
            tick != k * ESTIMATE_MS
            or not 0 <= k < len(estimated)
            or ball != b
            or not 0 <= b < truth.shape[1]
            or arm not in (0, 1)
        ):
            failures.append("invalid preview timestamp, ball or arm")
            continue
        if not ready[k, b]:
            missing += 1
            continue
        off_flight += int(age[k, b] < 0)
        u, t = estimated[k, b], truth[k, b]
        pred = predict_landing(u[:3], u[3:], plane)
        actual = predict_landing(t[:3], t[3:], plane)
        if pred is None or actual is None:
            continue
        wrong_side += int((actual[0][1] < 0) != arm)
        error.append((pred[0][:2] - actual[0][:2]) * 1000)
        time_error.append((pred[1] - actual[1]) * 1000)
    if missing:
        failures.append("preview recorded without a valid estimate")
    return {
        "decisions": len(rows),
        "plane_m": plane,
        "missing_estimates": missing,
        "outside_sustained_flight": off_flight,
        "receiver_side_disagreements": wrong_side,
        "landing_xy_error_mm": _errors(error),
        "time_to_plane_rmse_ms": float(np.sqrt(np.mean(np.square(time_error))))
        if time_error
        else None,
    }


def audit(path, phase=5):
    """Check one NPZ. A pass concerns telemetry integrity, not task success."""
    with np.load(path, allow_pickle=False) as z:
        mode = str(z["vision_mode"].item())
        q, v, touch = z["q"], z["v"], z["touch"]
        times, obs = z["captures"], z["measurements"]
        est, preview = z["estimates"], z["preview"]
    profile = json.loads(CONFIG.read_text())[mode]
    steps, n = touch.shape
    ticks = np.arange(0, steps, ESTIMATE_MS)
    if (
        not steps
        or n != max(1, phase - 2)
        or q.shape != (steps, 26 + n * 7)
        or v.shape != (steps, 26 + n * 6)
    ):
        raise ValueError(f"{path}: inconsistent phase or state array dimensions")
    if (
        times.shape != (len(times), 2)
        or obs.shape != (len(times), n, 3)
        or est.shape != (len(ticks), n, 6)
        or preview.shape != (len(preview), 5)
    ):
        raise ValueError(f"{path}: inconsistent vision array dimensions")
    if not all(np.isfinite(a).all() for a in (q, v, times, preview)):
        raise ValueError(f"{path}: nonfinite state, timing or preview data")
    if not np.equal(times, np.floor(times)).all():
        raise ValueError(f"{path}: noninteger capture or delivery tick")
    capture, delivery = times.astype(int).T
    if not len(times) or np.any((capture < 0) | (capture >= steps)):
        raise ValueError(f"{path}: missing or out-of-range capture timestamps")
    failures = []
    fps = profile["fps"]
    # The first 1 ms physics tick at or after each exposure, without drift.
    planned = np.ceil(
        np.arange(int(np.ceil(steps * fps / 1000)) + 1) * 1000 / fps
    ).astype(int)
    planned = planned[planned < steps]
    if not np.array_equal(capture, planned):
        failures.append("capture schedule differs from configured sample rate")
    delay = delivery - capture
    if np.any(delay != profile["latency_ms"]) or np.any(delay < 0):
        failures.append("scheduled delivery delay differs from configuration")
    delivered = delivery < steps
    pos = q[:, 26:].reshape(steps, n, 7)[:, :, :3]
    vel = v[:, 26:].reshape(steps, n, 6)[:, :, :3]
    truth = np.concatenate([pos[ticks], vel[ticks]], axis=2)
    valid = np.isfinite(obs).all(axis=2)
    dropped = np.isnan(obs).all(axis=2)
    ready = np.isfinite(est).all(axis=2)
    if not (valid | dropped).all() or not (ready | np.isnan(est).all(axis=2)).all():
        failures.append("partial or infinite measurement/estimate")
    causal = _causality(
        ticks, touch, capture, delivery, obs, est, valid, ready, profile, failures
    )
    diff = (obs - pos[capture]) * 1000
    age = _flight_age(touch)
    decision = _preview(preview, phase, est, truth, ready, age, failures)
    return {
        "file": str(path),
        "phase": phase,
        "vision_mode": mode,
        "configured": {
            k: profile[k] for k in ("fps", "latency_ms", "sigma_mm", "drop_probability")
        },
        "sampling": {
            "captures": len(capture),
            "expected_captures": len(planned),
            "observed_fps": float(
                (len(capture) - 1) * 1000 / (capture[-1] - capture[0])
            )
            if capture[-1] > capture[0]
            else None,
            "intervals_ms": np.unique(np.diff(capture)).tolist(),
            "scheduled_latency_ms": np.unique(delay).tolist(),
            "delivery_ticks_within_trace": int(delivered.sum()),
            "pending_frames_at_end": int((~delivered).sum()),
        },
        "observations": {
            "ball_samples": int(valid.size),
            "dropped_ball_samples": int(dropped.sum()),
            "drop_rate": float(dropped.mean()),
            "drop_rate_by_ball": dropped.mean(axis=0).tolist(),
            "all_valid_error_mm": _errors(diff[valid]),
            "delivered_valid_error_mm": _errors(diff[valid & delivered[:, None]]),
        },
        "estimate_interval_ms": ESTIMATE_MS,
        "causality": causal,
        "flight": _state_errors(est, truth, ready, age >= 0),
        "flight_after_100_ms": _state_errors(est, truth, ready, age >= 100),
        "preview": decision,
        "pass": not failures,
        "failures": failures,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("traces", nargs="+", type=Path)
    parser.add_argument("--phase", type=int, default=5, choices=(2, 3, 4, 5))
    args = parser.parse_args()
    results = [audit(path, args.phase) for path in args.traces]
    print(json.dumps(results, indent=2, allow_nan=False))
    return 0 if all(r["pass"] for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
