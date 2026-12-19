"""Position-only simulated camera and delayed ballistic Kalman tracking.

Camera presets follow the G1 VisionChain (assets/G1.LICENSE). The estimator
uses timestamps, noisy 3D positions and a binary hand contact signal only.
"""

import json
from collections import deque

import numpy as np

from .ballistics import DOWN
from .scene import DT, ROOT

PRESETS = json.loads((ROOT / "configs/vision.json").read_text())
MODES = ("off", *PRESETS)
SAMPLE_MS = 5
TIMEOUT_MS = 120


class Camera:
    """The only vision component that receives simulated ball coordinates."""

    def __init__(self, cfg, seed):
        self.fps = cfg["fps"]
        self.delay = cfg["latency_ms"]
        self.sigma = np.array(cfg["sigma_mm"]) * 0.001
        self.drop = cfg["drop_probability"]
        # Do not couple camera noise to the number of randomized initial poses.
        self.rng = np.random.default_rng([seed, 0x5231])
        self.next_tick = 0
        self.queue = deque()
        self.times = []
        self.samples = []

    def capture(self, tick, xyz):
        assert tick == self.next_tick
        dropped = self.rng.random(len(xyz)) < self.drop
        observed = xyz + self.rng.normal(0, self.sigma, xyz.shape)
        observed[dropped] = np.nan
        self.times.append((tick, tick + self.delay))
        self.samples.append(observed)
        self.queue.append((tick + self.delay, tick, observed))
        # Exposure starts at t=0, then first physics step at/after k/fps.
        self.next_tick = (len(self.times) * 1000 + self.fps - 1) // self.fps

    def receive(self, tick):
        while self.queue and self.queue[0][0] <= tick:
            _, captured, measured = self.queue.popleft()
            yield captured, measured


class FlightFilter:
    """Three independent position/velocity filters at the last capture time."""

    def __init__(self, variance):
        self.variance = variance
        self.count = 0
        self.last = -1

    def predict(self, tick):
        t = (tick - self.last) * DT
        # MuJoCo integrates gravity at 1 kHz using semi-implicit Euler.
        p = self.p + t * self.v + 0.5 * t * (t + DT) * DOWN
        return p, self.v + t * DOWN

    def correct(self, tick, xyz):
        if not self.count:
            self.p = xyz.copy()
            self.v = np.zeros(3)
            self.pp = self.variance.copy()
            self.pv = np.zeros(3)
            self.vv = np.full(3, 100.0)  # broad velocity prior, no launch truth
        else:
            t = (tick - self.last) * DT
            p, v = self.predict(tick)
            # F P F^T. During free flight only gravity acts on the ball.
            pp = self.pp + t * (2 * self.pv + t * self.vv)
            pv = self.pv + t * self.vv
            denom = pp + self.variance
            innovation = xyz - p
            self.p = p + (pp / denom) * innovation
            self.v = v + (pv / denom) * innovation
            self.pp = pp * self.variance / denom
            self.pv = pv * self.variance / denom
            self.vv -= pv * pv / denom
        self.last = tick
        self.count += 1


class Tracker:
    """Consume delivered frames only. A hand contact ends the ballistic arc."""

    def __init__(self, count, cfg):
        self.filters = [
            FlightFilter((np.array(cfg["sigma_mm"]) * 0.001) ** 2) for _ in range(count)
        ]
        self.last_contact = [-1] * count
        self.startup_offsets = []

    def contact(self, tick, masks):
        # Tactile data comes from the last completed physics step.
        for b, mask in enumerate(masks):
            if mask & 3:
                self.last_contact[b] = tick
                self.filters[b].count = 0

    def observe(self, captured, measured, right_palm_x):
        if captured <= 65 and len(measured) == 3 and np.isfinite(measured[1, 0]):
            self.startup_offsets.append(measured[1, 0] - right_palm_x)
        for b, sample in enumerate(measured):
            # A queued image of the last arc must not seed the next throw.
            if captured > self.last_contact[b] and np.isfinite(sample[0]):
                self.filters[b].correct(captured, sample)

    def recenter(self):
        return len(self.startup_offsets) >= 2 and np.mean(self.startup_offsets) > 0.004

    def estimate(self, tick, dest):
        dest.fill(np.nan)
        for b, track in enumerate(self.filters):
            if track.count >= 3 and tick - track.last <= TIMEOUT_MS:
                dest[b, :3], dest[b, 3:] = track.predict(tick)


def summary(x):
    """Compact sensor counters for JSON reports, never fed back to control."""
    cfg = PRESETS[x.vision_mode]
    arrived = x.captures[:, 1] < len(x.q)
    missing = np.isnan(x.measurements[:, :, 0])
    return dict(
        mode=x.vision_mode,
        **cfg,
        frames=len(arrived),
        delivered_frames=int(arrived.sum()),
        dropped_per_ball=missing.sum(axis=0).tolist(),
        observed_per_ball=(~missing[arrived]).sum(axis=0).tolist(),
        drop_fraction=float(missing.mean()),
        preview_updates=len(x.preview),
        recentered=bool(x.recentered),
    )
