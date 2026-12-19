"""Run a single, uninterrupted MuJoCo experiment. No state writes after initialization."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np

from .control import Servo
from .plan import cycle, segment
from .preview import Preview, smooth
from .scene import DT, MIRROR, SIDES, build
from .vision import PRESETS, SAMPLE_MS, Camera, Tracker


@dataclass
class Trace:
    q: np.ndarray
    v: np.ndarray
    torque: np.ndarray
    touch: np.ndarray
    palms: np.ndarray
    contact_force: np.ndarray
    preview: np.ndarray | None = None
    recentered: bool = False
    vision_mode: str = "off"
    captures: np.ndarray | None = None
    measurements: np.ndarray | None = None
    estimates: np.ndarray | None = None

    def save(self, name):
        np.savez_compressed(
            name, **{k: v for k, v in vars(self).items() if v is not None}
        )


def schedule(m, phase, steps, cfg):
    F, D = cfg.get("F", 590), cfg.get("D", 460)
    gap = cfg.get("gap", 336)
    beat = (F + D) // 3
    recover = {2: F, 3: 2 * F + D, 4: F + gap, 5: F - beat}[phase]
    q, path, vel = cycle(m, cross=phase != 2, recover=recover, **cfg)
    t = np.arange(steps + 2)
    start = 120 if phase != 5 else cfg.get("start", 12)
    left = q[np.maximum(t - start, 0) % len(q)]
    right = np.tile(q[0] * MIRROR, (len(t), 1))
    if phase == 3:
        right = q[(t - start - F - D) % len(q)] * MIRROR
        j = 440
        v = (right[j + 1] - right[j - 1]) / (2 * DT)
        a = (right[j + 1] + right[j - 1] - 2 * right[j]) / DT**2
        right[: j + 1] = segment(j, q[334] * MIRROR, right[j], w=v, b=a)
    if phase == 5:
        assert 3 * beat == F + D and len(q) == 2 * beat
        right = q[np.maximum(t - start - beat, 0) % len(q)] * MIRROR
    if phase == 4:
        rq, _, _ = cycle(m, cross=True, recover=F - gap, **cfg)
        tick = np.maximum(t - start - gap, 0) % len(q)
        right = rq[np.where(tick < len(rq), tick, 0)] * MIRROR
    head = np.zeros((len(t), 2))
    if cfg.get("look"):
        # Keep the face oriented toward the working volume, with small anticipatory
        # yaw movements. No change to the welded trunk or leg poses.
        if phase == 5:
            angle = np.pi * (t - start - 96) / beat
            head[:, 1] = 0.068 * np.cos(angle + 0.62) * smooth(t / 350)
            head[:, 0] = 0.093 + 0.037 * np.cos(2 * angle + 0.4) * smooth(t / 350)
        elif phase == 3:
            head[:, 1] = 0.15 * np.cos(np.pi * (t - start - 96) / (F + D))
            head[:, 0] = 0.15 + 0.08 * np.cos(
                2 * np.pi * (t - start - 96) / (F + D) + 1.2
            )
        else:
            head[:, 0] = 0.115
            head[:, 1] = 0.18 if phase == 2 else 0
    return np.column_stack((left, right, head))


def simulate(
    phase,
    seconds,
    cfg,
    seed=0,
    jitter=0.0,
    visual=False,
    callback=None,
    *,
    vision="off",
):
    n = max(1, phase - 2)
    steps = round(seconds / DT)
    if steps < 500:
        raise ValueError("At least 500 physics steps are needed")
    m = build(n, visual)
    d = mj.MjData(m)
    servo = Servo(m)
    ref = schedule(m, phase, steps, cfg)
    dref = np.diff(ref, axis=0, prepend=ref[:1]) / DT
    ddref = np.diff(dref, axis=0) / DT
    sid = np.array([m.site(s + "_center").id for s in SIDES])
    gids = np.array([m.geom(f"ball{i}").id for i in range(n)])
    isball = np.full(m.ngeom, -1)
    isball[gids] = np.arange(n)
    hand = np.full(m.ngeom, 4)
    for g in range(m.ngeom):
        body = m.body(m.geom_bodyid[g]).name
        for k, side in enumerate(SIDES):
            if body.startswith(side + "_hand_"):
                hand[g] = 1 << k
    d.qpos[:26] = ref[0]
    mj.mj_forward(m, d)
    rng = np.random.default_rng(seed)
    for b in range(n):
        if b == 2:
            # Feed from rest. Ball 2 has no prescribed velocity, before or after release.
            F, D = cfg.get("F", 590), cfg.get("D", 460)
            impact = (cfg.get("start", 12) + 96 + F - (F + D) // 3) * DT
            xyz = np.array(
                [0.323, 0.220, 0.852 + 4.905 * impact * (impact + DT)]
            ) + cfg.get("feed_offset", [0, 0, 0])
        else:
            xyz = d.site_xpos[sid[b]].copy()
        if jitter and b < 2:
            xyz[2] += 3 * jitter  # ensure clearance for randomized starts
        xyz[:2] += rng.uniform(-jitter, jitter, 2)
        d.qpos[26 + b * 7 : 29 + b * 7] = xyz
    mj.mj_forward(m, d)
    out = Trace(
        np.empty((steps, m.nq)),
        np.empty((steps, m.nv)),
        np.empty((steps, m.nu)),
        np.zeros((steps, n), np.uint8),
        np.empty((steps, 2, 3)),
        np.zeros((steps, n)),
    )
    force = np.zeros(6)
    preview = Preview(m, phase, cfg.get("preview", 0.0))

    out.vision_mode = vision
    camera = tracker = None
    if vision != "off":
        settings = PRESETS[vision]
        camera = Camera(settings, seed)
        tracker = Tracker(n, settings)
        out.estimates = np.empty((len(range(0, steps, SAMPLE_MS)), n, 6))

    for i in range(steps):
        out.q[i] = d.qpos
        out.v[i] = d.qvel
        if camera is not None:
            if i == camera.next_tick:
                camera.capture(i, d.qpos[26:].reshape(n, 7)[:, :3])
            if i:
                tracker.contact(i - 1, out.touch[i - 1])
            for captured, observed in camera.receive(i):
                tracker.observe(captured, observed, out.palms[captured, 1, 0])
            if i % SAMPLE_MS == 0:
                tracker.estimate(i, out.estimates[i // SAMPLE_MS])
        # The second ball can roll onto the first phalanges at startup. If it
        # actually has, briefly curl both fingers to roll it back onto the palm.
        if (
            phase == 5
            and i == 65
            and cfg.get("recenter_rad", 0.0)
            and (
                tracker.recenter()
                if tracker is not None
                else d.qpos[33] - d.site_xpos[sid[1], 0] > 0.004
            )
        ):
            out.recentered = True
            t = np.arange(251)
            close = smooth((t - 65) / 80) - smooth((t - 150) / 100)
            cols = [20, 22]  # right middle and index, proximal joints
            ref[:251, cols] += cfg["recenter_rad"] * close[:, None]
            dref[1:252, cols] = np.diff(ref[:252, cols], axis=0) / DT
            ddref[:251, cols] = np.diff(dref[:252, cols], axis=0) / DT
        if preview.gain and i > 0 and i % SAMPLE_MS == 0:
            if tracker is None:
                states = np.column_stack(
                    (d.qpos[26:].reshape(n, 7)[:, :3], d.qvel[26:].reshape(n, 6)[:, :3])
                )
            else:
                states = out.estimates[i // SAMPLE_MS]
            preview.update(i, states, ref, dref, ddref)
        servo.step(d, ref[i], dref[i], ddref[i])
        out.torque[i] = d.ctrl
        out.palms[i] = d.site_xpos[sid]
        for j, c in enumerate(d.contact):
            a, b = c.geom
            if isball[b] < 0:
                a, b = b, a
            k = isball[b]
            if k >= 0 and c.efc_address >= 0:
                mj.mj_contactForce(m, d, j, force)
                if force[0] > 1e-5:
                    if isball[a] >= 0:
                        out.touch[i, k] |= 8
                        out.touch[i, isball[a]] |= 8
                    else:
                        out.touch[i, k] |= hand[a]
                    out.contact_force[i, k] += force[0]
        if callback and callback(i, m, d) is False:
            raise InterruptedError
    if camera is not None:
        out.captures = np.asarray(camera.times)
        out.measurements = np.asarray(camera.samples)
    out.preview = np.asarray(preview.history).reshape(-1, 5)
    return m, out
