"""Causality, dropout, reproducibility and end-to-end control checks."""

import json
import unittest
from unittest.mock import patch

import numpy as np

from cascade.run import simulate
from cascade.scene import ROOT
from cascade.vision import Camera, PRESETS, Tracker

CFG = json.loads((ROOT / "configs/best.json").read_text())["5"]


class SimulatedVision(unittest.TestCase):
    def test_sampling_and_delivery(self):
        for mode, cfg in PRESETS.items():
            c = Camera(cfg, seed=21)
            point = np.array([[0.3, 0.1, 1.2]])
            for i in range(1000):
                if i == c.next_tick:
                    c.capture(i, point)
                for stamp, _ in c.receive(i):
                    self.assertEqual(i - stamp, cfg["latency_ms"])
            np.testing.assert_array_equal(
                np.asarray(c.times)[:, 0],
                np.ceil(np.arange(cfg["fps"]) * 1000 / cfg["fps"]),
            )
            self.assertEqual(len(c.times), cfg["fps"], mode)
            self.assertGreater(np.isnan(c.samples).sum(), 0, mode)

    def test_gravity_timeout_and_contact_barrier(self):
        t = Tracker(1, PRESETS["mild"])
        dest = np.empty((1, 6))
        for ms in [0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100]:
            s = ms * 0.001
            t.observe(
                ms, np.array([[0.3, s, 1.0 + 2 * s - 4.905 * s * (s + 0.001)]]), 0.0
            )
            t.estimate(ms + 16, dest)
            if ms < 20:
                self.assertTrue(np.isnan(dest).all())
        np.testing.assert_allclose(dest[0, 3:], [0, 1, 2 - 9.81 * 0.116], atol=0.0001)
        t.estimate(221, dest)
        self.assertTrue(np.isnan(dest).all())
        t.contact(230, [1])
        # The following frames arrived after touchdown but were captured before.
        for ms in [220, 225, 230]:
            t.observe(ms, np.array([[0.0, 0.0, 0.9]]), 0.0)
        t.estimate(250, dest)
        self.assertTrue(np.isnan(dest).all())

    def test_dark_camera_does_not_use_truth(self):
        # The same initial disturbance normally triggers the right-hand curl.
        _, exact = simulate(5, 1.0, CFG, 103, 0.005, vision="off")
        self.assertTrue(exact.recentered)
        with patch.dict(PRESETS["mild"], drop_probability=1.0):
            _, x = simulate(5, 1.0, CFG, 103, 0.005, vision="mild")
        self.assertFalse(x.recentered)
        self.assertFalse(len(x.preview))
        self.assertTrue(np.isnan(x.estimates).all())
        self.assertTrue(np.isnan(x.measurements).all())

    def test_observations_change_arm_commands(self):
        _, a = simulate(5, 1.15, CFG, 0, vision="moderate")
        _, b = simulate(5, 1.15, CFG, 1, vision="moderate")
        _, repeat = simulate(5, 1.15, CFG, 0, vision="moderate")
        np.testing.assert_array_equal(a.measurements, repeat.measurements)
        np.testing.assert_array_equal(a.torque, repeat.torque)
        np.testing.assert_array_equal(a.q[0], b.q[0])
        self.assertGreaterEqual(len(a.preview), 3)
        self.assertFalse(np.array_equal(a.preview, b.preview))
        self.assertGreater(np.max(abs(a.torque - b.torque)), 1e-4)
        for ms, ball, *_ in a.preview:
            self.assertTrue(np.isfinite(a.estimates[int(ms) // 5, int(ball)]).all())


if __name__ == "__main__":
    unittest.main()
