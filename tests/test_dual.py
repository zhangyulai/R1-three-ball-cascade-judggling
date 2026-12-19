"""Check the head mount, projection convention and overlay time alignment."""

import unittest

import mujoco as mj
import numpy as np

from cascade.dual import Telemetry, project
from cascade.scene import build


class DualCamera(unittest.TestCase):
    def test_head_mount_and_projection(self):
        model = build(3, True)
        d = mj.MjData(model)
        cid = model.cam("head").id
        self.assertEqual(model.cam_bodyid[cid], model.body("head_yaw_link").id)
        for yaw in (-0.2, 0.2):
            d.joint("head_yaw_joint").qpos[0] = yaw
            mj.mj_forward(model, d)
            p = d.cam_xpos[cid]
            r = d.cam_xmat[cid].reshape(3, 3)
            np.testing.assert_allclose(p, d.site("head_camera").xpos, atol=1e-10)
            pts = p + np.array([[0, 0, -1], [0.1, 0.1, -1], [0, 0, 1]]) @ r.T
            uv = project(pts, p, r, 90, 960, 1080)
            np.testing.assert_allclose(uv[:2], [[480, 540], [534, 486]], atol=1e-9)
            self.assertTrue(np.isnan(uv[2]).all())

    def test_delayed_data_never_leads_video(self):
        trace = dict(
            vision_mode=np.array("mild"),
            captures=np.array([[0, 16], [10, 26], [20, 36]]),
            measurements=np.array(
                [[[0.4, 0.1, 1.0]], [[np.nan] * 3], [[0.6, 0.1, 1.0]]]
            ),
            estimates=np.arange(60, dtype=float).reshape(10, 1, 6),
            touch=np.zeros((50, 1), np.uint8),
        )
        log = Telemetry(trace)
        self.assertIsNone(log.read(15))
        np.testing.assert_array_equal(log.read(16)[0], [0, 16])
        self.assertEqual(log.read(25)[1][0, 0], 0.4)
        self.assertTrue(np.isnan(log.read(26)[1]).all())
        np.testing.assert_array_equal(log.read(29)[2], trace["estimates"][5, :, :3])
        trace["touch"][27, 0] = 1
        self.assertTrue(np.isnan(log.read(28)[2]).all())
        self.assertTrue(np.isfinite(trace["estimates"]).all())


if __name__ == "__main__":
    unittest.main()
