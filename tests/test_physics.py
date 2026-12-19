"""Small deterministic checks for the physical and scoring contract."""

import json
import unittest

import mujoco as mj
import numpy as np

from cascade.ballistics import launch_velocity, predict_landing
from cascade.metrics import evaluate
from cascade.plan import ArmIK
from cascade.run import simulate
from cascade.scene import DT, MASS, ROOT, build


class Physics(unittest.TestCase):
    def test_original_robot_colors(self):
        original = mj.MjModel.from_xml_path(str(ROOT / "assets/r1_dex.xml"))
        scene = build(3, visual=True)
        # Only the floor and the three new balls have scene-specific colors.
        self.assertEqual(scene.ngeom, original.ngeom + 3)
        robot = np.flatnonzero(original.geom_bodyid != 0)
        for key in ("geom_dataid", "geom_matid", "geom_rgba"):
            np.testing.assert_array_equal(
                getattr(scene, key)[robot], getattr(original, key)[robot]
            )
        np.testing.assert_array_equal(
            scene.mat_rgba[: original.nmat], original.mat_rgba
        )

    def test_native_checker(self):
        m = build(3, visual=True)
        floor = m.geom("floor")
        mid = m.material("groundplane").id
        tid = m.texture("groundplane").id
        self.assertEqual(floor.matid[0], mid)
        self.assertEqual(m.mat_texid[mid, mj.mjtTextureRole.mjTEXROLE_RGB], tid)
        np.testing.assert_array_equal(m.mat_texrepeat[mid], [5, 5])
        start = m.tex_adr[tid]
        tile = m.tex_data[start : start + 300 * 300 * 3].reshape(300, 300, 3)
        np.testing.assert_array_equal(tile[75, 75], tile[225, 225])
        np.testing.assert_array_equal(tile[75, 225], tile[225, 75])
        self.assertTrue(np.all(tile[75, 75] > tile[75, 225]))
        np.testing.assert_array_equal(floor.friction, build(3).geom("floor").friction)

    def test_model(self):
        m = build(3)
        self.assertEqual((m.nu, m.nq, m.nv), (26, 47, 44))
        self.assertEqual(m.neq, 0)
        self.assertEqual(m.opt.timestep, DT)
        np.testing.assert_equal(m.opt.gravity, [0, 0, -9.81])
        for k in range(3):
            body = m.body(f"ball{k}")
            self.assertAlmostEqual(body.mass[0], MASS)
            self.assertEqual(m.body_gravcomp[body.id], 0.0)
            self.assertEqual(m.jnt_type[26 + k], mj.mjtJoint.mjJNT_FREE)
            self.assertTrue(m.geom(f"ball{k}").contype[0])
        self.assertTrue(np.all(m.actuator_ctrllimited))
        self.assertTrue(np.all(m.actuator_trnid[:, 0] < 26))
        self.assertTrue(np.all(m.jnt_limited[:26]))
        np.testing.assert_allclose(m.actuator_ctrlrange[:5, 1], [60, 60, 33, 33, 33])

    def test_ballistic_round_trip(self):
        p = np.array([0.323, 0.11, 0.852])
        goal = np.array([0.323, -0.220, 0.852])
        v = launch_velocity(p, goal, 0.59)
        q, t = predict_landing(p, v, goal[2])
        np.testing.assert_allclose(q, goal, atol=1e-10)
        self.assertAlmostEqual(t, 0.59)

    def test_ik(self):
        m = build(1)
        solver = ArmIK(m)
        for p in [[0.323, 0.11, 0.852], [0.323, 0.22, 0.852], [0.323, 0.14, 0.73]]:
            solver.solve(np.array(p))
            self.assertLess(
                np.linalg.norm(solver.d.site("left_center").xpos - p), 0.002
            )
            self.assertGreater(
                -solver.d.site("left_center").xmat.reshape(3, 3)[2, 1], 0.87
            )

    def test_contact_and_gravity(self):
        cfg = json.loads((ROOT / "configs/best.json").read_text())["5"]
        model, x = simulate(5, 3.0, cfg)
        report = evaluate(model, x, 5)
        self.assertFalse(
            report["pass"]
        )  # too short, even when all completed throws succeed
        self.assertEqual(report["violations"], [])
        self.assertEqual(report["consecutive_catches"], 7)
        self.assertIsNone(report["events"][0]["source"])
        self.assertFalse(x.recentered)
        for k in range(3):
            v = x.v[:, 26 + k * 6 : 29 + k * 6]
            g = np.diff(v, axis=0)[x.touch[:-1, k] == 0] / DT
            self.assertLess(np.abs(g - model.opt.gravity).max(), 1e-8)
        _, stress = simulate(5, 1.6, cfg, 103, 0.005)
        self.assertTrue(stress.recentered)
        self.assertEqual(evaluate(model, stress, 5)["violations"], [])


if __name__ == "__main__":
    unittest.main()
