"""CPU-only synthetic tests. No images, model downloads or simulator needed."""

import json
import math
import unittest

import cv2
import numpy as np

if __package__:
    from .test_x5_motion import fixture
    from .x5_motion import X5Model
    from .x5_policy import build_plan, head_projector
else:
    from test_x5_motion import fixture
    from x5_motion import X5Model
    from x5_policy import build_plan, head_projector


def cuboid(x, y, sizes=(.050, .035, .035), K=None):
    """Independent pinhole projection of all eight vertices of a synthetic box."""
    if K is None:
        f = 640*10/22.212
        K = np.array([[f, 0., 320.], [0., f, 240.], [0., 0., 1.]])
    sx, sy, height = sizes
    points = np.array([[x+i*sx/2, y+j*sy/2, .765+k*height]
                       for i in (-1, 1) for j in (-1, 1) for k in (0, 1)])
    a, b, c = (points-[0., -.41, 1.308]).T
    rays = np.column_stack((a, -math.sqrt(.75)*b-.5*c, .5*b-math.sqrt(.75)*c))
    pixel = rays @ K.T
    uv = np.rint(pixel[:, :2]/pixel[:, 2:]).astype(np.int32)
    mask = np.zeros((480, 640), np.uint8)
    cv2.fillConvexPoly(mask, cv2.convexHull(uv), 255)
    image = np.full((*mask.shape, 3), 162, np.uint8)
    image[mask > 0] = [59, 120, 211]
    u, v, w, h = cv2.boundingRect(mask)
    return image, [u-3, v-3, u+w+3, v+h+3], mask


class PolicyTests(unittest.TestCase):
    def setUp(self):
        self.q = np.zeros(14)
        self.q[6] = .81
        self.q[13] = .92
        self.urdf = fixture()

    def test_usd_camera_convention(self):
        project = head_projector(None)
        centre = project(320, 240, .765)
        np.testing.assert_allclose(centre, [0., -.41 + .543/math.sqrt(3)], atol=1e-9)
        self.assertGreater(project(330, 240, .765)[0], 0.)
        self.assertLess(project(320, 250, .765)[1], centre[1])
        self.assertLess(project(320, 240, .8)[1], centre[1])
        with self.assertRaises(ValueError):
            head_projector(np.zeros((3, 3)))

    def test_dual_arm_path_preserves_passive_and_probes_before_lift(self):
        for side, x in (("left", -.18), ("right", .18)):
            with self.subTest(side=side):
                image, box, _ = cuboid(x, -.11)
                path, info = build_plan(image, self.q, box, self.urdf)
                self.assertTrue(info["ok"], info["reason"])
                json.dumps(info, allow_nan=False)
                self.assertEqual(info["arm"], side)
                self.assertEqual(info["steps"], len(info["phases"]))
                self.assertEqual(path.shape, (info["steps"], 14))
                self.assertLessEqual(len(path), 200)
                self.assertTrue(np.isfinite(path).all())
                offset = 0 if side == "left" else 7
                other = slice(7-offset, 14-offset)
                np.testing.assert_array_equal(path[:, other], np.tile(self.q[other], (len(path), 1)))
                arm = X5Model(fixture(), side)
                g = info["grasp"]
                self.assertLess(math.hypot(g["x"]-x, g["y"]+.11), .006)
                self.assertLess(info["grip_close"]*.088, .035)
                self.assertGreaterEqual(info["estimated_tip_clearance_m"], .001)
                end = info["probe_end"]
                self.assertEqual(info["phases"][end-1:end+1], ["test_lift", "lift"])
                for step, dz in ((end-1, .03), (-1, .15)):
                    p = arm.fk(path[step, offset:offset+6])
                    np.testing.assert_allclose(p[:3, 3], [g["x"], g["y"], g["z"]+dz], atol=3e-5)
                    self.assertAlmostEqual(path[step, offset+6], info["grip_close"])
                angles = np.vstack((self.q, path))[:, offset:offset+6]
                self.assertLessEqual(25*np.abs(np.diff(angles, axis=0)).max(), 2.40001)

    def test_foreshortening_of_tall_object(self):
        image, box, _ = cuboid(-.18, -.11, (.035, .035, .085))
        path, info = build_plan(image, self.q, box, self.urdf)
        self.assertGreater(len(path), 0)
        self.assertAlmostEqual(info["edge_height_m"], .085, delta=.012)
        self.assertLess(info["core_fraction"], .75)
        g = info["grasp"]
        self.assertLess(math.hypot(g["x"]+.18, g["y"]+.11), .008)
        self.assertLess(info["grip_close"]*.088, .035)

    def test_custom_intrinsics_mask_and_height_overrides(self):
        K = np.array([[357., 0., 310.], [0., 360., 228.], [0., 0., 1.]])
        image, box, mask = cuboid(.19, -.12, K=K)
        image[:] = 0
        path, info = build_plan(image, self.q, box, self.urdf, K=K, mask=mask,
                                projection_height=.018, grasp_height=.021, grip_close=.12)
        self.assertTrue(len(path))
        g = info["grasp"]
        self.assertLess(math.hypot(g["x"]-.19, g["y"]+.12), .005)
        self.assertAlmostEqual(g["z"], .786)
        self.assertEqual(info["source"], "mask")
        self.assertAlmostEqual(path[-1, 13], .12)
        self.assertEqual(info["K"], K.tolist())
        self.assertEqual(info["core_fraction"], 1.)

    def test_point_ignores_larger_neighbour_and_background_gradient(self):
        y, x = np.indices((480, 640))
        image = np.repeat((137+.05*x-.07*y)[:, :, None], 3, axis=2)
        image = np.clip(image, 0, 255).astype(np.uint8)
        cv2.rectangle(image, (219, 238), (241, 253), (155, 111, 65), -1)
        cv2.rectangle(image, (255, 231), (283, 267), (42, 80, 171), -1)
        path, info = build_plan(image, self.q, None, self.urdf, point=(227, 248))
        self.assertTrue(len(path))
        self.assertEqual(info["source"], "point")
        self.assertLess(abs(info["grasp"]["u"]-230), 3.)
        self.assertLess(info["box"][2], 250)
        self.assertEqual(info["arm"], "left")

    def test_point_in_a_hole(self):
        image = np.full((480, 640, 3), 151, np.uint8)
        cv2.circle(image, (410, 250), 14, (200, 86, 12), -1)
        cv2.circle(image, (410, 250), 8, (151, 151, 151), -1)
        path, info = build_plan(image, self.q, None, self.urdf, point=(410., 250.))
        self.assertTrue(len(path))
        self.assertEqual(info["core_fraction"], 1.)
        self.assertLess(math.hypot(info["grasp"]["u"]-410, info["grasp"]["v"]-250), 4.)

    def test_repeatable_and_no_input_mutations(self):
        image, box, _ = cuboid(-.18, -.11)
        before = image.copy(), self.q.copy(), box.copy()
        a, first = build_plan(image, self.q, box, self.urdf)
        b, second = build_plan(image, self.q, box, self.urdf)
        np.testing.assert_array_equal(a, b)
        self.assertEqual(first, second)
        np.testing.assert_array_equal(image, before[0])
        np.testing.assert_array_equal(self.q, before[1])
        self.assertEqual(box, before[2])
        self.assertEqual(self.urdf.tell(), 0)

    def test_fail_closed_without_mask_evidence_or_reach(self):
        image, box, mask = cuboid(-.18, -.11)
        blank = np.full_like(image, 120)
        cases = [
            (blank, None, dict(point=(229, 240)), "no_supported_foreground"),
            (blank, box, {}, "no_supported_foreground"),
            (image, box, dict(mask=np.zeros_like(mask)), "no_supported_foreground"),
            (image, box, dict(point=(512, 241)), "point_box_mismatch"),
            (image, None, dict(point=(-1, 29)), "point_outside_image"),
            (image, box, dict(grasp_height=.005), "insufficient_fingertip_clearance"),
            (image, box, dict(max_steps=10), "no_admissible_path"),
            (image, box, dict(camera_xyz=(2., -.41, 1.308)), "no_admissible_path"),
        ]
        for rgb, b, opts, reason in cases:
            with self.subTest(reason=reason):
                path, info = build_plan(rgb, self.q, b, self.urdf, **opts)
                self.assertEqual(path.shape, (0, 14))
                self.assertEqual(info["reason"], reason)
                self.assertFalse(info["ok"])
                json.dumps(info, allow_nan=False)

    def test_bad_arguments(self):
        image, box, _ = cuboid(-.18, -.11)
        for bad in (self.q[:-1], np.full(14, np.nan), np.full(14, 2.)):
            with self.assertRaises(ValueError):
                build_plan(image, bad, box, self.urdf)
        with self.assertRaises(ValueError):
            build_plan(image, self.q, None, self.urdf)
        with self.assertRaises(ValueError):
            build_plan(image, self.q, [5, 2, 1, 9], self.urdf)


if __name__ == "__main__":
    unittest.main()
