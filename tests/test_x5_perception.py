"""Synthetic geometry and image fixtures. No simulation or recorded layouts."""

import math
import unittest

import cv2
import numpy as np

from x5_perception import propose_grasps


def project(u, v, z):
    return (u-200)/1000., (150-v)/1000.


def box(mask, pad=4):
    x, y, w, h = cv2.boundingRect(mask)
    return [x-pad, y-pad, x+w+pad, y+h+pad]


def angle_error(yaw, expected):
    return abs((yaw-expected + math.pi/2) % math.pi - math.pi/2)


def colour_frame(mask, contrast, textured=False, seed=23):
    y, x = np.indices(mask.shape)
    table = 124 + .05*x - .04*y
    if textured:
        table += 7*np.sin(.808*x+.216*y) + 5*np.sin(.451*x)
    rgb = np.repeat(table[:, :, None], 3, axis=2)
    rgb[mask > 0] += contrast
    rgb += np.random.default_rng(seed).normal(0, 2, rgb.shape)
    return np.clip(rgb, 0, 255).astype(np.uint8)


class PerceptionTests(unittest.TestCase):
    def setUp(self):
        self.rgb = np.zeros((300, 400, 3), np.uint8)
        self.mask = np.zeros(self.rgb.shape[:2], np.uint8)

    def proposals(self, **kwargs):
        return propose_grasps(self.rgb, box(self.mask), project, mask=self.mask, **kwargs)

    def test_rotated_box_short_axis_and_candidate_order(self):
        polygon = cv2.boxPoints(((200., 150.), (60., 32.), 32.))
        cv2.fillPoly(self.mask, [polygon.round().astype(np.int32)], 255)
        poses = self.proposals(top_k=4)
        self.assertGreaterEqual(len(poses), 2)
        self.assertLessEqual(len(poses), 4)
        top = poses[0]
        self.assertLess(math.hypot(top["x"], top["y"]), .002)
        self.assertLess(angle_error(top["yaw"], math.radians(58)), math.radians(6))
        self.assertAlmostEqual(top["width"], .032, delta=.004)
        self.assertEqual(top["source"], "mask")
        self.assertTrue(all(0 < p["score"] <= 1 for p in poses))
        self.assertEqual(poses, sorted(poses, key=lambda p: -p["score"]))

    def test_projective_plane_height_and_offset(self):
        # Generate a perspective image of a rectangle with a known world pose.
        angle = math.radians(27)
        rotation = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
        P = np.array([[950., 65., 194.], [15., -700., 141.], [.4, 2.2, 1.]])
        P_inv = np.linalg.inv(P)
        center = np.array([.019, -.012])
        world = np.array([[x, y] for x, y in [(-.056, -.016), (.056, -.016),
                                              (.056, .016), (-.056, .016)]]) @ rotation.T + center
        pixels = cv2.perspectiveTransform(world[None], P)[0]
        cv2.fillPoly(self.mask, [pixels.round().astype(np.int32)], 1)
        calls = []

        def calibrate(u, v, z):
            calls.append(z)
            p = P_inv @ [u, v, 1.]
            return p[:2]/p[2]

        b = box(self.mask)
        crop = self.mask[b[1]:b[3], b[0]:b[2]].astype(bool)
        pose = propose_grasps(self.rgb, b, calibrate, crop, table_z=.765, grasp_height=.019,
                               projection_height=.037, top_k=1)[0]
        self.assertTrue(calls and all(abs(z-.802) < 1e-8 for z in calls))
        self.assertAlmostEqual(pose["z"], .784)
        self.assertLess(np.linalg.norm([pose["x"], pose["y"]]-center), .0025)
        self.assertLess(angle_error(pose["yaw"], angle+math.pi/2), math.radians(6))
        np.testing.assert_allclose(calibrate(pose["u"], pose["v"], .802), center, atol=.0025)

    def test_ring_spanning_empty_centre(self):
        cv2.circle(self.mask, (200, 150), 35, 1, -1)
        cv2.circle(self.mask, (200, 150), 26, 0, -1)
        pose = self.proposals()[0]
        self.assertLess(math.hypot(pose["x"], pose["y"]), .0025)
        self.assertAlmostEqual(pose["width"], .070, delta=.003)
        self.assertGreater(pose["support"], .75)

    def test_wide_ring_requires_room_for_open_finger(self):
        cv2.circle(self.mask, (200, 150), 60, 1, -1)
        cv2.circle(self.mask, (200, 150), 48, 0, -1)
        pose = self.proposals()[0]
        self.assertAlmostEqual(math.hypot(pose["x"], pose["y"]), .054, delta=.003)
        self.assertLess(pose["width"], .020)
        self.assertLess(angle_error(pose["yaw"], math.atan2(pose["y"], pose["x"])), .22)
        self.assertEqual(self.proposals(finger_thickness=.105), [])

    def test_concave_object_and_isolated_outlier(self):
        cv2.rectangle(self.mask, (157, 100), (179, 200), 1, -1)
        cv2.rectangle(self.mask, (161, 177), (245, 200), 1, -1)
        cv2.circle(self.mask, (237, 111), 3, 1, -1)
        pose = self.proposals()[0]
        self.assertTrue(self.mask[round(pose["v"]), round(pose["u"])])
        self.assertLess(pose["width"], .030)
        self.assertGreater(pose["support"], .7)

    def test_table_gradient_low_contrast_and_texture(self):
        cv2.rectangle(self.mask, (170, 135), (230, 165), 1, -1)
        for contrast, texture in [(6, False), (20, True), (80, False)]:
            with self.subTest(contrast=contrast, texture=texture):
                image = colour_frame(self.mask, contrast, textured=texture)
                poses = propose_grasps(image, box(self.mask), project)
                self.assertTrue(poses)
                pose = poses[0]
                self.assertLess(math.hypot(pose["x"], pose["y"]), .004)
                self.assertLess(angle_error(pose["yaw"], math.pi/2), math.radians(11))
                self.assertAlmostEqual(pose["width"], .031, delta=.006)

    def test_ignore_attached_shadow(self):
        cv2.rectangle(self.mask, (170, 135), (230, 165), 1, -1)
        self.rgb[:] = 160
        cv2.ellipse(self.rgb, (209, 156), (40, 21), 0, 0, 360, (139, 139, 139), -1)
        self.rgb[self.mask > 0] = [220, 76, 19]
        top = propose_grasps(self.rgb, [163, 128, 250, 177], project)[0]
        self.assertLess(math.hypot(top["x"], top["y"]), .003)

    def test_no_fake_grasp_on_texture_or_empty_mask(self):
        for textured in (False, True):
            image = colour_frame(self.mask, 0, textured)
            self.assertEqual(propose_grasps(image, [155, 120, 243, 176], project), [])
        self.rgb[100:200, 120:250] = 240
        self.assertEqual(propose_grasps(self.rgb, [120, 100, 250, 200], project, self.mask), [])
        self.assertEqual(propose_grasps(self.rgb, [405, 10, 455, 60], project), [])

    def test_reject_unreachable_width(self):
        cv2.circle(self.mask, (200, 150), 80, 1, -1)
        self.assertEqual(self.proposals(), [])

    def test_bad_inputs(self):
        cv2.rectangle(self.mask, (175, 120), (224, 169), 1, -1)
        bounds = box(self.mask)
        for bad_project in (lambda u,v,z: (1, 1), lambda u,v,z: (np.nan, 0)):
            with self.assertRaises(ValueError):
                propose_grasps(self.rgb, bounds, bad_project, self.mask)
        with self.assertRaises(ValueError):
            propose_grasps(self.rgb, bounds, project, self.mask[:3, :4])
        with self.assertRaises(ValueError):
            propose_grasps(self.rgb.astype(float), bounds, project)
        with self.assertRaises(ValueError):
            self.proposals(max_width=0)


if __name__ == "__main__":
    unittest.main()
