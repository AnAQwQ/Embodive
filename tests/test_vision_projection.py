import unittest

import numpy as np

from embodive.vision_projection import (
    ProjectionError, RayLUT, build_fisheye_ray_lut, pixel_to_ray,
    unproject_pixel_depth,
)


class VisionProjectionTests(unittest.TestCase):
    def test_fisheye_requires_verified_lut(self):
        calibration = {
            "model": "fisheye_polynomial", "width": 2, "height": 2,
            "snapshot_id": "cal-1", "depth_kind": "distance_to_camera",
        }
        with self.assertRaisesRegex(ProjectionError, "fisheye_ray_lut_required"):
            pixel_to_ray(0, 0, calibration)

    def test_fisheye_lut_digest_and_resolution_are_bound(self):
        calibration = {
            "model": "fisheye_polynomial", "width": 2, "height": 2,
            "snapshot_id": "cal-1", "depth_kind": "distance_to_camera",
        }
        rays = np.zeros((2, 2, 3), dtype=float)
        rays[..., 2] = 1.0
        good = RayLUT(rays, "cal-1")
        self.assertEqual(pixel_to_ray(1, 1, calibration, ray_lut=good), (0.0, 0.0, 1.0))
        with self.assertRaisesRegex(ProjectionError, "calibration_mismatch"):
            pixel_to_ray(1, 1, calibration, ray_lut=RayLUT(rays, "other"))

    def test_pinhole_unprojection_respects_depth_kind(self):
        calibration = {
            "model": "pinhole", "width": 4, "height": 4,
            "fx": 2.0, "fy": 2.0, "cx": 1.5, "cy": 1.5,
            "depth_kind": "distance_to_image_plane",
        }
        point = unproject_pixel_depth(1.5, 1.5, 0.5, calibration)
        self.assertAlmostEqual(point[0], 0.0)
        self.assertAlmostEqual(point[1], 0.0)
        self.assertAlmostEqual(point[2], 0.5)

    def test_official_fisheye_polynomial_builds_optical_forward_rays(self):
        calibration = {
            "model": "fisheye_polynomial", "width": 5, "height": 5,
            "snapshot_id": "cal-fisheye", "depth_kind": "distance_to_image_plane",
            "fisheye_nominal_width": 5.0, "fisheye_nominal_height": 5.0,
            "fisheye_optical_centre": [2.0, 2.0], "fisheye_max_fov": 200.0,
            "fisheye_polynomial": [0.0, 0.1, 0.0, 0.0, 0.0, 0.0],
        }
        lut = build_fisheye_ray_lut(calibration)
        self.assertEqual(lut.shape, (5, 5))
        self.assertEqual(lut.calibration_digest, "cal-fisheye")
        centre = pixel_to_ray(2, 2, calibration, ray_lut=lut)
        self.assertAlmostEqual(centre[0], 0.0, places=6)
        self.assertAlmostEqual(centre[1], 0.0, places=6)
        self.assertGreater(centre[2], 0.99)
        edge = pixel_to_ray(4, 2, calibration, ray_lut=lut)
        self.assertGreater(edge[0], 0.0)
        self.assertGreater(edge[2], 0.98)

    def test_fisheye_lut_rejects_incomplete_official_parameters(self):
        calibration = {
            "model": "fisheye_polynomial", "width": 2, "height": 2,
            "snapshot_id": "cal-fisheye", "fisheye_max_fov": 200.0,
            "fisheye_nominal_width": 2.0, "fisheye_nominal_height": 2.0,
            "fisheye_optical_centre": [1.0, 1.0],
            "fisheye_polynomial": [0.0, 0.1],
        }
        with self.assertRaisesRegex(ProjectionError, "incomplete"):
            build_fisheye_ray_lut(calibration)

    def test_fisheye_valid_mask_holds_outside_registered_fov(self):
        calibration = {
            "model": "fisheye_polynomial", "width": 5, "height": 5,
            "snapshot_id": "cal-fisheye", "depth_kind": "distance_to_camera",
            "fisheye_nominal_width": 5.0, "fisheye_nominal_height": 5.0,
            "fisheye_optical_centre": [2.0, 2.0], "fisheye_max_fov": 20.0,
            "fisheye_polynomial": [0.0, 0.1, 0.0, 0.0, 0.0, 0.0],
        }
        lut = build_fisheye_ray_lut(calibration)
        with self.assertRaisesRegex(ProjectionError, "valid mask"):
            pixel_to_ray(4, 2, calibration, ray_lut=lut)


if __name__ == "__main__":
    unittest.main()
