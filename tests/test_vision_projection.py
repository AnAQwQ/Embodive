import unittest

import numpy as np

from embodive.vision_projection import ProjectionError, RayLUT, pixel_to_ray, unproject_pixel_depth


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


if __name__ == "__main__":
    unittest.main()
