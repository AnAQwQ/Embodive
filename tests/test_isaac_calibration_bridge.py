import unittest

import numpy as np

from embodive.isaac_calibration_bridge import (
    IsaacCalibrationError,
    build_local_render_calibration,
)


class IsaacCalibrationBridgeTests(unittest.TestCase):
    def setUp(self):
        self.rgb = np.full((4, 6, 4), 128, dtype=np.uint8)
        self.depth = np.ones((4, 6), dtype=np.float32)
        self.params = {
            "renderProductResolution": [6, 4],
            "cameraViewTransform": np.eye(4).reshape(-1),
            "cameraProjection": np.eye(4).reshape(-1),
            "cameraModel": "fisheyePolynomial",
            "cameraFisheyeNominalWidth": 1936,
            "cameraFisheyeNominalHeight": 1216,
            "cameraFisheyeOpticalCentre": [970.94, 600.37],
            "cameraFisheyeMaxFOV": 200.0,
            "cameraFisheyePolynomial": [0.0, 0.00245, 0.0, 0.0, 0.0, 0.0],
            "cameraFisheyeLensP": [-0.00037, -0.00074],
            "cameraFisheyeLensS": [-0.00058, -0.00022, 0.00019, -0.00020],
            "metersPerSceneUnit": 1.0,
        }
        self.meta = {
            "lens_model": "pinhole",
            "projection": "perspective",
            "camera_projection_type": "fisheyePolynomial",
        }

    def test_explicit_fisheye_pairing_is_preserved(self):
        record = build_local_render_calibration(
            camera_path="/G1/head_link2/Top_Camera", base_path="/G1/base_link",
            camera_prim_metadata=self.meta, params=self.params,
            camera_world=np.eye(4), base_world=np.eye(4), rgb=self.rgb,
            depth=self.depth, snapshot_id="snap:1",
            depth_annotator="distance_to_image_plane")
        self.assertTrue(record["available"])
        self.assertEqual(record["model"], "fisheye_polynomial")
        self.assertEqual(record["projection_model"], "fisheyePolynomial")
        self.assertEqual(record["depth_finite_fraction"], 1.0)
        self.assertEqual(record["depth_scale_m"], 1.0)
        self.assertEqual(record["meters_per_scene_unit"], 1.0)
        self.assertEqual(record["depth_encoding"], "float32_meters")
        self.assertEqual(record["depth_unit_source"], "isaac_replicator_distance_annotator_meters")
        self.assertEqual(record["depth_annotator"], "distance_to_image_plane")
        self.assertEqual(record["depth_dtype"], "float32")

    def test_unknown_pairing_holds(self):
        params = dict(self.params, cameraModel="mystery")
        with self.assertRaisesRegex(IsaacCalibrationError, "unsupported camera model pairing"):
            build_local_render_calibration(
                camera_path="cam", base_path="base", camera_prim_metadata=self.meta,
                params=params, camera_world=np.eye(4), base_world=np.eye(4),
                rgb=self.rgb, depth=self.depth, snapshot_id="snap:1")

    def test_pose_mismatch_holds_before_record(self):
        with self.assertRaisesRegex(IsaacCalibrationError, "pose differs"):
            build_local_render_calibration(
                camera_path="cam", base_path="base", camera_prim_metadata=self.meta,
                params=self.params, camera_world=np.diag([1, 1, 1, 1.1]),
                base_world=np.eye(4), rgb=self.rgb, depth=self.depth, snapshot_id="snap:1")

    def test_invalid_depth_holds(self):
        with self.assertRaisesRegex(IsaacCalibrationError, "too few finite"):
            build_local_render_calibration(
                camera_path="cam", base_path="base", camera_prim_metadata=self.meta,
                params=self.params, camera_world=np.eye(4), base_world=np.eye(4),
                rgb=self.rgb, depth=np.full((4, 6), np.inf), snapshot_id="snap:1")

    def test_zero_depth_is_infinity_and_holds(self):
        with self.assertRaisesRegex(IsaacCalibrationError, "too few finite"):
            build_local_render_calibration(
                camera_path="cam", base_path="base", camera_prim_metadata=self.meta,
                params=self.params, camera_world=np.eye(4), base_world=np.eye(4),
                rgb=self.rgb, depth=np.zeros((4, 6), dtype=np.float32), snapshot_id="snap:1")

    def test_metric_annotator_does_not_double_apply_scene_scale(self):
        params = dict(self.params, metersPerSceneUnit=2.0)
        record = build_local_render_calibration(
            camera_path="cam", base_path="base", camera_prim_metadata=self.meta,
            params=params, camera_world=np.eye(4), base_world=np.eye(4),
            rgb=self.rgb, depth=self.depth, snapshot_id="snap:scale",
            depth_annotator="distance_to_image_plane")
        self.assertEqual(record["depth_scale_m"], 1.0)
        self.assertEqual(record["meters_per_scene_unit"], 2.0)
        self.assertEqual(record["depth_encoding"], "float32_meters")


if __name__ == "__main__":
    unittest.main()
