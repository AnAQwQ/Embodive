import unittest

import numpy as np

from embodive.isaac_rgbd_adapter import sensor_frame_from_render_bundle
from embodive.perception_contract import TrackObservation


def _track():
    return TrackObservation("trk_local", "confirmed", (0, 0, 1, 1),
                            (0.1, 0.2, 0.3), (1.0, 0.0, 0.0, 1.0),
                            0.9, 0.0, 1, 0.8, 0.7, "hyp")


class IsaacRgbdAdapterTests(unittest.TestCase):
    def test_same_render_bundle_is_bound_into_one_frame(self):
        bundle = {"images": {"head": np.zeros((2, 2, 3), dtype=np.uint8)},
                  "depth": {"head": np.ones((2, 2), dtype=np.float32)},
                  "calibration": {"head": {"fx": 1}}}
        frame = sensor_frame_from_render_bundle(
            bundle, epoch="e", seq=1, capture_time_ns=10, arrival_time_ns=11,
            stream_id="head", sync_group_id="sync-1", calibration_digest="c",
            tracks=[_track()], fresh_until_ns=30)
        self.assertEqual(frame.units, "SI")
        self.assertIsNotNone(frame.target("trk_local"))
        self.assertEqual(set(frame.modality_digests), {"rgb", "depth", "calibration"})

    def test_missing_camera_or_calibration_is_rejected(self):
        with self.assertRaises(ValueError):
            sensor_frame_from_render_bundle(
                {"images": {}, "depth": {}, "calibration": {}},
                epoch="e", seq=1, capture_time_ns=10, arrival_time_ns=11,
                stream_id="h", sync_group_id="s", calibration_digest="c",
                tracks=[], fresh_until_ns=30)

    def test_camera_keys_and_depth_validity_are_hard_gates(self):
        with self.assertRaisesRegex(ValueError, "camera keys"):
            sensor_frame_from_render_bundle(
                {"images": {"head": np.zeros((2, 2, 3), np.uint8)},
                 "depth": {"wrist": np.ones((2, 2), np.float32)},
                 "calibration": {"head": {"fx": 1}}},
                epoch="e", seq=1, capture_time_ns=10, arrival_time_ns=11,
                stream_id="h", sync_group_id="s", calibration_digest="c",
                tracks=[], fresh_until_ns=30)
        with self.assertRaisesRegex(ValueError, "finite"):
            sensor_frame_from_render_bundle(
                {"images": {"head": np.zeros((2, 2, 3), np.uint8)},
                 "depth": {"head": np.full((2, 2), np.inf, np.float32)},
                 "calibration": {"head": {"fx": 1}}},
                epoch="e", seq=1, capture_time_ns=10, arrival_time_ns=11,
                stream_id="h", sync_group_id="s", calibration_digest="c",
                tracks=[], fresh_until_ns=30)
