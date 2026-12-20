import unittest

from embodive.perception_contract import TrackObservation
from embodive.target_gate import TargetQualityGate


def track(*, area=25.0, confidence=0.8, visibility=0.8, occlusion=0.0,
          pixel_area=None):
    return TrackObservation(
        "track:local-0", "confirmed", (1.0, 1.0, area, 1.0),
        (0.1, 0.2, 0.3), (0.0,) * 6, visibility, occlusion, 0,
        confidence, 0.2, "hyp:local", pixel_area)


class TargetGateTests(unittest.TestCase):
    def setUp(self):
        self.gate = TargetQualityGate()

    def test_nominal_candidate_is_allowed(self):
        self.assertEqual(self.gate.evaluate(track()).reason, "target_quality_ok")

    def test_small_gripper_like_patch_is_held(self):
        decision = self.gate.evaluate(track(area=28.0, confidence=0.8,
                                           pixel_area=14.0))
        self.assertFalse(decision.allowed)
        self.assertEqual(decision.reason, "target_component_too_small")

    def test_missing_geometry_is_held(self):
        t = track()
        t = TrackObservation(t.track_id, t.state, t.bbox_xywh, None,
                             t.covariance, t.visibility, t.occlusion,
                             t.last_seen_seq, t.confidence,
                             t.association_margin, t.hypothesis_digest)
        self.assertEqual(self.gate.evaluate(t).reason, "target_geometry_missing")


if __name__ == "__main__":
    unittest.main()
