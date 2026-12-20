import unittest

from embodive.local_replan import LocalReplanner
from embodive.perception_contract import SensorFrame, SkillLease, TrackObservation
from embodive.target_gate import TargetQualityGate


class LocalReplanGateTests(unittest.TestCase):
    def test_target_gate_holds_before_geometric_chunk(self):
        track = TrackObservation("track:x", "confirmed", (1, 1, 7, 4),
                                 (0.1, 0.2, 0.3), (0,) * 6, 1, 0, 0,
                                 0.62, 0.2, "hyp:x")
        frame = SensorFrame("e", 0, 100, 101, "f", "c", "s", "g",
                            "camera_optical", "SI", {"rgb": "r"},
                            (track,), 1, 200)
        lease = SkillLease("l", "pick", track.track_id, track.hypothesis_digest,
                           "e", "f", "c", 180, 0.55, 0)
        decision = LocalReplanner((0, 0, 0.1), target_gate=TargetQualityGate()).replan(
            frame, lease, 110)
        self.assertEqual((decision.status, decision.reason),
                         ("HOLD", "target_confidence_low"))


if __name__ == "__main__":
    unittest.main()
