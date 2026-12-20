import unittest

from embodive.backend_mailbox import ProviderProposal
from embodive.lease_authority import LeaseAuthority, ObservationAuthority
from embodive.perception_contract import SensorFrame, TrackObservation


def make_frame(*, area=25.0, confidence=0.8, hypothesis="hyp:1"):
    track = TrackObservation("track:local", "confirmed", (1, 1, 5, 5),
                             (0.1, 0.2, 0.3), (0,) * 6, 0.8, 0.0, 0,
                             confidence, 0.2, hypothesis, area)
    return SensorFrame("epoch:1", 0, 100, 101, "frame:1", "cal:1",
                       "cam", "sync", "camera_optical", "SI", {"rgb": "r"},
                       (track,), 1.0, 200)


class LeaseAuthorityTests(unittest.TestCase):
    def test_observation_gate_blocks_provider_request(self):
        frame = make_frame(area=14.0, confidence=0.8)
        decision = ObservationAuthority().check(frame, target_track="track:local",
                                                now_ns=110)
        self.assertEqual((decision.status, decision.reason),
                         ("HOLD", "target_component_too_small"))

    def test_observation_gate_allows_nominal_request(self):
        frame = make_frame()
        decision = ObservationAuthority().check(frame, target_track="track:local",
                                                now_ns=110)
        self.assertEqual(decision.status, "PERMITTED")

    def test_weak_candidate_is_rejected_before_lease(self):
        frame = make_frame(area=14.0, confidence=0.8)
        proposal = ProviderProposal("pick", "track:local", "hyp:1", confidence=0.9)
        decision = LeaseAuthority().issue(frame, proposal, now_ns=110,
                                          requested_ttl_ns=100)
        self.assertEqual((decision.status, decision.reason),
                         ("HOLD", "target_component_too_small"))
        self.assertIsNone(decision.lease)

    def test_mismatch_and_stale_are_holds(self):
        frame = make_frame()
        proposal = ProviderProposal("pick", "track:local", "hyp:wrong", confidence=0.9)
        authority = LeaseAuthority()
        self.assertEqual(authority.issue(frame, proposal, now_ns=201,
                                         requested_ttl_ns=100).reason,
                         "stale_observation")
        self.assertEqual(authority.issue(frame, proposal, now_ns=110,
                                         requested_ttl_ns=100).reason,
                         "hypothesis_mismatch")

    def test_nominal_proposal_gets_short_lease(self):
        frame = make_frame()
        proposal = ProviderProposal("pick", "track:local", "hyp:1", confidence=0.9)
        decision = LeaseAuthority().issue(frame, proposal, now_ns=110,
                                          requested_ttl_ns=100)
        self.assertEqual(decision.status, "PERMITTED")
        self.assertEqual(decision.lease.expires_at_ns, 210)


if __name__ == "__main__":
    unittest.main()
