import unittest

from embodive.perception_contract import (
    LocalPlan, SensorFrame, SkillLease, TrackObservation, provider_view,
)


def track(digest="h1", state="confirmed", confidence=0.9):
    return TrackObservation("trk_a", state, (1, 2, 3, 4), (0.1, 0.2, 0.3),
                            (1.0, 0.0, 0.0, 1.0), 0.95, 0.0, 7,
                            confidence, 0.8, digest)


def frame(**kwargs):
    base = dict(epoch="e1", seq=7, capture_time_ns=100, arrival_time_ns=110,
                frame_digest="f7", calibration_digest="c1", stream_id="head_rgbd",
                sync_group_id="s7", coordinate_frame="cam", units="SI",
                modality_digests={"rgb": "r7", "depth": "d7"}, tracks=(track(),),
                quality=0.95, fresh_until_ns=200)
    base.update(kwargs)
    return SensorFrame(**base)


class PerceptionContractTests(unittest.TestCase):
    def test_arrival_and_freshness_are_explicit(self):
        with self.assertRaises(ValueError):
            frame(arrival_time_ns=99)
        self.assertTrue(frame().fresh(200))
        self.assertFalse(frame().fresh(201))

    def test_provider_view_redacts_truth_and_keeps_opaque_identity(self):
        data = provider_view("pick red cup", frame()).as_dict()
        self.assertEqual(data["tracks"][0]["track_id"], "trk_a")
        self.assertNotIn("sim_pos", repr(data))
        self.assertNotIn("contact", repr(data))

    def test_lease_invalidates_on_frame_calibration_epoch_or_identity_change(self):
        lease = SkillLease("l1", "pick", "trk_a", "h1", "e1", "f7", "c1", 300, 0.7)
        self.assertTrue(lease.valid_for(frame(), 200))
        self.assertTrue(lease.valid_for(frame(frame_digest="f8", seq=8), 200))
        self.assertFalse(lease.valid_for(frame(calibration_digest="c2"), 200))
        self.assertFalse(lease.valid_for(frame(epoch="e2"), 200))
        self.assertFalse(lease.valid_for(frame(tracks=(track("h2"),)), 200))
        self.assertFalse(lease.valid_for(frame(tracks=(track(state="lost"),)), 200))

    def test_plan_requires_short_horizon_limits_and_stop(self):
        plan = LocalPlan("p", "l1", "e1", "f7", "trk_a", ({"q": 0.0},) * 12,
                         0.5, 1.2, ("target_lost", "collision"))
        self.assertEqual(len(plan.steps), 12)
        with self.assertRaises(ValueError):
            LocalPlan("p", "l1", "e1", "f7", "trk_a", ({"q": 0.0},) * 13,
                      0.5, 1.2, ("stop",))
