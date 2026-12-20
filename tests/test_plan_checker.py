import unittest

from embodive.control_envelope import JointEnvelope
from embodive.g1_ik_adapter import G1ExecutablePlan
from embodive.perception_contract import SensorFrame, SkillLease, TrackObservation
from embodive.plan_checker import G1PlanChecker


NAMES = tuple(f"j{i}" for i in range(7))
ENV = JointEnvelope(NAMES, (-2.0,) * 7, (2.0,) * 7, (0.4,) * 7,
                    max_velocity=1.0, max_acceleration=20.0)


def bundle(step=0.001):
    track = TrackObservation("trk:local", "confirmed", (1, 1, 10, 10),
                             (0.1, 0.0, 0.5), (0.0,) * 6, 0.9, 0.0, 0,
                             0.9, 0.8, "hyp:1", pixel_area=100)
    frame = SensorFrame("e1", 1, 0, 1, "frame:1", "cal:1", "cam", "sync",
                        "base", "SI", {"rgb": "rgb:1"}, (track,), 1.0, 100)
    lease = SkillLease("lease:1", "pick", track.track_id, track.hypothesis_digest,
                       frame.epoch, frame.frame_digest, frame.calibration_digest,
                       100, 0.7, issued_seq=1)
    chunk = tuple({name: (step if name == NAMES[0] else 0.0) for name in NAMES}
                  for _ in range(12))
    plan = G1ExecutablePlan("plan:1", frame.frame_digest, track.track_id, "right",
                            (0.1, 0.0, 0.5), NAMES, chunk, 0.0002,
                            ("target_lost", "collision", "lease_expired",
                             "joint_limit", "calibration_changed"))
    return frame, lease, plan


class PlanCheckerTests(unittest.TestCase):
    def test_plan_only_reports_kinematic_pass_with_unknown_collision(self):
        frame, lease, plan = bundle(step=0.0001)
        decision = G1PlanChecker(ENV).check_kinematic(
            frame=frame, lease=lease, plan=plan,
            current_q={name: 0.0 for name in NAMES}, now_ns=10)
        self.assertEqual(decision.status, "KINEMATIC_PASS")
        self.assertEqual(decision.checks["collision_status"], "UNKNOWN")

    def test_plan_only_rejects_velocity_spike(self):
        frame, lease, plan = bundle(step=0.1)
        decision = G1PlanChecker(ENV).check_kinematic(
            frame=frame, lease=lease, plan=plan,
            current_q={name: 0.0 for name in NAMES}, now_ns=10)
        self.assertEqual((decision.status, decision.reason), ("HOLD", "velocity_limit"))


if __name__ == "__main__":
    unittest.main()
