import math
import unittest

from embodive.control_envelope import JointEnvelope
from embodive.g1_ik_adapter import (
    CalibrationRecord, CalibrationRegistry, G1IKAdapter, G1IKResult,
    JointStateCalibration,
    PickSkillContext,
)
from embodive.perception_contract import SensorFrame, SkillLease, TrackObservation
from embodive.target_gate import TargetQualityGate


NAMES = tuple(f"arm_joint{i}" for i in range(1, 8))
ENV = JointEnvelope(NAMES, (-2,) * 7, (2,) * 7, (0.4,) * 7, 1.0, 2.0)


class Solver:
    def solve(self, *, arm, target_xyz_base_m, yaw_rad, tilt_rad, gripper_width_m, current_q):
        x, y, z = target_xyz_base_m
        return G1IKResult(NAMES, tuple(0.1 * (i + 1) + x + y + z for i in range(7)), 0.0002, True)


class FixedResultSolver:
    def __init__(self, target_q, residual=0.0002):
        self.target_q = tuple(target_q)
        self.residual = residual

    def solve(self, **_kwargs):
        return G1IKResult(NAMES, self.target_q, self.residual, True)


def frame(x=0.1, digest="cal:1"):
    track = TrackObservation("track:red-0", "confirmed", (1, 1, 2, 2), (x, 0.2, 0.3),
                             (0,) * 6, 1.0, 0.0, 0, 0.9, 0.8, "hyp:1")
    return SensorFrame("epoch:1", 0, 100, 101, "frame:1", digest, "cam", "sync",
                       "camera_optical", "SI", {"rgb": "r", "depth": "d"}, (track,), 1.0, 200)


def lease(f):
    return SkillLease("lease:1", "pick", "track:red-0", "hyp:1", f.epoch,
                      f.frame_digest, f.calibration_digest, 180, 0.8, 0)


class G1IKAdapterTests(unittest.TestCase):
    def setUp(self):
        self.registry = CalibrationRegistry([CalibrationRecord(
            "cal:1", ((1, 0, 0, 0.1), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1)), "measured-local")])
        self.adapter = G1IKAdapter(self.registry, Solver(), ENV)
        self.context = PickSkillContext("left", 0.2, 0.1, 0.03, {n: 0.0 for n in NAMES})

    def test_calibrated_plan_changes_with_target_perturbation(self):
        a = self.adapter.plan(frame(0.1), lease(frame(0.1)), self.context, 110)
        b = self.adapter.plan(frame(0.14), lease(frame(0.14)), self.context, 110)
        self.assertEqual(a.status, b.status, "both nominal and perturbed targets should be solvable")
        self.assertNotEqual(a.plan.joint_chunk, b.plan.joint_chunk)
        self.assertEqual(len(a.plan.joint_chunk), 12)

    def test_missing_calibration_holds_before_solver(self):
        f = frame(digest="cal:missing")
        d = self.adapter.plan(f, lease(f), self.context, 110)
        self.assertEqual((d.status, d.reason), ("HOLD", "calibration_unavailable"))

    def test_stale_frame_holds(self):
        f = frame()
        d = self.adapter.plan(f, lease(f), self.context, 201)
        self.assertEqual(d.status, "HOLD")

    def test_dynamic_calibration_is_bound_to_complete_current_state(self):
        calls = []
        registry = CalibrationRegistry()
        registry.register_dynamic(JointStateCalibration(
            "cal:dyn", NAMES,
            lambda q: (calls.append(dict(q)) or
                       ((1, 0, 0, q[NAMES[0]]), (0, 1, 0, 0),
                        (0, 0, 1, 0), (0, 0, 0, 1))),
            source="local-robot-kinematics"))
        f = frame(digest="cal:dyn")
        ctx = PickSkillContext("left", 0.2, 0.1, 0.03, {n: 0.0 for n in NAMES})
        adapter = G1IKAdapter(registry, Solver(), ENV)
        decision = adapter.plan(f, lease(f), ctx, 110)
        self.assertEqual(decision.status, "EXECUTE")
        self.assertEqual(len(calls), 1)
        incomplete = PickSkillContext("left", 0.2, 0.1, 0.03, {NAMES[0]: 0.0})
        held = adapter.plan(f, lease(f), incomplete, 110)
        self.assertEqual(held.reason, "current_joint_state_incomplete")

    def test_target_quality_gate_holds_small_candidate_before_solver(self):
        f = frame()
        adapter = G1IKAdapter(self.registry, Solver(), ENV,
                              target_gate=TargetQualityGate())
        d = adapter.plan(f, lease(f), self.context, 110)
        self.assertEqual((d.status, d.reason), ("HOLD", "target_component_too_small"))

    def test_nonfinite_solver_target_is_rejected_before_clamping(self):
        for value in (math.nan, math.inf, -math.inf):
            adapter = G1IKAdapter(
                self.registry, FixedResultSolver((value,) * 7), ENV)
            decision = adapter.plan(frame(), lease(frame()), self.context, 110)
            self.assertEqual(
                (decision.status, decision.reason),
                ("HOLD", "ik_safety_check_failed"),
                msg=f"solver target {value!r} must not be clamped into a plan",
            )

    def test_out_of_range_solver_target_is_rejected_before_clamping(self):
        for index, value in ((0, ENV.q_min[0] - 1e-6), (6, ENV.q_max[6] + 1e-6)):
            raw = [0.0] * 7
            raw[index] = value
            adapter = G1IKAdapter(self.registry, FixedResultSolver(raw), ENV)
            decision = adapter.plan(frame(), lease(frame()), self.context, 110)
            self.assertEqual(
                (decision.status, decision.reason),
                ("HOLD", "ik_safety_check_failed"),
            )

    def test_negative_solver_residual_is_rejected(self):
        adapter = G1IKAdapter(
            self.registry, FixedResultSolver((0.1,) * 7, residual=-1e-9), ENV)
        decision = adapter.plan(frame(), lease(frame()), self.context, 110)
        self.assertEqual(
            (decision.status, decision.reason),
            ("HOLD", "ik_safety_check_failed"),
        )


if __name__ == "__main__":
    unittest.main()
