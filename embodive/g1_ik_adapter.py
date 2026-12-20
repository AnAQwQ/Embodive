"""Local semantic-lease to executable G1 plan boundary.

The provider selects a skill and anonymous track only. This adapter adds local
task context, resolves a calibration digest, transforms camera coordinates into
the G1 base frame, calls an injected seven-DoF IK solver, and applies the local
joint envelope. Missing calibration, stale identity, solver failure or an
unsafe joint result returns HOLD.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable, Mapping, Protocol, Sequence

from .control_envelope import JointEnvelope
from .perception_contract import SensorFrame, SkillLease
from .target_gate import TargetQualityGate


class G1IKError(ValueError):
    """Raised by a local kinematics backend when a target is infeasible."""


@dataclass(frozen=True, slots=True)
class CalibrationRecord:
    digest: str
    camera_to_base: tuple[tuple[float, float, float, float], ...]
    source: str

    def __post_init__(self) -> None:
        if not self.digest or len(self.camera_to_base) != 4 or any(len(r) != 4 for r in self.camera_to_base):
            raise G1IKError("invalid local calibration")
        if any(not math.isfinite(float(v)) for row in self.camera_to_base for v in row):
            raise G1IKError("non-finite local calibration")
        if not self.source or any(token in self.source.lower() for token in ("usd", "sim_pose", "truth")):
            raise G1IKError("calibration source must be a local measured/configured record")


class CalibrationRegistry:
    def __init__(self, records: Sequence[CalibrationRecord] = ()) -> None:
        self._records = {record.digest: record for record in records}
        self._dynamic: dict[str, JointStateCalibration] = {}

    def register(self, record: CalibrationRecord) -> None:
        self._records[record.digest] = record

    def register_dynamic(self, record: "JointStateCalibration") -> None:
        self._dynamic[record.digest] = record

    def resolve(self, digest: str, current_q: Mapping[str, float] | None = None) -> CalibrationRecord | None:
        dynamic = self._dynamic.get(digest)
        if dynamic is not None:
            if current_q is None:
                return None
            return dynamic.resolve(current_q)
        return self._records.get(digest)


class JointStateCalibration:
    """Local, state-bound camera-to-base calibration resolver.

    The callback is owned by the robot-side runtime. It may use measured
    kinematics or a local robot model, but it never crosses the provider
    boundary. Requiring the complete joint map here prevents a static camera
    pose from silently being reused after the arm moves.
    """

    def __init__(self, digest: str, joint_names: Sequence[str],
                 resolve_matrix: Callable[[Mapping[str, float]], tuple[tuple[float, float, float, float], ...]],
                 *, source: str) -> None:
        if not digest or not joint_names or len(set(joint_names)) != len(joint_names):
            raise G1IKError("invalid dynamic calibration identity")
        if not source or any(token in source.lower() for token in ("usd", "sim_pose", "truth")):
            raise G1IKError("dynamic calibration source must be local")
        self.digest = digest
        self.joint_names = tuple(joint_names)
        self.resolve_matrix = resolve_matrix
        self.source = source

    def resolve(self, current_q: Mapping[str, float]) -> CalibrationRecord | None:
        if set(current_q) != set(self.joint_names) or any(not math.isfinite(float(v)) for v in current_q.values()):
            return None
        try:
            matrix = self.resolve_matrix(current_q)
            return CalibrationRecord(self.digest, matrix, self.source)
        except (ArithmeticError, KeyError, TypeError, ValueError, G1IKError):
            return None


@dataclass(frozen=True, slots=True)
class PickSkillContext:
    arm: str
    approach_yaw_rad: float
    approach_tilt_rad: float
    gripper_width_m: float
    current_q: Mapping[str, float]

    def __post_init__(self) -> None:
        if self.arm not in {"left", "right"}:
            raise G1IKError("unknown G1 arm")
        if not all(math.isfinite(float(v)) for v in
                   (self.approach_yaw_rad, self.approach_tilt_rad, self.gripper_width_m)):
            raise G1IKError("non-finite skill context")
        if self.gripper_width_m < 0:
            raise G1IKError("negative gripper width")


@dataclass(frozen=True, slots=True)
class G1IKResult:
    joint_names: tuple[str, ...]
    target_q: tuple[float, ...]
    residual_m: float
    collision_free: bool


class SevenDofSolver(Protocol):
    def solve(self, *, arm: str, target_xyz_base_m: tuple[float, float, float],
              yaw_rad: float, tilt_rad: float, gripper_width_m: float,
              current_q: Mapping[str, float]) -> G1IKResult: ...


@dataclass(frozen=True, slots=True)
class G1ExecutablePlan:
    plan_id: str
    source_frame_digest: str
    target_track: str
    arm: str
    target_xyz_base_m: tuple[float, float, float]
    joint_names: tuple[str, ...]
    joint_chunk: tuple[Mapping[str, float], ...]
    residual_m: float
    stop_predicates: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class G1PlanDecision:
    status: str
    reason: str
    plan: G1ExecutablePlan | None = None


def _transform_point(matrix: tuple[tuple[float, float, float, float], ...], point: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, z = point
    out = tuple(sum(float(matrix[i][j]) * (x, y, z, 1.0)[j] for j in range(4)) for i in range(4))
    if abs(out[3]) < 1e-9:
        raise G1IKError("invalid homogeneous calibration")
    return tuple(float(out[i] / out[3]) for i in range(3))


class G1IKAdapter:
    def __init__(self, registry: CalibrationRegistry, solver: SevenDofSolver,
                 envelope: JointEnvelope, *, chunk_steps: int = 12,
                 max_residual_m: float = 0.001,
                 target_gate: TargetQualityGate | None = None) -> None:
        if chunk_steps < 1 or chunk_steps > 12 or max_residual_m <= 0:
            raise G1IKError("invalid IK adapter limits")
        if len(envelope.names) != 7:
            raise G1IKError("G1 arm envelope must contain seven joints")
        self.registry, self.solver, self.envelope = registry, solver, envelope
        self.target_gate = target_gate
        self.chunk_steps, self.max_residual_m = chunk_steps, max_residual_m

    def plan(self, frame: SensorFrame, lease: SkillLease, context: PickSkillContext,
             now_ns: int) -> G1PlanDecision:
        if not frame.fresh(now_ns):
            return G1PlanDecision("HOLD", "stale_observation")
        if not lease.valid_for(frame, now_ns):
            return G1PlanDecision("HOLD", "lease_binding_mismatch")
        target = frame.target(lease.target_track)
        if target is None or target.relative_xyz_m is None or target.state != "confirmed":
            return G1PlanDecision("HOLD", "target_uncertain")
        if self.target_gate is not None:
            gate = self.target_gate.evaluate(target)
            if not gate.allowed:
                return G1PlanDecision("HOLD", gate.reason)
        if len(context.current_q) != 7 or set(context.current_q) != set(self.envelope.names):
            return G1PlanDecision("HOLD", "current_joint_state_incomplete")
        calibration = self.registry.resolve(frame.calibration_digest, context.current_q)
        if calibration is None:
            return G1PlanDecision("HOLD", "calibration_unavailable")
        try:
            target_base = _transform_point(calibration.camera_to_base, target.relative_xyz_m)
            result = self.solver.solve(
                arm=context.arm, target_xyz_base_m=target_base,
                yaw_rad=context.approach_yaw_rad, tilt_rad=context.approach_tilt_rad,
                gripper_width_m=context.gripper_width_m, current_q=context.current_q)
            # Validate the raw solver result before any envelope operation.
            # ``bounded_targets`` is a safety clamp for already-valid values,
            # not a substitute for rejecting NaN/Inf or an out-of-range IK
            # solution.  In particular, Python's min/max can turn NaN into a
            # joint limit, which would silently convert a failed solve into an
            # executable plan.
            raw_target_q = tuple(float(value) for value in result.target_q)
            raw_in_limits = all(
                lo <= value <= hi
                for value, lo, hi in zip(
                    raw_target_q, self.envelope.q_min, self.envelope.q_max)
            )
            if (tuple(result.joint_names) != tuple(self.envelope.names)
                    or len(raw_target_q) != 7
                    or not all(math.isfinite(value) for value in raw_target_q)
                    or not raw_in_limits
                    or not result.collision_free
                    or not math.isfinite(result.residual_m)
                    or result.residual_m < 0
                    or result.residual_m > self.max_residual_m):
                return G1PlanDecision("HOLD", "ik_safety_check_failed")
            target_q = self.envelope.bounded_targets(dict(zip(result.joint_names, raw_target_q)))
            chunk = self.envelope.interpolate(context.current_q, dict(zip(result.joint_names, target_q)), self.chunk_steps)
        except (KeyError, ValueError, TypeError, G1IKError, ArithmeticError):
            return G1PlanDecision("HOLD", "ik_infeasible")
        plan = G1ExecutablePlan(
            plan_id=f"g1-plan:{frame.epoch}:{frame.seq}", source_frame_digest=frame.frame_digest,
            target_track=lease.target_track, arm=context.arm, target_xyz_base_m=target_base,
            joint_names=tuple(result.joint_names), joint_chunk=chunk,
            residual_m=float(result.residual_m),
            stop_predicates=("target_lost", "collision", "lease_expired", "joint_limit", "calibration_changed"),
        )
        return G1PlanDecision("EXECUTE", "fresh_calibrated_ik", plan)
