"""Independent local checks for a short G1 joint chunk.

The checker is deliberately downstream of :class:`G1IKAdapter`.  It accepts
only the current observation, its lease, a proposed joint chunk and a local
collision result.  It never reads an Isaac stage, USD paths, object ids or
scorer state.  A missing collision result is a HOLD, so an IK result by itself
is not execution evidence.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping, Sequence

import numpy as np

from .control_envelope import JointEnvelope
from .g1_ik_adapter import G1ExecutablePlan
from .perception_contract import SensorFrame, SkillLease


@dataclass(frozen=True, slots=True)
class PlanCheckDecision:
    status: str
    reason: str
    checks: Mapping[str, object]


class G1PlanChecker:
    """Fail-closed validation for an already generated 7-DoF plan.

    ``collision_free`` must come from a separate local checker.  Passing the
    solver's own flag as the only collision evidence defeats this boundary and
    should be reported as an audit failure by the caller.
    """

    _required_stops = frozenset({
        "target_lost", "collision", "lease_expired", "joint_limit",
        "calibration_changed",
    })

    def __init__(self, envelope: JointEnvelope, *, max_residual_m: float = 0.001,
                 require_all_stop_predicates: bool = True) -> None:
        if len(envelope.names) != 7 or max_residual_m <= 0:
            raise ValueError("G1 checker requires a seven-joint envelope")
        self.envelope = envelope
        self.max_residual_m = float(max_residual_m)
        self.require_all_stop_predicates = bool(require_all_stop_predicates)

    def check(self, *, frame: SensorFrame, lease: SkillLease,
              plan: G1ExecutablePlan, current_q: Mapping[str, float],
              now_ns: int, collision_free: bool | None) -> PlanCheckDecision:
        checks: dict[str, object] = {}

        if not frame.fresh(now_ns):
            return PlanCheckDecision("HOLD", "stale_observation", checks)
        if not lease.valid_for(frame, now_ns):
            return PlanCheckDecision("HOLD", "lease_binding_mismatch", checks)
        if plan.source_frame_digest != frame.frame_digest:
            return PlanCheckDecision("HOLD", "plan_frame_mismatch", checks)
        if plan.target_track != lease.target_track:
            return PlanCheckDecision("HOLD", "plan_target_mismatch", checks)

        names = tuple(plan.joint_names)
        if names != tuple(self.envelope.names):
            return PlanCheckDecision("HOLD", "joint_name_order_mismatch", checks)
        if not plan.joint_chunk or len(plan.joint_chunk) > 12:
            return PlanCheckDecision("HOLD", "joint_chunk_shape_invalid", checks)
        if set(current_q) != set(self.envelope.names):
            return PlanCheckDecision("HOLD", "current_joint_state_incomplete", checks)

        try:
            q_previous = tuple(float(current_q[n]) for n in names)
            if not all(math.isfinite(v) for v in q_previous):
                return PlanCheckDecision("HOLD", "current_joint_state_nonfinite", checks)
            for step_index, row in enumerate(plan.joint_chunk):
                if set(row) != set(names):
                    return PlanCheckDecision("HOLD", "joint_chunk_keys_mismatch", checks)
                q = tuple(float(row[n]) for n in names)
                if not all(math.isfinite(v) for v in q):
                    return PlanCheckDecision("HOLD", "joint_chunk_nonfinite", checks)
                for idx, (value, lo, hi, max_step) in enumerate(
                        zip(q, self.envelope.q_min, self.envelope.q_max,
                            self.envelope.max_step)):
                    if value < lo or value > hi:
                        return PlanCheckDecision("HOLD", f"joint_limit_step_{step_index}_{idx}", checks)
                    if abs(value - q_previous[idx]) > max_step + 1e-9:
                        return PlanCheckDecision("HOLD", f"joint_delta_step_{step_index}_{idx}", checks)
                q_previous = q
        except (TypeError, ValueError, KeyError, OverflowError):
            return PlanCheckDecision("HOLD", "joint_chunk_parse_failed", checks)

        xyz = tuple(float(v) for v in plan.target_xyz_base_m)
        if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
            return PlanCheckDecision("HOLD", "target_geometry_nonfinite", checks)
        if not math.isfinite(float(plan.residual_m)) or plan.residual_m > self.max_residual_m:
            return PlanCheckDecision("HOLD", "ik_residual_exceeds_limit", checks)
        if self.require_all_stop_predicates and not self._required_stops.issubset(plan.stop_predicates):
            return PlanCheckDecision("HOLD", "stop_predicates_incomplete", checks)
        if collision_free is not True:
            return PlanCheckDecision("HOLD", "independent_collision_check_missing_or_failed", checks)

        checks.update({
            "frame_bound": True,
            "lease_bound": True,
            "joint_count": len(names),
            "chunk_steps": len(plan.joint_chunk),
            "joint_limits": True,
            "joint_delta_limits": True,
            "stop_predicates": True,
            "collision_free": True,
        })
        return PlanCheckDecision("PASS", "plan_contract_validated", checks)

    def check_kinematic(self, *, frame: SensorFrame, lease: SkillLease,
                        plan: G1ExecutablePlan, current_q: Mapping[str, float],
                        now_ns: int, dt_s: float = 1.0 / 240.0) -> PlanCheckDecision:
        """Validate a short chunk without making a collision claim.

        This is the plan-only boundary. It is intentionally separate from
        :meth:`check`, which requires an independent collision result before a
        chunk may be considered executable. The returned status never implies
        geometric or contact safety.
        """
        checks: dict[str, object] = {"collision_status": "UNKNOWN"}
        if dt_s <= 0 or not math.isfinite(float(dt_s)):
            return PlanCheckDecision("HOLD", "invalid_dt", checks)
        if not frame.fresh(now_ns):
            return PlanCheckDecision("HOLD", "stale_observation", checks)
        if not lease.valid_for(frame, now_ns):
            return PlanCheckDecision("HOLD", "lease_binding_mismatch", checks)
        target = frame.target(lease.target_track)
        if target is None or target.state != "confirmed":
            return PlanCheckDecision("HOLD", "target_not_confirmed", checks)
        if target.hypothesis_digest != lease.target_hypothesis_digest:
            return PlanCheckDecision("HOLD", "target_hypothesis_mismatch", checks)
        if frame.calibration_digest != lease.calibration_digest:
            return PlanCheckDecision("HOLD", "calibration_binding_mismatch", checks)
        if plan.source_frame_digest != frame.frame_digest or plan.target_track != lease.target_track:
            return PlanCheckDecision("HOLD", "plan_identity_mismatch", checks)
        names = tuple(plan.joint_names)
        if names != tuple(self.envelope.names) or not plan.joint_chunk or len(plan.joint_chunk) > 12:
            return PlanCheckDecision("HOLD", "joint_chunk_shape_invalid", checks)
        if set(current_q) != set(names):
            return PlanCheckDecision("HOLD", "current_joint_state_incomplete", checks)
        try:
            rows = [tuple(float(current_q[n]) for n in names)]
            for row in plan.joint_chunk:
                if set(row) != set(names):
                    return PlanCheckDecision("HOLD", "joint_chunk_keys_mismatch", checks)
                rows.append(tuple(float(row[n]) for n in names))
            if not all(math.isfinite(v) for values in rows for v in values):
                return PlanCheckDecision("HOLD", "joint_chunk_nonfinite", checks)
            for values in rows:
                if any(v < lo or v > hi for v, lo, hi in zip(values, self.envelope.q_min, self.envelope.q_max)):
                    return PlanCheckDecision("HOLD", "joint_limit", checks)
            deltas = np.asarray(rows[1:], dtype=float) - np.asarray(rows[:-1], dtype=float)
            if np.any(np.abs(deltas) > np.asarray(self.envelope.max_step) + 1e-9):
                return PlanCheckDecision("HOLD", "joint_delta_limit", checks)
            velocity = deltas / float(dt_s)
            acceleration = np.diff(velocity, axis=0) / float(dt_s)
            max_velocity = float(np.max(np.abs(velocity))) if velocity.size else 0.0
            max_acceleration = float(np.max(np.abs(acceleration))) if acceleration.size else 0.0
            if max_velocity > self.envelope.max_velocity + 1e-9:
                return PlanCheckDecision("HOLD", "velocity_limit", {**checks, "max_velocity": max_velocity})
            if max_acceleration > self.envelope.max_acceleration + 1e-9:
                return PlanCheckDecision("HOLD", "acceleration_limit", {**checks, "max_acceleration": max_acceleration})
        except (TypeError, ValueError, KeyError, OverflowError):
            return PlanCheckDecision("HOLD", "joint_chunk_parse_failed", checks)
        xyz = tuple(float(v) for v in plan.target_xyz_base_m)
        if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
            return PlanCheckDecision("HOLD", "target_geometry_nonfinite", checks)
        if not math.isfinite(float(plan.residual_m)) or plan.residual_m < 0 or plan.residual_m > self.max_residual_m:
            return PlanCheckDecision("HOLD", "ik_residual_exceeds_limit", checks)
        if not self._required_stops.issubset(plan.stop_predicates):
            return PlanCheckDecision("HOLD", "stop_predicates_incomplete", checks)
        checks.update({
            "frame_bound": True, "lease_bound": True, "target_confirmed": True,
            "joint_limits": True, "joint_delta_limits": True,
            "velocity_max_rad_s": max_velocity, "acceleration_max_rad_s2": max_acceleration,
            "dt_s": float(dt_s), "stop_predicates": True,
        })
        return PlanCheckDecision("KINEMATIC_PASS", "plan_contract_validated_collision_unknown", checks)

