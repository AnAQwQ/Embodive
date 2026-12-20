"""Small local geometric replanner used after a cloud skill lease is issued."""
from __future__ import annotations
from dataclasses import dataclass
from typing import Tuple
from .perception_contract import SensorFrame, SkillLease, LocalPlan
from .target_gate import TargetQualityGate

@dataclass(frozen=True)
class ReplanDecision:
    status: str
    reason: str
    plan: LocalPlan | None

class LocalReplanner:
    def __init__(self, nominal_xyz_m: Tuple[float, float, float], horizon: int = 12,
                 max_delta_m: float = 0.04, min_confidence: float = 0.55,
                 target_gate: TargetQualityGate | None = None):
        self.nominal_xyz_m = nominal_xyz_m
        self.horizon = horizon
        self.max_delta_m = max_delta_m
        self.min_confidence = min_confidence
        self.target_gate = target_gate

    def replan(self, frame: SensorFrame, lease: SkillLease, now_ns: int) -> ReplanDecision:
        if not frame.fresh(now_ns):
            return ReplanDecision("HOLD", "stale_observation", None)
        if not lease.valid_for(frame, now_ns):
            return ReplanDecision("HOLD", "lease_binding_mismatch", None)
        target = frame.target(lease.target_track)
        if target is None or target.relative_xyz_m is None or target.confidence < self.min_confidence:
            return ReplanDecision("HOLD", "target_uncertain", None)
        if self.target_gate is not None:
            gate = self.target_gate.evaluate(target)
            if not gate.allowed:
                return ReplanDecision("HOLD", gate.reason, None)
        delta = tuple(max(-self.max_delta_m, min(self.max_delta_m, x-y))
                      for x, y in zip(target.relative_xyz_m, self.nominal_xyz_m))
        steps = tuple({"dx": delta[0] * (i+1)/self.horizon,
                       "dy": delta[1] * (i+1)/self.horizon,
                       "dz": delta[2] * (i+1)/self.horizon}
                      for i in range(self.horizon))
        plan = LocalPlan(
            plan_id=f"plan:{frame.epoch}:{frame.seq}", lease_id=lease.lease_id,
            epoch=frame.epoch, source_frame_digest=frame.frame_digest,
            target_track=lease.target_track, steps=steps,
            max_velocity=0.25, max_acceleration=0.8,
            stop_predicates=("target_lost", "collision", "lease_expired", "joint_limit"),
        )
        return ReplanDecision("EXECUTE", "fresh_bound_observation", plan)
