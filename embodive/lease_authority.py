"""Local authority for turning a semantic proposal into a short lease.

This is the first execution gate. A provider proposal is not a lease and can
never bypass target quality, frame freshness, hypothesis binding or local
expiry limits.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from .perception_contract import SensorFrame, SkillLease
from .target_gate import TargetQualityGate


class ProposalLike(Protocol):
    skill_id: str
    target_track: str
    target_hypothesis_digest: str
    confidence: float


@dataclass(frozen=True, slots=True)
class LeaseDecision:
    status: str
    reason: str
    lease: SkillLease | None = None


class LeaseAuthority:
    def __init__(self, *, target_gate: TargetQualityGate | None = None,
                 max_ttl_ns: int = 2_000_000) -> None:
        if max_ttl_ns < 1:
            raise ValueError("max_ttl_ns must be positive")
        self.target_gate = target_gate if target_gate is not None else TargetQualityGate()
        self.max_ttl_ns = max_ttl_ns

    def issue(self, frame: SensorFrame, proposal: ProposalLike, *, now_ns: int,
              requested_ttl_ns: int) -> LeaseDecision:
        if not frame.fresh(now_ns):
            return LeaseDecision("HOLD", "stale_observation")
        if requested_ttl_ns < 1 or requested_ttl_ns > self.max_ttl_ns:
            return LeaseDecision("HOLD", "lease_ttl_out_of_range")
        target = frame.target(proposal.target_track)
        if target is None:
            return LeaseDecision("HOLD", "target_missing")
        gate = self.target_gate.evaluate(target)
        if not gate.allowed:
            return LeaseDecision("HOLD", gate.reason)
        if target.hypothesis_digest != proposal.target_hypothesis_digest:
            return LeaseDecision("HOLD", "hypothesis_mismatch")
        if proposal.confidence < target.confidence:
            return LeaseDecision("HOLD", "provider_confidence_below_local")
        if not proposal.skill_id:
            return LeaseDecision("HOLD", "skill_missing")
        lease = SkillLease(
            lease_id=f"lease:{frame.epoch}:{frame.seq}:{proposal.skill_id}",
            skill_id=proposal.skill_id, target_track=proposal.target_track,
            target_hypothesis_digest=proposal.target_hypothesis_digest,
            epoch=frame.epoch, frame_digest=frame.frame_digest,
            calibration_digest=frame.calibration_digest,
            expires_at_ns=now_ns + requested_ttl_ns,
            confidence=proposal.confidence, issued_seq=frame.seq,
        )
        return LeaseDecision("PERMITTED", "fresh_quality_bound", lease)


class ObservationAuthority:
    """First gate, before any provider request is dispatched."""

    def __init__(self, *, target_gate: TargetQualityGate | None = None) -> None:
        self.target_gate = target_gate if target_gate is not None else TargetQualityGate()

    def check(self, frame: SensorFrame, *, target_track: str,
              now_ns: int) -> LeaseDecision:
        if not frame.fresh(now_ns):
            return LeaseDecision("HOLD", "stale_observation")
        target = frame.target(target_track)
        if target is None:
            return LeaseDecision("HOLD", "target_missing")
        gate = self.target_gate.evaluate(target)
        if not gate.allowed:
            return LeaseDecision("HOLD", gate.reason)
        return LeaseDecision("PERMITTED", "provider_request_allowed")
