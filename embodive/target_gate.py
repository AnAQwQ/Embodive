"""Local target-quality gate before a semantic lease reaches motion planning."""
from __future__ import annotations

from dataclasses import dataclass

from .perception_contract import TrackObservation


@dataclass(frozen=True, slots=True)
class TargetGateDecision:
    allowed: bool
    reason: str


class TargetQualityGate:
    """Reject weak image candidates without consulting simulator truth.

    The thresholds are task configuration, not learned success claims. A
    robot-side detector can replace this gate with a richer segmentation or
    multi-view check while preserving the same HOLD boundary.
    """

    def __init__(self, *, min_component_area: float = 20.0,
                 min_confidence: float = 0.65, min_visibility: float = 0.5,
                 max_occlusion: float = 0.6) -> None:
        if min_component_area <= 0 or not 0 <= min_confidence <= 1 \
                or not 0 <= min_visibility <= 1 or not 0 <= max_occlusion <= 1:
            raise ValueError("invalid target gate thresholds")
        self.min_component_area = float(min_component_area)
        self.min_confidence = float(min_confidence)
        self.min_visibility = float(min_visibility)
        self.max_occlusion = float(max_occlusion)

    def evaluate(self, track: TrackObservation) -> TargetGateDecision:
        if track.state != "confirmed":
            return TargetGateDecision(False, "target_not_confirmed")
        width, height = float(track.bbox_xywh[2]), float(track.bbox_xywh[3])
        observed_area = track.pixel_area if track.pixel_area is not None else width * height
        if observed_area < self.min_component_area:
            return TargetGateDecision(False, "target_component_too_small")
        if track.confidence < self.min_confidence:
            return TargetGateDecision(False, "target_confidence_low")
        if track.visibility < self.min_visibility:
            return TargetGateDecision(False, "target_visibility_low")
        if track.occlusion > self.max_occlusion:
            return TargetGateDecision(False, "target_occlusion_high")
        if track.relative_xyz_m is None:
            return TargetGateDecision(False, "target_geometry_missing")
        return TargetGateDecision(True, "target_quality_ok")
