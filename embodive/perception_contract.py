"""R32 sensor, identity and local lease contracts.

Provider-facing data is deliberately redacted. Isaac truth stays on the scoring side.
"""
from __future__ import annotations
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Tuple

_TRUTH_KEYS = {
    "truth", "sim_pos", "sim_pose", "contact", "contacts", "object_id",
    "entity_id", "usd_path", "manifest_truth", "force", "friction",
}

@dataclass(frozen=True)
class TrackObservation:
    track_id: str
    state: str
    bbox_xywh: Tuple[float, float, float, float]
    relative_xyz_m: Optional[Tuple[float, float, float]]
    covariance: Tuple[float, ...]
    visibility: float
    occlusion: float
    last_seen_seq: int
    confidence: float
    association_margin: float
    hypothesis_digest: str
    pixel_area: Optional[float] = None

    def __post_init__(self) -> None:
        if not self.track_id or any(x in self.track_id.lower() for x in ("sim", "usd", "entity", "object")):
            raise ValueError("track_id must be local opaque identity")
        if self.state not in {"tentative", "confirmed", "lost", "retired"}:
            raise ValueError("invalid track state")
        if len(self.bbox_xywh) != 4 or any(v < 0 for v in self.bbox_xywh):
            raise ValueError("invalid bbox")
        if not 0.0 <= self.visibility <= 1.0 or not 0.0 <= self.occlusion <= 1.0:
            raise ValueError("invalid visibility/occlusion")
        if not 0.0 <= self.confidence <= 1.0:
            raise ValueError("invalid confidence")
        if not self.hypothesis_digest:
            raise ValueError("missing hypothesis digest")
        if self.pixel_area is not None and (not float(self.pixel_area) > 0):
            raise ValueError("invalid pixel area")

@dataclass(frozen=True)
class SensorFrame:
    epoch: str
    seq: int
    capture_time_ns: int
    arrival_time_ns: int
    frame_digest: str
    calibration_digest: str
    stream_id: str
    sync_group_id: str
    coordinate_frame: str
    units: str
    modality_digests: Mapping[str, str]
    tracks: Tuple[TrackObservation, ...] = ()
    quality: float = 1.0
    fresh_until_ns: Optional[int] = None

    def __post_init__(self) -> None:
        if self.arrival_time_ns < self.capture_time_ns:
            raise ValueError("arrival must not precede capture")
        if self.seq < 0 or not self.epoch or not self.frame_digest or not self.calibration_digest:
            raise ValueError("incomplete frame identity")
        if self.units != "SI" or not self.coordinate_frame:
            raise ValueError("explicit SI frame required")
        if not 0.0 <= self.quality <= 1.0:
            raise ValueError("invalid quality")
        if self.fresh_until_ns is not None and self.fresh_until_ns < self.arrival_time_ns:
            raise ValueError("fresh_until before arrival")

    def fresh(self, now_ns: int) -> bool:
        return self.fresh_until_ns is not None and now_ns <= self.fresh_until_ns

    def target(self, track_id: str) -> Optional[TrackObservation]:
        return next((t for t in self.tracks if t.track_id == track_id), None)

@dataclass(frozen=True)
class ProviderView:
    task: str
    epoch: str
    seq: int
    frame_digest: str
    calibration_digest: str
    stream_id: str
    sync_group_id: str
    quality: float
    tracks: Tuple[Mapping[str, Any], ...]

    def as_dict(self) -> dict[str, Any]:
        return {
            "task": self.task, "epoch": self.epoch, "seq": self.seq,
            "frame_digest": self.frame_digest, "calibration_digest": self.calibration_digest,
            "stream_id": self.stream_id, "sync_group_id": self.sync_group_id,
            "quality": self.quality, "tracks": [dict(t) for t in self.tracks],
        }

def provider_view(task: str, frame: SensorFrame) -> ProviderView:
    tracks = tuple({
        "track_id": t.track_id, "state": t.state, "bbox_xywh": t.bbox_xywh,
        "relative_xyz_m": t.relative_xyz_m, "visibility": t.visibility,
        "occlusion": t.occlusion, "last_seen_seq": t.last_seen_seq,
        "confidence": t.confidence, "association_margin": t.association_margin,
        "hypothesis_digest": t.hypothesis_digest,
        "pixel_area": t.pixel_area,
    } for t in frame.tracks)
    view = ProviderView(task, frame.epoch, frame.seq, frame.frame_digest,
                        frame.calibration_digest, frame.stream_id,
                        frame.sync_group_id, frame.quality, tracks)
    assert_no_truth(view.as_dict())
    return view

def assert_no_truth(value: Any) -> None:
    if isinstance(value, Mapping):
        for k, v in value.items():
            if str(k).lower() in _TRUTH_KEYS:
                raise AssertionError(f"truth field leaked: {k}")
            assert_no_truth(v)
    elif isinstance(value, (list, tuple)):
        for v in value:
            assert_no_truth(v)

@dataclass(frozen=True)
class SkillLease:
    lease_id: str
    skill_id: str
    target_track: str
    target_hypothesis_digest: str
    epoch: str
    frame_digest: str
    calibration_digest: str
    expires_at_ns: int
    confidence: float
    issued_seq: int = 0

    def valid_for(self, frame: SensorFrame, now_ns: int) -> bool:
        target = frame.target(self.target_track)
        return (
            now_ns <= self.expires_at_ns and frame.epoch == self.epoch
            and frame.calibration_digest == self.calibration_digest
            and frame.seq >= self.issued_seq
            and target is not None and target.state == "confirmed"
            and target.hypothesis_digest == self.target_hypothesis_digest
            and target.confidence >= self.confidence
        )

@dataclass(frozen=True)
class LocalPlan:
    plan_id: str
    lease_id: str
    epoch: str
    source_frame_digest: str
    target_track: str
    steps: Tuple[Mapping[str, float], ...]
    max_velocity: float
    max_acceleration: float
    stop_predicates: Tuple[str, ...]

    def __post_init__(self) -> None:
        if not self.steps or len(self.steps) > 12:
            raise ValueError("local plan must contain 1..12 steps")
        if self.max_velocity <= 0 or self.max_acceleration <= 0:
            raise ValueError("positive motion limits required")
        if not self.stop_predicates:
            raise ValueError("explicit stop predicates required")
