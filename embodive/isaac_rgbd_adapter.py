"""Boundary between official Genie Sim RGB-D bundles and Embodive observations.

This module accepts only the render bundle and a local tracker result. It never
reads simulator poses, contacts, or internal entity identifiers.
"""
from __future__ import annotations
from hashlib import sha256
import json
from typing import Any, Mapping, Sequence
import numpy as np
from .perception_contract import SensorFrame, TrackObservation

def _digest(value: Any) -> str:
    def canonical(item: Any) -> Any:
        if isinstance(item, np.ndarray):
            return {"__ndarray__": True, "dtype": str(item.dtype),
                    "shape": list(item.shape),
                    "sha256": sha256(item.tobytes()).hexdigest()}
        if isinstance(item, Mapping):
            return {str(k): canonical(v) for k, v in sorted(item.items(), key=lambda kv: str(kv[0]))}
        if isinstance(item, (list, tuple)):
            return [canonical(v) for v in item]
        if isinstance(item, np.generic):
            return item.item()
        return item
    raw = json.dumps(canonical(value), sort_keys=True, separators=(",", ":"),
                     ensure_ascii=True, default=str).encode("utf-8")
    return sha256(raw).hexdigest()


def validate_render_bundle(bundle: Mapping[str, Any]) -> None:
    """Reject mismatched or unusable same-render RGB-D containers."""
    if not isinstance(bundle, Mapping):
        raise ValueError("render bundle must be a mapping")
    images, depths, calibration = (bundle.get("images"), bundle.get("depth"),
                                   bundle.get("calibration"))
    if not all(isinstance(x, Mapping) and x for x in (images, depths, calibration)):
        raise ValueError("RGB-D render and calibration must be non-empty mappings")
    keys = set(images)
    if keys != set(depths) or keys != set(calibration):
        raise ValueError("RGB, depth and calibration camera keys differ")
    for key in sorted(keys):
        rgb = np.asarray(images[key])
        depth = np.asarray(depths[key])
        if rgb.ndim < 2 or depth.ndim != 2:
            raise ValueError(f"invalid RGB-D rank for camera {key}")
        if tuple(rgb.shape[:2]) != tuple(depth.shape):
            raise ValueError(f"RGB/depth dimensions differ for camera {key}")
        if not np.isfinite(depth).any():
            raise ValueError(f"depth contains no finite samples for camera {key}")
        if isinstance(calibration[key], Mapping) and calibration[key].get("available") is False:
            raise ValueError(f"calibration unavailable for camera {key}")

def sensor_frame_from_render_bundle(bundle: Mapping[str, Any], *, epoch: str, seq: int,
                                    capture_time_ns: int, arrival_time_ns: int,
                                    stream_id: str, sync_group_id: str,
                                    calibration_digest: str,
                                    tracks: Sequence[TrackObservation],
                                    fresh_until_ns: int) -> SensorFrame:
    validate_render_bundle(bundle)
    images = bundle["images"]
    depths = bundle["depth"]
    calibration = bundle["calibration"]
    modality_digests = {
        "rgb": _digest(tuple(sorted((k, _digest(v)) for k, v in images.items()))),
        "depth": _digest(tuple(sorted((k, _digest(v)) for k, v in depths.items()))),
        "calibration": _digest(calibration),
    }
    frame_digest = _digest((epoch, seq, modality_digests, sync_group_id))
    return SensorFrame(
        epoch=epoch, seq=seq, capture_time_ns=capture_time_ns,
        arrival_time_ns=arrival_time_ns, frame_digest=frame_digest,
        calibration_digest=calibration_digest, stream_id=stream_id,
        sync_group_id=sync_group_id, coordinate_frame="camera_optical",
        units="SI", modality_digests=modality_digests,
        tracks=tuple(tracks), quality=1.0, fresh_until_ns=fresh_until_ns,
    )
