"""Hash-frozen scene metadata for paired development and holdout episodes."""
from __future__ import annotations
from dataclasses import dataclass, asdict
from hashlib import sha256
import json
from typing import Any, Mapping, Tuple

_FORBIDDEN = {"truth", "sim_pos", "sim_pose", "contact", "object_id", "entity_id"}

@dataclass(frozen=True)
class SceneManifest:
    manifest_id: str
    layout_id: str
    split: str
    asset_sha256: str
    camera_calibration_id: str
    seed: int
    factors: Mapping[str, Any]
    target_track: str
    truth_sha256: str

    def __post_init__(self) -> None:
        if self.split not in {"dev", "holdout"}:
            raise ValueError("split must be dev or holdout")
        if not self.manifest_id or not self.layout_id or not self.asset_sha256:
            raise ValueError("manifest identity incomplete")
        if not self.camera_calibration_id or not self.target_track:
            raise ValueError("camera or target identity incomplete")
        if any(k.lower() in _FORBIDDEN for k in self.factors):
            raise ValueError("truth field in public factors")

    def canonical(self) -> str:
        payload = asdict(self)
        payload["factors"] = dict(sorted(self.factors.items()))
        return json.dumps(payload, sort_keys=True, separators=(",", ":"))

    def digest(self) -> str:
        return sha256(self.canonical().encode()).hexdigest()

    def provider_metadata(self) -> dict[str, Any]:
        # The scorer may retain truth_sha256. It is intentionally omitted here.
        return {
            "manifest_id": self.manifest_id,
            "layout_id": self.layout_id,
            "split": self.split,
            "asset_sha256": self.asset_sha256,
            "camera_calibration_id": self.camera_calibration_id,
            "seed": self.seed,
            "factors": dict(self.factors),
            "target_track": self.target_track,
            "manifest_digest": self.digest(),
        }

def make_manifest(manifest_id: str, layout_id: str, split: str, factors: Mapping[str, Any],
                  *, seed: int, asset_sha256: str, camera_calibration_id: str,
                  target_track: str = "trk_target", truth_sha256: str = "") -> SceneManifest:
    return SceneManifest(manifest_id, layout_id, split, asset_sha256,
                         camera_calibration_id, seed, dict(factors),
                         target_track, truth_sha256)
