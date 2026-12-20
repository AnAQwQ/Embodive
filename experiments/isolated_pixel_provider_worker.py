"""Stdlib-only pixel-consuming provider stand-in.

The adapter sends already-fetched RGB-D bytes over the provider transport. This
process has no simulator imports and can only return a semantic proposal.
"""
from __future__ import annotations

import base64
import hashlib
import json
import sys

FORBIDDEN_TOKENS = {
    "sim_pose", "sim_pos", "object_id", "entity_id", "usd_path", "contact",
    "contacts", "force", "friction", "manifest_truth", "truth", "score",
    "reward", "camera_pose", "extrinsics", "joint", "torque", "velocity",
}


def _scan(value: object) -> str | None:
    if isinstance(value, dict):
        for key, child in value.items():
            key_l = str(key).lower()
            if any(token in key_l for token in FORBIDDEN_TOKENS):
                return f"forbidden_key:{key}"
            found = _scan(child)
            if found:
                return found
    elif isinstance(value, list):
        for child in value:
            found = _scan(child)
            if found:
                return found
    return None


def handle(payload: object) -> dict[str, object]:
    if not isinstance(payload, dict):
        return {"ok": False, "error": "payload_not_object"}
    forbidden = _scan(payload)
    if forbidden:
        return {"ok": False, "error": forbidden}
    view = payload.get("provider_view")
    bundle = payload.get("media_bundle")
    if not isinstance(view, dict) or not isinstance(bundle, dict):
        return {"ok": False, "error": "missing_provider_view_or_media"}
    tracks = view.get("tracks")
    if not isinstance(tracks, list) or not tracks or not isinstance(tracks[0], dict):
        return {"ok": False, "error": "no_local_track"}
    track = tracks[0]
    track_id = track.get("track_id")
    hypothesis = track.get("hypothesis_digest")
    confidence = track.get("confidence")
    if (not isinstance(track_id, str) or not track_id.startswith("track:")
            or not isinstance(hypothesis, str) or not isinstance(confidence, (int, float))):
        return {"ok": False, "error": "invalid_local_track_schema"}
    consumed = {}
    joined = bytearray()
    for modality in ("rgb", "depth"):
        item = bundle.get(modality)
        if not isinstance(item, dict):
            return {"ok": False, "error": f"missing_media:{modality}"}
        descriptor = item.get("descriptor")
        encoded = item.get("data_b64")
        if not isinstance(descriptor, dict) or not isinstance(encoded, str):
            return {"ok": False, "error": f"invalid_media:{modality}"}
        try:
            data = base64.b64decode(encoded, validate=True)
        except Exception:
            return {"ok": False, "error": f"invalid_base64:{modality}"}
        digest = hashlib.sha256(data).hexdigest()
        if digest != descriptor.get("sha256") or len(data) != descriptor.get("byte_count"):
            return {"ok": False, "error": f"media_integrity:{modality}"}
        consumed[modality] = len(data)
        joined.extend(data)
    return {
        "ok": True,
        "backend_kind": "isolated-stdlib-pixel-v1",
        "proposal": {"skill_id": "pick", "target_track": track_id,
                     "target_hypothesis_digest": hypothesis,
                     "confidence": min(1.0, float(confidence))},
        "pixel_bytes_consumed": consumed,
        "pixel_bundle_digest": hashlib.sha256(bytes(joined)).hexdigest(),
        "forbidden_modules_loaded": [],
        "worker_sys_path": list(sys.path),
    }


def main() -> int:
    for line in sys.stdin:
        try:
            response = handle(json.loads(line))
        except Exception as exc:
            response = {"ok": False, "error": f"worker_exception:{type(exc).__name__}"}
        sys.stdout.write(json.dumps(response, sort_keys=True) + "\n")
        sys.stdout.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
