"""Stdlib-only provider worker for boundary isolation tests.

The worker intentionally knows nothing about Isaac, USD, robot joints or the
Embodive package. It accepts one JSON object per line and returns one semantic
proposal per line. It is a deterministic stand-in for a replaceable cloud API,
not a Skydive client.
"""
from __future__ import annotations

import json
import sys


FORBIDDEN_TOKENS = {
    "sim_pose", "sim_pos", "object_id", "entity_id", "usd_path", "contact",
    "contacts", "force", "friction", "manifest_truth", "truth", "score",
    "reward", "camera_pose", "extrinsics", "joint", "torque", "velocity",
}
FORBIDDEN_MODULE_PREFIXES = ("isaacsim", "omni", "pxr")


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
    tracks = payload.get("tracks")
    if not isinstance(tracks, list) or not tracks:
        return {"ok": False, "error": "no_local_track"}
    track = tracks[0]
    if not isinstance(track, dict):
        return {"ok": False, "error": "track_not_object"}
    track_id = track.get("track_id")
    hypothesis = track.get("hypothesis_digest")
    confidence = track.get("confidence")
    if (not isinstance(track_id, str) or not track_id.startswith("track:")
            or not isinstance(hypothesis, str) or not isinstance(confidence, (int, float))):
        return {"ok": False, "error": "invalid_local_track_schema"}
    return {
        "ok": True,
        "backend_kind": "isolated-stdlib-replay-v1",
        "proposal": {
            "skill_id": "pick",
            "target_track": track_id,
            "target_hypothesis_digest": hypothesis,
            "confidence": min(1.0, float(confidence)),
        },
        "forbidden_modules_loaded": [
            name for name in sys.modules
            if name == "isaacsim" or name.startswith(FORBIDDEN_MODULE_PREFIXES)
        ],
        "worker_sys_path": list(sys.path),
    }


def main() -> int:
    for line in sys.stdin:
        try:
            payload = json.loads(line)
            response = handle(payload)
        except Exception as exc:  # process boundary returns structured errors
            response = {"ok": False, "error": f"worker_exception:{type(exc).__name__}"}
        sys.stdout.write(json.dumps(response, sort_keys=True) + "\n")
        sys.stdout.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
