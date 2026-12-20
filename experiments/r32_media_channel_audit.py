"""Audit the separate, opaque media handoff for a provider backend.

The provider-facing JSON contains metadata and an opaque token. Raw RGB-D bytes
remain in a local MediaChannel and are bound to the same frame digest.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

import numpy as np

from embodive.media_channel import MediaAccessError, MediaChannel
from embodive.perception_contract import assert_no_truth

ROOT = Path(__file__).resolve().parents[1]
CAPTURE = ROOT / "results" / "isaac" / "embodive_r32_rgbd_right_open_capture_20261220_0543"


def main() -> dict[str, Any]:
    rgb = np.load(CAPTURE / "rgb.npy")
    depth = np.load(CAPTURE / "depth.npy")
    summary = json.loads((CAPTURE / "summary.json").read_text(encoding="utf-8"))
    frame_digest = "frame:r32-right-open"
    channel = MediaChannel()
    grant = channel.publish_bundle(
        request_id="req:media-audit-0", audience="provider:isolated",
        frame_digest=frame_digest,
        items={
            "rgb": {"shape": rgb.shape, "dtype": str(rgb.dtype),
                    "encoding": "rgba8", "payload": rgb.tobytes()},
            "depth": {"shape": depth.shape, "dtype": str(depth.dtype),
                      "encoding": "f32le", "payload": depth.tobytes()},
        }, now_ns=1_000, ttl_ns=10_000,
    )
    descriptors = {k: dict(v) for k, v in grant.descriptors}
    provider_view = {
        "schema": "g1-rgbd-media-v1",
        "task": "pick the visible target",
        "frame_digest": frame_digest,
        "modalities": {
            "rgb": {"shape": list(rgb.shape), "dtype": str(rgb.dtype),
                    "sha256": hashlib.sha256(rgb.tobytes()).hexdigest(),
                    "media_ref": grant.as_dict()},
            "depth": {"shape": list(depth.shape), "dtype": str(depth.dtype),
                      "sha256": hashlib.sha256(depth.tobytes()).hexdigest(),
                      "media_ref": grant.as_dict()},
        },
    }
    assert_no_truth(provider_view)
    encoded = json.dumps(provider_view, sort_keys=True).encode("utf-8")
    if b"/home/" in encoded or b"G1-GenieSim" in encoded:
        raise AssertionError("provider view leaked a simulator path")
    if rgb.tobytes() in encoded or depth.tobytes() in encoded:
        raise AssertionError("provider view embedded raw media")

    expected = {k: v["sha256"] for k, v in descriptors.items()}
    fetched = channel.fetch_bundle(
        grant.token, request_id="req:media-audit-0", audience="provider:isolated",
        frame_digest=frame_digest, now_ns=1_001, expected_digests=expected,
    )
    fetched_rgb, fetched_depth = fetched["rgb"], fetched["depth"]
    if fetched_rgb != rgb.tobytes() or fetched_depth != depth.tobytes():
        raise AssertionError("media bytes changed in controlled handoff")

    wrong_frame_rejected = False
    try:
        stale = channel.publish_bundle(
            request_id="req:stale", audience="provider:isolated",
            frame_digest=frame_digest,
            items={"rgb": {"shape": (1, 1, 4), "dtype": "uint8", "encoding": "rgba8", "payload": b"stale"},
                   "depth": {"shape": (1, 1), "dtype": "float32", "encoding": "f32le", "payload": b"z"}},
            now_ns=2_000, ttl_ns=2,
        )
        channel.fetch_bundle(stale.token, request_id="req:stale", audience="provider:isolated",
                             frame_digest=frame_digest, now_ns=2_003,
                             expected_digests={k: dict(v)["sha256"] for k, v in stale.descriptors})
    except MediaAccessError:
        wrong_frame_rejected = True
    replay_rejected = False
    try:
        channel.fetch_bundle(grant.token, request_id="req:media-audit-0", audience="provider:isolated",
                             frame_digest=frame_digest, now_ns=1_002, expected_digests=expected)
    except MediaAccessError:
        replay_rejected = True
    result = {
        "pass": wrong_frame_rejected and replay_rejected,
        "capture": CAPTURE.name,
        "capture_summary_sha256": hashlib.sha256(
            (CAPTURE / "summary.json").read_bytes()).hexdigest(),
        "provider_schema": provider_view["schema"],
        "provider_json_bytes": len(encoded),
        "provider_contains_raw_media": False,
        "provider_contains_simulator_path": False,
        "rgb_ref_metadata_only": True,
        "depth_ref_metadata_only": True,
        "rgb_bytes_verified": len(fetched_rgb),
        "depth_bytes_verified": len(fetched_depth),
        "expired_fetch_rejected": wrong_frame_rejected,
        "one_shot_replay_rejected": replay_rejected,
        "physical_robot_commands": 0,
        "official_skydive": False,
        "claim_boundary": "controlled media channel contract audit",
    }
    out = ROOT / "results" / "r32_media_channel_audit.json"
    out.write_bytes(json.dumps(result, indent=2, sort_keys=True).encode("utf-8"))
    print(json.dumps(result, indent=2, sort_keys=True))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["pass"] else 1)
