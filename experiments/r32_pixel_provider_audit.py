"""Run a pixel-consuming isolated provider through the local authority path."""
from __future__ import annotations

import base64
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import shutil
import tempfile

from embodive.backend_mailbox import (
    BackendCapabilities, BackendMailbox, MemoryTrace, ProviderProposal,
    ProviderRequest, ProviderResponse, derive_trace_metrics,
)
from embodive.local_replan import LocalReplanner
from embodive.target_gate import TargetQualityGate
from embodive.lease_authority import LeaseAuthority
from embodive.media_channel import MediaAccessError, MediaChannel
from embodive.perception_contract import SkillLease
from experiments.r32_real_rgbd_mailbox_loop import (
    CAPTURE, _provider_payload, _track_from_rgbd,
    sensor_frame_from_render_bundle, np,
)


class PixelProvider:
    def __init__(self, worker: Path) -> None:
        self.sandbox = tempfile.TemporaryDirectory(prefix="embodive-pixel-provider-")
        worker_copy = Path(self.sandbox.name) / worker.name
        shutil.copy2(worker, worker_copy)
        env = {"PATH": os.environ.get("PATH", ""), "PYTHONNOUSERSITE": "1"}
        self.proc = subprocess.Popen(
            [sys.executable, "-S", str(worker_copy)], stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
            encoding="utf-8", env=env, cwd=self.sandbox.name,
        )
        self.responses: dict[str, ProviderResponse] = {}
        self.raw_sizes: list[int] = []
        self.diagnostics: list[dict[str, object]] = []
        self.transports: dict[str, dict[str, object]] = {}
        self.wall_send_ns: list[int] = []

    def send(self, payload: dict[str, object], *, call_id: str,
             request_id: str, received_ns: int) -> dict[str, object]:
        assert self.proc.stdin is not None and self.proc.stdout is not None
        raw = json.dumps(payload, sort_keys=True, separators=(",", ":"))
        self.raw_sizes.append(len(raw.encode("utf-8")))
        started = time.perf_counter_ns()
        self.proc.stdin.write(raw + "\n")
        self.proc.stdin.flush()
        reply = json.loads(self.proc.stdout.readline())
        self.wall_send_ns.append(time.perf_counter_ns() - started)
        self.diagnostics.append(reply)
        if reply.get("ok"):
            data = reply["proposal"]
            proposal = ProviderProposal(
                str(data["skill_id"]), str(data["target_track"]),
                str(data["target_hypothesis_digest"]), confidence=float(data["confidence"]),
            )
            self.responses[call_id] = ProviderResponse(
                call_id, request_id, proposal, received_ns,
                bytes_received=len(raw.encode("utf-8")),
            )
        return reply

    def dispatch(self, call_id: str, request: ProviderRequest) -> None:
        self.send(self.transports[request.request_id], call_id=call_id,
                  request_id=request.request_id, received_ns=1_000_350)

    def cancel(self, _call_id: str) -> None:
        return None

    def close(self) -> None:
        if self.proc.stdin:
            self.proc.stdin.close()
        self.proc.wait(timeout=10)
        self.sandbox.cleanup()


def main() -> dict[str, object]:
    wall = {}
    started = time.perf_counter_ns()
    rgb = np.load(CAPTURE / "rgb.npy")
    depth = np.load(CAPTURE / "depth.npy")
    calibration = json.loads((CAPTURE / "calibration.json").read_text())['cam']
    wall["capture_load_ns"] = time.perf_counter_ns() - started
    track, tracker_metrics = _track_from_rgbd(rgb, depth, calibration)
    frame = sensor_frame_from_render_bundle(
        {"images": {"cam": rgb}, "depth": {"cam": depth},
         "calibration": {"cam": calibration}},
        epoch="r32-pixel-1", seq=0, capture_time_ns=1_000_000,
        arrival_time_ns=1_000_100, stream_id="official_g1_right_rgbd",
        sync_group_id="render-right-open-0",
        calibration_digest=calibration["snapshot_id"], tracks=[track],
        fresh_until_ns=1_010_000,
    )
    semantic_view = _provider_payload(frame, rgb, depth, calibration)
    channel = MediaChannel()
    started = time.perf_counter_ns()
    grant = channel.publish_bundle(
        request_id="req:pixel-0", audience="provider:pixel",
        frame_digest=frame.frame_digest,
        items={
            "rgb": {"shape": rgb.shape, "dtype": str(rgb.dtype),
                    "encoding": "rgba8", "payload": rgb.tobytes()},
            "depth": {"shape": depth.shape, "dtype": str(depth.dtype),
                      "encoding": "f32le", "payload": depth.tobytes()},
        }, now_ns=1_000_100, ttl_ns=4_000,
    )
    wall["grant_issue_ns"] = time.perf_counter_ns() - started
    descriptors = {k: dict(v) for k, v in grant.descriptors}
    started = time.perf_counter_ns()
    fetched = channel.fetch_bundle(
        grant.token, request_id="req:pixel-0", audience="provider:pixel",
        frame_digest=frame.frame_digest, now_ns=1_000_200,
        expected_digests={k: v["sha256"] for k, v in descriptors.items()},
    )
    wall["grant_fetch_ns"] = time.perf_counter_ns() - started
    transport_view = dict(semantic_view)
    transport_view["media"] = descriptors
    transport = {
        "provider_view": transport_view,
        "media_bundle": {
            key: {"descriptor": descriptors[key],
                  "data_b64": base64.b64encode(fetched[key]).decode("ascii")}
            for key in ("rgb", "depth")
        },
    }
    request_view = dict(semantic_view)
    provider = PixelProvider(Path(__file__).with_name("isolated_pixel_provider_worker.py"))
    provider.transports["req:pixel-0"] = transport
    trace = MemoryTrace()
    try:
        mailbox = BackendMailbox(
            provider.dispatch, provider.cancel, trace=trace,
            backend_kind="isolated-pixel-provider",
            capabilities=BackendCapabilities("isolated", "stdlib-pixel", max_in_flight=1),
        )
        started = time.perf_counter_ns()
        request = ProviderRequest(
            request_id="req:pixel-0", epoch=frame.epoch, revision=0,
            observation_seq=frame.seq, frame_digest=frame.frame_digest,
            calibration_digest=frame.calibration_digest, task="pick",
            provider_view=request_view, enqueue_ns=1_000_100, deadline_ns=1_004_000,
            capture_ns=frame.capture_time_ns,
        )
        call_id = mailbox.offer(request, 1_000_100)
        response = provider.responses.get(call_id or "")
        accepted = mailbox.complete(response, 1_000_350) if response else None
        wall["provider_roundtrip_ns"] = time.perf_counter_ns() - started
        gate_enabled = os.environ.get("EMBODIVE_REQUIRE_TARGET_GATE", "0") == "1"
        lease_decision = None
        if accepted and gate_enabled:
            lease_decision = LeaseAuthority().issue(
                frame, accepted, now_ns=1_000_350, requested_ttl_ns=19_650)
            lease = lease_decision.lease
        else:
            lease = SkillLease(
                lease_id="lease:pixel-0", skill_id=accepted.skill_id,
                target_track=accepted.target_track,
                target_hypothesis_digest=accepted.target_hypothesis_digest,
                epoch=frame.epoch, frame_digest=frame.frame_digest,
                calibration_digest=frame.calibration_digest, expires_at_ns=1_020_000,
                confidence=accepted.confidence, issued_seq=frame.seq,
            ) if accepted else None
        started = time.perf_counter_ns()
        decision = LocalReplanner(
            (0.0, 0.0, 0.1),
            target_gate=TargetQualityGate() if gate_enabled else None,
        ).replan(frame, lease, 1_000_400) if lease else None
        wall["local_replan_ns"] = time.perf_counter_ns() - started
        replay_rejected = False
        try:
            channel.fetch_bundle(
                grant.token, request_id="req:pixel-0", audience="provider:pixel",
                frame_digest=frame.frame_digest, now_ns=1_000_500,
                expected_digests={k: v["sha256"] for k, v in descriptors.items()},
            )
        except MediaAccessError:
            replay_rejected = True
        bad = {"provider_view": {**semantic_view, "sim_pose": {"x": 0.0}},
               "media_bundle": transport["media_bundle"]}
        bad_reply = provider.send(bad, call_id="call:bad", request_id="req:bad", received_ns=1_000_400)
        diag = provider.diagnostics[0]
        paths = [str(x) for x in diag.get("worker_sys_path", [])]
        isolated = (not diag.get("forbidden_modules_loaded") and
                    not any(any(token in x for token in ("G1-GenieSim", "Embodive", "Skydive"))
                            for x in paths))
        expected_rgb = len(rgb.tobytes()); expected_depth = len(depth.tobytes())
        consumed = diag.get("pixel_bytes_consumed", {})
        gate_ok = ((decision is not None and decision.status == "EXECUTE")
                   if not gate_enabled else
                   (lease_decision is not None and lease_decision.status == "HOLD"
                    and decision is None and lease_decision.reason in
                    {"target_confidence_low", "target_component_too_small"}))
        passed = all((call_id == "call:1", accepted is not None, gate_ok,
                      consumed.get("rgb") == expected_rgb,
                      consumed.get("depth") == expected_depth,
                      replay_rejected, not bad_reply.get("ok", True), isolated,
                      diag.get("backend_kind") == "isolated-stdlib-pixel-v1"))
        result = {
            "pass": bool(passed), "capture": CAPTURE.name,
            "provider_schema": "g1-rgbd-media-v1",
            "pixel_bytes_consumed": consumed,
            "pixel_bundle_digest": diag.get("pixel_bundle_digest"),
            "provider_transport_bytes": provider.raw_sizes[0],
            "media_grant_replay_rejected": replay_rejected,
            "malicious_truth_injection_rejected": not bad_reply.get("ok", True),
            "malicious_rejection": bad_reply.get("error"),
            "worker_sys_path_isolated": isolated,
            "tracker": tracker_metrics,
            "accepted_skill": None if accepted is None else accepted.skill_id,
            "local_decision": None if decision is None else decision.status,
            "local_decision_reason": None if decision is None else decision.reason,
            "lease_decision": None if lease_decision is None else lease_decision.reason,
            "target_gate_enabled": gate_enabled,
            "trace_events": len(trace.events), "trace_metrics": derive_trace_metrics(trace.events),
            "timing_clock": "deterministic protocol clock plus local perf_counter_ns stages",
            "wall_timing_ns": {**wall, "provider_send_ns": provider.wall_send_ns[0]},
            "physical_robot_commands": 0, "official_skydive": False,
            "claim_boundary": "isolated pixel-consuming sensor-model audit",
        }
    finally:
        provider.close()
    out = Path(__file__).resolve().parents[1] / "results" / os.environ.get(
        "EMBODIVE_RESULT_NAME", "r32_pixel_provider_audit.json")
    out.write_bytes(json.dumps(result, indent=2, sort_keys=True).encode("utf-8"))
    print(json.dumps(result, indent=2, sort_keys=True))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["pass"] else 1)
