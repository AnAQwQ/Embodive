"""Audit the real RGB-D semantic bridge across an isolated process boundary."""
from __future__ import annotations

from pathlib import Path
import json
import os
import subprocess
import sys
import shutil
import tempfile

from embodive.backend_mailbox import (
    BackendCapabilities,
    BackendMailbox,
    MemoryTrace,
    ProviderProposal,
    ProviderRequest,
    ProviderResponse,
    derive_trace_metrics,
)
from embodive.local_replan import LocalReplanner
from embodive.perception_contract import SkillLease
from experiments.r32_real_rgbd_mailbox_loop import (
    CAPTURE,
    _provider_payload,
    _track_from_rgbd,
    sensor_frame_from_render_bundle,
    np,
)


class IsolatedProvider:
    def __init__(self) -> None:
        worker = Path(__file__).with_name("isolated_provider_worker.py")
        self.sandbox = tempfile.TemporaryDirectory(prefix="embodive-provider-")
        worker_copy = Path(self.sandbox.name) / worker.name
        shutil.copy2(worker, worker_copy)
        env = {"PATH": os.environ.get("PATH", ""), "PYTHONNOUSERSITE": "1"}
        self.proc = subprocess.Popen(
            [sys.executable, "-S", str(worker_copy)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, encoding="utf-8", env=env, cwd=self.sandbox.name,
        )
        self.responses: dict[str, ProviderResponse] = {}
        self.raw_sizes: list[int] = []
        self.worker_diagnostics: list[dict[str, object]] = []

    def send(self, payload: dict[str, object], *, call_id: str = "call:1",
             request_id: str = "req:isolated-0", received_ns: int = 1_000_350) -> dict[str, object]:
        assert self.proc.stdin is not None and self.proc.stdout is not None
        raw = json.dumps(payload, sort_keys=True, separators=(",", ":"))
        self.raw_sizes.append(len(raw.encode("utf-8")))
        self.proc.stdin.write(raw + "\n")
        self.proc.stdin.flush()
        reply = json.loads(self.proc.stdout.readline())
        self.worker_diagnostics.append(reply)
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
        self.send(request.provider_view, call_id=call_id,
                  request_id=request.request_id, received_ns=1_000_350)

    def cancel(self, _call_id: str) -> None:
        return None

    def close(self) -> None:
        if self.proc.stdin:
            self.proc.stdin.close()
        self.proc.wait(timeout=10)
        self.sandbox.cleanup()


def main() -> dict[str, object]:
    rgb = np.load(CAPTURE / "rgb.npy")
    depth = np.load(CAPTURE / "depth.npy")
    calibration = json.loads((CAPTURE / "calibration.json").read_text())["cam"]
    track, tracker_metrics = _track_from_rgbd(rgb, depth, calibration)
    frame = sensor_frame_from_render_bundle(
        {"images": {"cam": rgb}, "depth": {"cam": depth},
         "calibration": {"cam": calibration}},
        epoch="r32-isolated-1", seq=0, capture_time_ns=1_000_000,
        arrival_time_ns=1_000_100, stream_id="official_g1_right_rgbd",
        sync_group_id="render-right-open-0",
        calibration_digest=calibration["snapshot_id"], tracks=[track],
        fresh_until_ns=1_010_000,
    )
    payload = _provider_payload(frame, rgb, depth, calibration)
    trace = MemoryTrace()
    provider = IsolatedProvider()
    try:
        mailbox = BackendMailbox(
            provider.dispatch, provider.cancel, trace=trace,
            backend_kind="isolated-stdlib-replay",
            capabilities=BackendCapabilities("isolated", "stdlib-replay", max_in_flight=1),
        )
        request = ProviderRequest(
            request_id="req:isolated-0", epoch=frame.epoch, revision=0,
            observation_seq=frame.seq, frame_digest=frame.frame_digest,
            calibration_digest=frame.calibration_digest, task="pick",
            provider_view=payload, enqueue_ns=1_000_100, deadline_ns=1_005_000,
            capture_ns=frame.capture_time_ns,
        )
        call_id = mailbox.offer(request, 1_000_100)
        response = provider.responses.get(call_id or "")
        accepted = mailbox.complete(response, 1_000_350) if response else None
        lease = SkillLease(
            lease_id="lease:isolated-0", skill_id=accepted.skill_id,
            target_track=accepted.target_track,
            target_hypothesis_digest=accepted.target_hypothesis_digest,
            epoch=frame.epoch, frame_digest=frame.frame_digest,
            calibration_digest=frame.calibration_digest, expires_at_ns=1_020_000,
            confidence=accepted.confidence, issued_seq=frame.seq,
        ) if accepted else None
        decision = LocalReplanner((0.0, 0.0, 0.1)).replan(frame, lease, 1_000_400) if lease else None
        bad_payload = dict(payload)
        bad_payload["sim_pose"] = {"x": 0.0}
        bad_reply = provider.send(bad_payload, call_id="call:bad", request_id="req:bad")
        diagnostics = provider.worker_diagnostics[0]
        forbidden_modules = diagnostics.get("forbidden_modules_loaded", [])
        worker_path = [str(x) for x in diagnostics.get("worker_sys_path", [])]
        isolated = (not forbidden_modules and
                    not any(any(token in x for token in ("G1-GenieSim", "Embodive", "Skydive"))
                            for x in worker_path))
        passed = all((
            call_id == "call:1", accepted is not None,
            decision is not None and decision.status == "EXECUTE",
            not bad_reply.get("ok", True),
            str(bad_reply.get("error", "")).startswith("forbidden_key:"),
            isolated, len(trace.events) >= 3,
        ))
        result = {
            "pass": bool(passed),
            "capture": CAPTURE.name,
            "provider_schema": payload["schema"],
            "provider_view_digest": request.provider_view_digest,
            "serialized_provider_bytes": provider.raw_sizes[0],
            "worker_backend_kind": diagnostics.get("backend_kind"),
            "worker_forbidden_modules_loaded": forbidden_modules,
            "worker_sys_path_isolated": isolated,
            "malicious_truth_injection_rejected": not bad_reply.get("ok", True),
            "malicious_rejection": bad_reply.get("error"),
            "tracker": tracker_metrics,
            "accepted_skill": None if accepted is None else accepted.skill_id,
            "local_decision": None if decision is None else decision.status,
            "trace_events": len(trace.events),
            "trace_metrics": derive_trace_metrics(trace.events),
            "physical_robot_commands": 0,
            "official_skydive": False,
            "claim_boundary": "isolated provider serialization and local authority audit",
        }
    finally:
        provider.close()
    out = Path(__file__).resolve().parents[1] / "results" / "r32_isolated_provider_audit.json"
    out.write_bytes(json.dumps(result, indent=2).encode("utf-8"))
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["pass"] else 1)
