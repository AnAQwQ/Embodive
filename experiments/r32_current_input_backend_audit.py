"""Audit the replaceable provider seam with a history-free current-input adapter.

This is a protocol experiment, not a Skydive quality result.  The adapter sees
only the redacted current provider view.  Local mailbox authority owns
supersession and the trace, so a late answer from an older frame cannot become
the active proposal.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

from embodive.backend_mailbox import (
    BackendBlocked, BackendMailbox, MemoryTrace, ProviderRequest, ProviderResponse,
)
from embodive.current_input_backend import CurrentInputBackend
from embodive.perception_contract import SensorFrame, TrackObservation, provider_view


def make_frame(seq: int, track_id: str, hypothesis: str, confidence: float) -> SensorFrame:
    arrival = 10_000 + seq * 10
    track = TrackObservation(
        track_id=track_id,
        state="confirmed",
        bbox_xywh=(20, 30, 50, 50),
        relative_xyz_m=(0.1, 0.0, 0.25),
        covariance=(0.0,) * 6,
        visibility=1.0,
        occlusion=0.0,
        last_seen_seq=seq,
        confidence=confidence,
        association_margin=0.8,
        hypothesis_digest=hypothesis,
        pixel_area=2_500,
    )
    return SensorFrame(
        epoch="epoch:r32-current-input",
        seq=seq,
        capture_time_ns=arrival - 2,
        arrival_time_ns=arrival,
        frame_digest=f"frame:r32-current-input:{seq}",
        calibration_digest="calibration:r32-current-input",
        stream_id="synthetic-redacted-rgbd",
        sync_group_id=f"sync:{seq}",
        coordinate_frame="base",
        units="SI",
        modality_digests={"rgb": f"rgb:{seq}"},
        tracks=(track,),
        quality=1.0,
        fresh_until_ns=arrival + 100,
    )


class ResponseCollector:
    def __init__(self, backend: CurrentInputBackend) -> None:
        self.backend = backend
        self.responses: dict[str, ProviderResponse] = {}
        self.cancelled: list[str] = []

    def dispatch(self, call_id: str, request: ProviderRequest) -> None:
        self.responses[call_id] = self.backend.dispatch(call_id, request)

    def cancel(self, call_id: str) -> None:
        self.cancelled.append(call_id)
        self.backend.cancel(call_id)


def request_for(frame: SensorFrame) -> ProviderRequest:
    return ProviderRequest(
        request_id=f"request:{frame.epoch}:{frame.seq}",
        epoch=frame.epoch,
        revision=frame.seq,
        observation_seq=frame.seq,
        frame_digest=frame.frame_digest,
        calibration_digest=frame.calibration_digest,
        task="g1_pick",
        provider_view=provider_view("g1_pick", frame).as_dict(),
        enqueue_ns=frame.arrival_time_ns,
        deadline_ns=frame.arrival_time_ns + 100,
        capture_ns=frame.capture_time_ns,
    )


def main() -> dict:
    backend = CurrentInputBackend()
    collector = ResponseCollector(backend)
    trace = MemoryTrace()
    mailbox = BackendMailbox(
        collector.dispatch,
        collector.cancel,
        trace,
        backend_kind=backend.backend_kind,
    )
    first = make_frame(0, "track:current-a", "hypothesis:current-a", 0.82)
    second = make_frame(1, "track:current-b", "hypothesis:current-b", 0.91)
    q0, q1 = request_for(first), request_for(second)
    call0 = mailbox.offer(q0, first.arrival_time_ns)
    call1 = mailbox.offer(q1, second.arrival_time_ns)
    # The first response is intentionally delivered after a newer observation.
    old = mailbox.complete(collector.responses[call0], second.arrival_time_ns + 1)
    # Completing the superseded call dispatches the latest pending request.
    call1 = call1 or next(k for k in collector.responses if k != call0)
    current = mailbox.complete(collector.responses[call1], second.arrival_time_ns + 2)

    tentative = make_frame(2, "track:tentative", "hypothesis:tentative", 0.99)
    tentative_track = tentative.tracks[0]
    tentative = SensorFrame(
        epoch=tentative.epoch, seq=tentative.seq,
        capture_time_ns=tentative.capture_time_ns,
        arrival_time_ns=tentative.arrival_time_ns,
        frame_digest=tentative.frame_digest,
        calibration_digest=tentative.calibration_digest,
        stream_id=tentative.stream_id,
        sync_group_id=tentative.sync_group_id,
        coordinate_frame=tentative.coordinate_frame,
        units=tentative.units,
        modality_digests=tentative.modality_digests,
        tracks=(TrackObservation(
            track_id=tentative_track.track_id, state="tentative",
            bbox_xywh=tentative_track.bbox_xywh,
            relative_xyz_m=tentative_track.relative_xyz_m,
            covariance=tentative_track.covariance,
            visibility=tentative_track.visibility,
            occlusion=tentative_track.occlusion,
            last_seen_seq=tentative_track.last_seen_seq,
            confidence=tentative_track.confidence,
            association_margin=tentative_track.association_margin,
            hypothesis_digest=tentative_track.hypothesis_digest,
            pixel_area=tentative_track.pixel_area,
        ),),
        quality=tentative.quality, fresh_until_ns=tentative.fresh_until_ns,
    )
    tentative_blocked = False
    try:
        backend.dispatch("call:tentative", request_for(tentative))
    except BackendBlocked:
        tentative_blocked = True

    same_track_changed_hypothesis = make_frame(
        3, "track:current-b", "hypothesis:current-b-revised", 0.91
    )
    revised = backend.dispatch("call:revised", request_for(same_track_changed_hypothesis))
    hypothesis_binding_changed = (
        revised.proposal.target_track == "track:current-b"
        and revised.proposal.target_hypothesis_digest == "hypothesis:current-b-revised"
    )

    truth_blocked = False
    try:
        ProviderRequest(
            request_id="request:truth", epoch=first.epoch, revision=9,
            observation_seq=9, frame_digest="frame:truth",
            calibration_digest=first.calibration_digest, task="g1_pick",
            provider_view={"tracks": [], "sim_pose": [0.0, 0.0, 0.0]},
            enqueue_ns=20_000, deadline_ns=20_100,
        )
    except (AssertionError, BackendBlocked):
        truth_blocked = True

    events = [event.as_dict() for event in trace.events]
    trace_bytes = json.dumps(events, sort_keys=True, separators=(",", ":")).encode()
    superseded = [
        event for event in events
        if event["event"] == "discarded" and event["reason"] == "superseded_response"
    ]
    lease_issued = 0
    ik_calls = 0
    physical_robot_commands = 0
    result = {
        "audit": "r32_current_input_backend",
        "claim_boundary": "mailbox/current-input protocol audit",
        "dispatch_mode": "synthetic_current_view_replacement",
        "pass": bool(
            old is None
            and current is not None
            and current.target_track == "track:current-b"
            and current.target_hypothesis_digest == "hypothesis:current-b"
            and tentative_blocked
            and truth_blocked
            and hypothesis_binding_changed
            and len(superseded) == 1
            and collector.cancelled == [call0]
            and all("truth" not in json.dumps(event).lower() for event in events)
        ),
        "backend_kind": backend.backend_kind,
        "model": backend.model,
        "old_response_discarded": old is None,
        "old_response_terminal_reason": superseded[0]["reason"] if superseded else None,
        "current_proposal_track": None if current is None else current.target_track,
        "tentative_target_held": tentative_blocked,
        "same_track_hypothesis_followed_current_view": hypothesis_binding_changed,
        "provider_truth_inputs": not truth_blocked,
        "truth_injection_rejected": truth_blocked,
        "history_replay": False,
        "lease_issued": lease_issued,
        "ik_calls": ik_calls,
        "physical_robot_commands": physical_robot_commands,
        "trace_events": len(events),
        "trace_sha256": hashlib.sha256(trace_bytes).hexdigest(),
        "skydive_called": False,
        "warning": "Contract audit only. local_deterministic is not Skydive quality or remote-latency evidence.",
    }
    out = Path("results") / "r32_current_input_backend_audit.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["pass"] else 1)
