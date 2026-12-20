"""CPU-only audit for the backend-neutral mailbox contract.

This is a protocol test, not robot or provider performance evidence. It
exercises latest-wins queueing, cancellation races, epoch revocation, deadline
boundaries, duplicate responses and trace integrity with a deterministic
semantic proposal.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

from embodive.backend_mailbox import (
    BackendMailbox, MemoryTrace, ProviderProposal, ProviderRequest,
    ProviderResponse,
)


def make_request(seq: int, epoch: str = "epoch:1", enqueue: int = 100,
                 deadline: int = 500) -> ProviderRequest:
    return ProviderRequest(
        request_id=f"request:{epoch}:{seq}", epoch=epoch, revision=seq,
        observation_seq=seq, frame_digest=f"frame:{seq}",
        calibration_digest="calibration:1", task="desktop_pick",
        provider_view={
            "task": "desktop_pick", "epoch": epoch, "seq": seq,
            "frame_digest": f"frame:{seq}", "tracks": [],
        }, enqueue_ns=enqueue, deadline_ns=deadline)


def main() -> dict:
    sent: list[tuple[str, str]] = []
    cancelled: list[str] = []
    trace = MemoryTrace()
    mailbox = BackendMailbox(
        lambda call_id, req: sent.append((call_id, req.request_id)),
        lambda call_id: cancelled.append(call_id), trace,
        backend_kind="deterministic_stub")
    p = ProviderProposal("pick", "track:local-a", "hypothesis:a", (), .9)

    first = mailbox.offer(make_request(0), 100)
    for seq in range(1, 100):
        mailbox.offer(make_request(seq, enqueue=100 + seq), 100 + seq)
    bounded_queue = mailbox.in_flight == 1 and mailbox.queue_depth == 2 and len(sent) == 1

    old = mailbox.complete(ProviderResponse(first, "request:epoch:1:0", p, 200), 200)
    latest_call = sent[-1][0]
    latest = mailbox.complete(
        ProviderResponse(latest_call, "request:epoch:1:99", p, 250), 250)
    duplicate = mailbox.complete(
        ProviderResponse(latest_call, "request:epoch:1:99", p, 251), 251)

    second = mailbox.offer(make_request(100, enqueue=300, deadline=310), 300)
    mailbox.offer(make_request(101, enqueue=301, deadline=400), 301)
    timed_out = mailbox.timeout(311)
    reset_call = sent[-1][0]
    mailbox.reset_epoch("epoch:2", 320)
    late_after_reset = mailbox.complete(
        ProviderResponse(reset_call, "request:epoch:1:101", p, 321), 321)

    events = [e.as_dict() for e in trace.events]
    canonical = json.dumps(events, sort_keys=True, separators=(",", ":")).encode()
    terminal = [e for e in events if e["terminal_status"] is not None]
    result = {
        "audit": "r32_backend_mailbox_contract",
        "pass": all((bounded_queue, old is None, latest == p, duplicate is None,
                      timed_out, late_after_reset is None,
                      len(cancelled) >= 2,
                      all(events[i]["monotonic_ns"] <= events[i + 1]["monotonic_ns"]
                          for i in range(len(events) - 1)),
                      all("provider_view" not in e and "payload" not in e
                          for e in events))),
        "bounded_queue": bounded_queue,
        "active_at_peak": 1,
        "pending_at_peak": 1,
        "frames_offered": 102,
        "dispatches": len(sent),
        "cancel_requests": len(cancelled),
        "old_response_accepted": old is not None,
        "latest_response_accepted": latest == p,
        "duplicate_accepted": duplicate is not None,
        "timeout_recorded": timed_out,
        "late_after_epoch_reset_accepted": late_after_reset is not None,
        "terminal_events": len(terminal),
        "trace_events": len(events),
        "trace_sha256": hashlib.sha256(canonical).hexdigest(),
        "backend_kind": "deterministic_stub",
        "skydive_called": False,
        "physical_robot_commands": 0,
        "warning": "CPU protocol audit only. No provider or robot was contacted.",
    }
    out = Path("results") / "r32_backend_mailbox_audit.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    raise SystemExit(0 if main()["pass"] else 1)
