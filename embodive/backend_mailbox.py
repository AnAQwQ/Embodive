"""Backend-neutral request mailbox and append-only provider trace.

The mailbox is deliberately transport agnostic. A provider can be Skydive,
another hosted model, a local VLA, or a deterministic test double. It may
propose a registered semantic skill, but it never owns epoch, calibration,
expiry, identity authority, or robot commands.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from hashlib import sha256
import json
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Protocol

from .perception_contract import assert_no_truth


_FORBIDDEN_PROPOSAL_KEYS = {
    "joint", "joints", "torque", "torques", "velocity", "velocities",
    "raw_script", "shell", "python", "command", "commands", "servo",
    "emergency_stop", "collision_guard", "truth", "sim_pose", "usd_path",
}


def _sha(value: Any) -> str:
    return sha256(json.dumps(value, sort_keys=True, separators=(",", ":"),
                   ensure_ascii=True, default=str).encode("utf-8")).hexdigest()


class BackendBlocked(ValueError):
    """Raised when a provider boundary invariant is violated."""


@dataclass(frozen=True, slots=True)
class BackendCapabilities:
    """Negotiated, non-authoritative backend metadata."""

    backend_kind: str
    model: str
    schema: str = "semantic-skill-v1"
    supports_cancel: bool = True
    max_in_flight: int = 1

    def __post_init__(self) -> None:
        if not self.backend_kind or not self.model or not self.schema:
            raise BackendBlocked("incomplete backend capabilities")
        if self.max_in_flight != 1:
            raise BackendBlocked("local authority requires one in-flight call")


@dataclass(frozen=True, slots=True)
class ProviderProposal:
    """The only semantic object a provider may return.

    Expiry, epoch, calibration and target authority remain local. The provider
    can name a registered skill and an opaque local track hypothesis only.
    """

    skill_id: str
    target_track: str
    target_hypothesis_digest: str
    preconditions: tuple[str, ...] = ()
    confidence: float = 0.0
    args: tuple[tuple[str, str | float | int | bool], ...] = ()

    def __post_init__(self) -> None:
        if not self.skill_id or not self.target_track.startswith("track:"):
            raise BackendBlocked("proposal must name a registered skill and local track")
        if any(token in self.skill_id.lower() for token in _FORBIDDEN_PROPOSAL_KEYS):
            raise BackendBlocked("provider proposal contains a low-level authority token")
        if not self.target_hypothesis_digest:
            raise BackendBlocked("proposal missing target hypothesis")
        if not 0.0 <= self.confidence <= 1.0:
            raise BackendBlocked("proposal confidence out of range")
        for name, value in self.args:
            if not name or name.lower() in _FORBIDDEN_PROPOSAL_KEYS:
                raise BackendBlocked("proposal argument has forbidden authority")
            if not isinstance(value, (str, int, float, bool)):
                raise BackendBlocked("proposal arguments must be scalar")


@dataclass(frozen=True, slots=True)
class ProviderRequest:
    request_id: str
    epoch: str
    revision: int
    observation_seq: int
    frame_digest: str
    calibration_digest: str
    task: str
    provider_view: Mapping[str, Any]
    enqueue_ns: int
    deadline_ns: int
    capture_ns: int | None = None
    provider_view_digest: str = field(init=False)

    def __post_init__(self) -> None:
        if not self.request_id or not self.epoch or not self.frame_digest:
            raise BackendBlocked("incomplete provider request identity")
        if self.revision < 0 or self.observation_seq < 0:
            raise BackendBlocked("negative request revision")
        if self.deadline_ns < self.enqueue_ns:
            raise BackendBlocked("deadline precedes enqueue")
        if self.capture_ns is not None and self.capture_ns > self.enqueue_ns:
            raise BackendBlocked("capture occurs after enqueue")
        if not isinstance(self.provider_view, Mapping):
            raise BackendBlocked("provider view must be a mapping")
        assert_no_truth(self.provider_view)
        object.__setattr__(self, "provider_view_digest", _sha(self.provider_view))


@dataclass(frozen=True, slots=True)
class ProviderResponse:
    call_id: str
    request_id: str
    proposal: ProviderProposal
    received_ns: int
    bytes_received: int = 0

    def __post_init__(self) -> None:
        if not self.call_id or not self.request_id or self.received_ns < 0:
            raise BackendBlocked("incomplete provider response")
        if self.bytes_received < 0:
            raise BackendBlocked("negative response size")


@dataclass(frozen=True, slots=True)
class ProviderTraceEvent:
    event_index: int
    event: str
    monotonic_ns: int
    call_id: str
    request_id: str
    epoch: str
    observation_seq: int
    frame_digest: str
    provider_view_digest: str
    queue_depth: int
    frame_age_ns: Optional[int] = None
    capture_time_ns: Optional[int] = None
    deadline_ns: Optional[int] = None
    terminal_status: Optional[str] = None
    reason: Optional[str] = None
    bytes_received: int = 0
    backend_kind: str = "stub"
    capability: str = "semantic-skill-v1"
    schema_hash: str = ""

    def __post_init__(self) -> None:
        if self.monotonic_ns < 0 or self.observation_seq < 0 or self.queue_depth < 0:
            raise BackendBlocked("invalid trace clock or queue depth")
        if self.event_index < -1:
            raise BackendBlocked("invalid trace event index")
        if self.frame_age_ns is not None and self.frame_age_ns < 0:
            raise BackendBlocked("negative frame age")
        if self.bytes_received < 0:
            raise BackendBlocked("negative trace byte count")

    def as_dict(self) -> dict[str, Any]:
        return {k: getattr(self, k) for k in self.__dataclass_fields__}


class TraceSink(Protocol):
    def append(self, event: ProviderTraceEvent) -> None: ...


class MemoryTrace:
    """Small append-only sink used by tests and deterministic dry runs."""

    def __init__(self) -> None:
        self.events: list[ProviderTraceEvent] = []

    def append(self, event: ProviderTraceEvent) -> None:
        if self.events and event.monotonic_ns < self.events[-1].monotonic_ns:
            raise BackendBlocked("trace time moved backwards")
        if event.event_index not in (-1, len(self.events)):
            raise BackendBlocked("trace event index is not append-only")
        self.events.append(replace(event, event_index=len(self.events)))

    def write_jsonl(self, path: str | Path) -> None:
        Path(path).write_text("".join(json.dumps(e.as_dict(), sort_keys=True) + "\n"
                                         for e in self.events), encoding="utf-8")


@dataclass(frozen=True, slots=True)
class ReplayPlan:
    """Deterministic fault schedule for a provider-neutral replay backend."""

    delay_ns: int = 50
    drop: bool = False
    duplicate: bool = False
    cancel_ack: bool = False

    def __post_init__(self) -> None:
        if self.delay_ns < 0:
            raise BackendBlocked("negative replay delay")


class ReplayBackend:
    """A tiny asynchronous backend used only for protocol tests.

    It never reads simulator truth and never emits joint-level commands. The
    schedule is keyed by local observation sequence, making delay, drop,
    duplicate and cancellation races reproducible without a network.
    """

    def __init__(self, plans: Mapping[int, ReplayPlan] | None = None,
                 proposal: ProviderProposal | None = None) -> None:
        self.plans = dict(plans or {})
        self.proposal = proposal or ProviderProposal(
            "pick", "track:replay", "hypothesis:replay", confidence=.9)
        self.pending: dict[str, tuple[ProviderRequest, ReplayPlan]] = {}
        self.cancelled: list[str] = []

    def dispatch(self, call_id: str, request: ProviderRequest) -> None:
        self.pending[call_id] = (request, self.plans.get(request.observation_seq, ReplayPlan()))

    def cancel(self, call_id: str) -> None:
        self.cancelled.append(call_id)
        item = self.pending.get(call_id)
        if item is not None and item[1].cancel_ack:
            self.pending.pop(call_id, None)

    def poll(self, now_ns: int) -> list[ProviderResponse]:
        responses: list[ProviderResponse] = []
        for call_id, (request, plan) in list(self.pending.items()):
            if now_ns < request.enqueue_ns + plan.delay_ns:
                continue
            self.pending.pop(call_id, None)
            if plan.drop:
                continue
            response = ProviderResponse(call_id, request.request_id, self.proposal,
                                        now_ns, bytes_received=0)
            responses.append(response)
            if plan.duplicate:
                responses.append(response)
        return responses


def derive_trace_metrics(events: list[ProviderTraceEvent] | tuple[ProviderTraceEvent, ...]) -> list[dict[str, Any]]:
    """Derive local latency fields from monotonic trace events.

    Missing dispatch or terminal events remain explicit as ``None``. A missing
    provider answer is never silently converted into a successful latency.
    """
    grouped: dict[str, list[ProviderTraceEvent]] = {}
    for event in events:
        grouped.setdefault(event.request_id, []).append(event)
    metrics: list[dict[str, Any]] = []
    for request_id, group in grouped.items():
        queued = next((e.monotonic_ns for e in group if e.event == "queued"), None)
        dispatched = next((e.monotonic_ns for e in group if e.event == "dispatched"), None)
        terminal = next((e for e in group if e.terminal_status is not None), None)
        queue_wait = None if queued is None or dispatched is None else dispatched - queued
        provider_time = None if dispatched is None or terminal is None else terminal.monotonic_ns - dispatched
        end_to_end = None if queued is None or terminal is None else terminal.monotonic_ns - queued
        metrics.append({
            "request_id": request_id,
            "queue_wait_ns": queue_wait,
            "provider_time_ns": provider_time,
            "end_to_end_ns": end_to_end,
            "terminal_status": None if terminal is None else terminal.terminal_status,
            "terminal_reason": None if terminal is None else terminal.reason,
        })
    return metrics


@dataclass
class _Call:
    call_id: str
    request: ProviderRequest
    dispatched_ns: int
    cancel_requested: bool = False


class BackendMailbox:
    """One in-flight call plus one latest pending request.

    Cancellation is best effort. Until the active provider call reports a
    terminal response or timeout, no newer call is dispatched. This prevents a
    slow or non-cancellable backend from creating hidden concurrency.
    """

    def __init__(self, dispatch: Callable[[str, ProviderRequest], None],
                 cancel: Callable[[str], None] | None = None,
                 trace: TraceSink | None = None, backend_kind: str = "stub",
                 schema_hash: str = "", capabilities: BackendCapabilities | None = None) -> None:
        self._dispatch = dispatch
        self._cancel = cancel or (lambda _call_id: None)
        self.trace = trace or MemoryTrace()
        self.capabilities = capabilities or BackendCapabilities(backend_kind, "unspecified",
                                                                 schema="semantic-skill-v1")
        self.backend_kind = self.capabilities.backend_kind
        self.schema_hash = schema_hash or _sha({"request": ProviderRequest.__name__,
                                                "proposal": ProviderProposal.__name__})
        self.epoch: str | None = None
        self.active: _Call | None = None
        self.pending: ProviderRequest | None = None
        self._terminal: dict[str, ProviderRequest] = {}
        self._counter = 0
        self._last_observation_seq = -1

    @property
    def in_flight(self) -> int:
        return int(self.active is not None)

    @property
    def queue_depth(self) -> int:
        return int(self.active is not None) + int(self.pending is not None)

    def _emit(self, event: str, now_ns: int, request: ProviderRequest,
              call_id: str = "", *, status: str | None = None,
              reason: str | None = None, bytes_received: int = 0) -> None:
        frame_age = max(0, now_ns - request.enqueue_ns)
        self.trace.append(ProviderTraceEvent(
            event_index=-1, event=event, monotonic_ns=now_ns, call_id=call_id,
            request_id=request.request_id, epoch=request.epoch,
            observation_seq=request.observation_seq, frame_digest=request.frame_digest,
            provider_view_digest=request.provider_view_digest,
            queue_depth=self.queue_depth, frame_age_ns=frame_age,
            capture_time_ns=request.capture_ns, deadline_ns=request.deadline_ns,
            terminal_status=status, reason=reason,
            bytes_received=bytes_received, backend_kind=self.backend_kind,
            schema_hash=self.schema_hash))

    def _next_call_id(self) -> str:
        self._counter += 1
        return f"call:{self._counter}"

    def _dispatch_pending(self, now_ns: int) -> str | None:
        request = self.pending
        self.pending = None
        if request is None:
            return None
        if now_ns > request.deadline_ns:
            self._emit("expired_before_send", now_ns, request,
                       status="expired", reason="queue_budget_exhausted")
            return None
        call_id = self._next_call_id()
        self.active = _Call(call_id, request, now_ns)
        self._emit("dispatched", now_ns, request, call_id)
        self._dispatch(call_id, request)
        return call_id

    def offer(self, request: ProviderRequest, now_ns: int) -> str | None:
        """Offer a frame. Returns the new call id only if dispatched now."""
        if now_ns < request.enqueue_ns:
            raise BackendBlocked("local clock precedes request enqueue")
        if self.epoch is None:
            self.epoch = request.epoch
        if request.epoch != self.epoch:
            self.reset_epoch(request.epoch, now_ns)
        if request.observation_seq <= self._last_observation_seq:
            self._emit("dropped", now_ns, request, status="stale",
                       reason="non_monotonic_observation")
            return None
        self._last_observation_seq = request.observation_seq
        self._emit("queued", now_ns, request)
        if self.active is None:
            self.pending = request
            return self._dispatch_pending(now_ns)
        if self.pending is not None:
            old = self.pending
            self._emit("dropped", now_ns, old, status="superseded",
                       reason="latest_wins_pending")
        self.pending = request
        if not self.active.cancel_requested:
            self.active.cancel_requested = True
            self._emit("cancel_requested", now_ns, self.active.request,
                       self.active.call_id, reason="newer_observation")
            self._cancel(self.active.call_id)
        return None

    def complete(self, response: ProviderResponse, now_ns: int) -> ProviderProposal | None:
        """Handle one provider response. Only the first valid active answer wins."""
        call = self.active
        if response.call_id in self._terminal:
            self._emit("duplicate", now_ns, self._terminal[response.call_id],
                       response.call_id, status="discarded",
                       reason="duplicate_call_id", bytes_received=response.bytes_received)
            return None
        if call is None or response.call_id != call.call_id:
            if call is not None:
                self._terminal[response.call_id] = call.request
            if call is not None:
                self._emit("discarded", now_ns, call.request, response.call_id,
                           status="stale", reason="unknown_or_foreign_call",
                           bytes_received=response.bytes_received)
            return None
        request = call.request
        self._terminal[call.call_id] = call.request
        if response.request_id != request.request_id:
            self._finish_active(now_ns, "discarded", "request_id_mismatch",
                                bytes_received=response.bytes_received)
            return None
        if now_ns > request.deadline_ns:
            self._finish_active(now_ns, "discarded", "deadline_expired",
                                bytes_received=response.bytes_received)
            return None
        if call.cancel_requested:
            self._finish_active(now_ns, "discarded", "superseded_response",
                                bytes_received=response.bytes_received)
            return None
        proposal = response.proposal
        self._finish_active(now_ns, "accepted", "first_valid_response",
                            bytes_received=response.bytes_received)
        return proposal

    def timeout(self, now_ns: int) -> bool:
        """Expire the active call if its local deadline has passed."""
        if self.active is None or now_ns <= self.active.request.deadline_ns:
            return False
        call_id = self.active.call_id
        request = self.active.request
        self._terminal[call_id] = request
        self._emit("timeout", now_ns, request, call_id, status="timeout",
                   reason="local_deadline")
        self.active = None
        self._dispatch_pending(now_ns)
        return True

    def reset_epoch(self, epoch: str, now_ns: int) -> None:
        """Revoke all calls from an old scene epoch."""
        if self.active is not None:
            call = self.active
            self._terminal[call.call_id] = call.request
            self._emit("cancelled", now_ns, call.request, call.call_id,
                       status="epoch_reset", reason="epoch_changed")
            self._cancel(call.call_id)
        if self.pending is not None:
            self._emit("dropped", now_ns, self.pending, status="epoch_reset",
                       reason="epoch_changed")
        self.active = None
        self.pending = None
        self.epoch = epoch
        self._last_observation_seq = -1

    def _finish_active(self, now_ns: int, event: str, reason: str,
                       *, bytes_received: int = 0) -> None:
        call = self.active
        if call is None:
            return
        status = "accepted" if event == "accepted" else "discarded"
        self._emit(event, now_ns, call.request, call.call_id, status=status,
                   reason=reason, bytes_received=bytes_received)
        self.active = None
        self._dispatch_pending(now_ns)
