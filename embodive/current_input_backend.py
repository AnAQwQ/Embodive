"""A history-free provider adapter used for local contract tests.

This backend consumes only the current :class:`ProviderRequest`. It is a
deterministic stand-in for a remote semantic provider, so its responses are
labelled ``local_deterministic`` and must never be reported as Skydive or model
quality evidence. It cannot create leases or joint commands.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

from .backend_mailbox import BackendBlocked, ProviderProposal, ProviderRequest, ProviderResponse


@dataclass(frozen=True, slots=True)
class CurrentInputBackend:
    """Select one target from the current provider view, with no replay state."""

    backend_kind: str = "local_deterministic"
    model: str = "current-input-selector"

    def __post_init__(self) -> None:
        if self.backend_kind != "local_deterministic" or not self.model:
            raise ValueError("current-input backend identity is fixed")

    def dispatch(self, call_id: str, request: ProviderRequest) -> ProviderResponse:
        tracks = request.provider_view.get("tracks", ())
        if not isinstance(tracks, (tuple, list)):
            raise BackendBlocked("provider tracks must be a sequence")
        candidates = []
        for track in tracks:
            if not isinstance(track, Mapping) or track.get("state") != "confirmed":
                continue
            track_id = track.get("track_id")
            hypothesis = track.get("hypothesis_digest")
            confidence = track.get("confidence")
            if (not isinstance(track_id, str) or not track_id.startswith("track:")
                    or not isinstance(hypothesis, str) or not hypothesis):
                continue
            try:
                score = float(confidence)
            except (TypeError, ValueError):
                continue
            if 0.0 <= score <= 1.0:
                candidates.append((score, track_id, hypothesis))
        if not candidates:
            raise BackendBlocked("current provider view has no confirmed target")
        score, track_id, hypothesis = max(candidates, key=lambda item: (item[0], item[1]))
        proposal = ProviderProposal(
            "pick", track_id, hypothesis,
            preconditions=("current_frame",), confidence=score,
        )
        return ProviderResponse(call_id, request.request_id, proposal,
                                request.enqueue_ns, bytes_received=0)

    def cancel(self, _call_id: str) -> None:
        return None
