"""Request-scoped, controlled raw-media handoff for provider backends.

Provider JSON carries only a capability descriptor. RGB-D bytes stay in this
local broker, are bound to one request/audience/frame, expire against a
monotonic clock, and are consumed atomically as one bundle. There is no
filesystem path, simulator handle, or robot authority in this module.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from hashlib import sha256
import secrets
from threading import Lock
from typing import Any, Mapping


class MediaAccessError(ValueError):
    """Raised when a media capability is invalid, stale or already consumed."""


_ALLOWED = {"rgb": {"rgb8", "rgba8"}, "depth": {"f32le"}}


@dataclass(frozen=True, slots=True)
class MediaGrant:
    token: str
    request_id: str
    audience: str
    frame_digest: str
    descriptors: tuple[tuple[str, Mapping[str, Any]], ...]
    issued_ns: int
    expires_ns: int
    one_shot: bool = True

    def __post_init__(self) -> None:
        if not self.token.startswith("media:") or len(self.token) < 24:
            raise MediaAccessError("media token must be opaque")
        if not self.request_id or not self.audience or not self.frame_digest:
            raise MediaAccessError("incomplete media grant identity")
        if self.issued_ns < 0 or self.expires_ns <= self.issued_ns:
            raise MediaAccessError("invalid media lifetime")
        if not self.one_shot or not self.descriptors:
            raise MediaAccessError("provider grants must be one-shot bundles")
        modalities = set()
        for modality, descriptor in self.descriptors:
            if modality not in _ALLOWED or modality in modalities:
                raise MediaAccessError("unsupported or duplicate media modality")
            modalities.add(modality)
            if descriptor.get("encoding") not in _ALLOWED[modality]:
                raise MediaAccessError("unsupported media encoding")
            if int(descriptor.get("byte_count", -1)) < 0:
                raise MediaAccessError("invalid media byte count")

    def as_dict(self) -> dict[str, Any]:
        return {"token": self.token, "request_id": self.request_id,
                "audience": self.audience, "frame_digest": self.frame_digest,
                "modalities": {k: dict(v) for k, v in self.descriptors},
                "issued_ns": self.issued_ns, "expires_ns": self.expires_ns,
                "one_shot": True}


class MediaChannel:
    """Bounded in-memory broker with atomic bundle consume and revocation."""

    def __init__(self, *, max_grants: int = 128, max_tombstones: int = 1024,
                 max_bundle_bytes: int = 16 * 1024 * 1024) -> None:
        if max_grants <= 0 or max_tombstones <= 0 or max_bundle_bytes <= 0:
            raise MediaAccessError("invalid media broker limits")
        self.max_grants = max_grants
        self.max_bundle_bytes = max_bundle_bytes
        self._items: dict[str, tuple[MediaGrant, dict[str, bytes]]] = {}
        self._tombstones: deque[str] = deque(maxlen=max_tombstones)
        self._lock = Lock()

    def publish_bundle(self, *, request_id: str, audience: str,
                       frame_digest: str, items: Mapping[str, Mapping[str, Any]],
                       now_ns: int, ttl_ns: int,
                       max_bytes: int | None = None) -> MediaGrant:
        if not request_id or not audience or not frame_digest or now_ns < 0 or ttl_ns <= 0:
            raise MediaAccessError("invalid media grant identity or lifetime")
        if set(items) != {"rgb", "depth"}:
            raise MediaAccessError("RGB-D must be issued as one bundle")
        cap = self.max_bundle_bytes if max_bytes is None else min(max_bytes, self.max_bundle_bytes)
        blobs: dict[str, bytes] = {}
        descriptors: list[tuple[str, Mapping[str, Any]]] = []
        total = 0
        for modality in ("rgb", "depth"):
            item = items[modality]
            encoding = item.get("encoding")
            if encoding not in _ALLOWED[modality]:
                raise MediaAccessError("unsupported media encoding")
            payload = item.get("payload")
            if not isinstance(payload, (bytes, bytearray, memoryview)):
                raise MediaAccessError("media payload must be bytes")
            data = bytes(payload)
            total += len(data)
            if total > cap:
                raise MediaAccessError("media bundle exceeds byte limit")
            shape = tuple(int(x) for x in item.get("shape", ()))
            dtype = str(item.get("dtype", ""))
            if not shape or not dtype:
                raise MediaAccessError("media shape and dtype are required")
            blobs[modality] = data
            descriptors.append((modality, {"shape": list(shape), "dtype": dtype,
                                            "encoding": encoding,
                                            "sha256": sha256(data).hexdigest(),
                                            "byte_count": len(data)}))
        with self._lock:
            self._purge_locked(now_ns)
            if len(self._items) >= self.max_grants:
                raise MediaAccessError("media broker grant limit reached")
            grant = MediaGrant(token="media:" + secrets.token_urlsafe(18),
                request_id=request_id, audience=audience, frame_digest=frame_digest,
                descriptors=tuple(descriptors), issued_ns=now_ns,
                expires_ns=now_ns + ttl_ns)
            self._items[grant.token] = (grant, blobs)
            return grant

    def describe(self, token: str, now_ns: int) -> MediaGrant:
        with self._lock:
            grant, _ = self._lookup_locked(token, now_ns)
            return grant

    def fetch_bundle(self, token: str, *, request_id: str, audience: str,
                     frame_digest: str, now_ns: int,
                     expected_digests: Mapping[str, str]) -> dict[str, bytes]:
        """Validate and consume a grant atomically. No partial bundle fetches."""
        with self._lock:
            grant, blobs = self._lookup_locked(token, now_ns)
            if (grant.request_id != request_id or grant.audience != audience
                    or grant.frame_digest != frame_digest):
                raise MediaAccessError("media grant binding mismatch")
            expected = dict(expected_digests)
            actual = {k: dict(v)["sha256"] for k, v in grant.descriptors}
            if expected != actual:
                raise MediaAccessError("media digest mismatch")
            self._items.pop(token, None)
            self._tombstones.append(token)
            return dict(blobs)

    def revoke(self, token: str) -> None:
        with self._lock:
            if token in self._items:
                self._items.pop(token, None)
                self._tombstones.append(token)

    def discard_expired(self, now_ns: int) -> int:
        with self._lock:
            return self._purge_locked(now_ns)

    def _lookup_locked(self, token: str, now_ns: int) -> tuple[MediaGrant, dict[str, bytes]]:
        if not isinstance(token, str) or not token.startswith("media:"):
            raise MediaAccessError("invalid media token")
        if token in self._tombstones:
            raise MediaAccessError("media reference already consumed or revoked")
        item = self._items.get(token)
        if item is None:
            raise MediaAccessError("unknown or expired media reference")
        grant, blobs = item
        if now_ns >= grant.expires_ns:
            self._items.pop(token, None)
            self._tombstones.append(token)
            raise MediaAccessError("media reference expired")
        return grant, blobs

    def _purge_locked(self, now_ns: int) -> int:
        expired = [token for token, (grant, _) in self._items.items()
                   if now_ns >= grant.expires_ns]
        for token in expired:
            self._items.pop(token, None)
            self._tombstones.append(token)
        return len(expired)
