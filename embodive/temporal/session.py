"""Safety boundary for asynchronous simulation. The only transmitting code is supplied by the caller.

An identifier binds a single answer. The local loop remains the sole writer of
motion state. Publish simulator commands in the same serialized control tick
as depart/close, with faults, reset, revisions and observations processed first.
"""
from __future__ import annotations

import secrets
import time
from dataclasses import dataclass
from threading import RLock
from typing import Protocol

from .association import Blocked, Bounds, Frame, Goal, History, check, finite


class Interpreter(Protocol):
    def interpret(self, text: str, *, deadline: float) -> str:
        """Return a complete KEEP/RETRY decision or WAIT. No motion or network authority implied."""


@dataclass(frozen=True, slots=True)
class Request:
    nonce: str
    generation: int
    revision: int
    text: str
    issued: float
    expires: float


@dataclass(frozen=True, slots=True)
class Permit:
    generation: int
    revision: int
    sample: int
    at: float
    rank: int
    xy: tuple[float, float]
    expires: float


class Session:
    """One decision and one grasp in a stationary-support fixture.

    Camera time is explicitly passed in the simulator clock domain. Deadlines
    for model answers and command lifetimes use the injected monotonic clock.
    An expiry never reissues the request. A new instruction invalidates any
    earlier uncommitted motion, even if its text matches a previous version.
    """

    def __init__(self, bounds=Bounds(), *, clock=time.monotonic):
        self._lock = RLock()
        self._bounds = bounds
        self._clock = clock
        self._generation = 0
        self._committed = False
        self._last_now = None
        self._departed_at = None
        self.reset()

    def _time(self):
        now = self._clock()
        if not finite(now) or (self._last_now is not None and now < self._last_now):
            self._invalidate()
            raise Blocked("clock")
        self._last_now = now
        return now

    def _drop(self):
        self._outstanding = self._parsed = self._permit = self._travel = None
        self._departed_at = None

    def _invalidate(self):
        self._drop()
        self._fault = True

    def reset(self):
        """New simulation epoch. A committed hand must be handled locally first."""
        with self._lock:
            check(not self._committed, "local_recovery_required")
            self._drop()
            self._generation += 1
            self._revision = 0
            self._history = History(self._bounds)
            self._previous = None
            self._fresh_after = 0
            self._fault = False

    @property
    def revision(self):
        with self._lock:
            return self._revision

    @property
    def committed(self):
        with self._lock:
            return self._committed

    def fault(self):
        with self._lock:
            self._invalidate()

    def cancel(self):
        """Cancel even a consumed answer. Never open a loaded gripper."""
        with self._lock:
            self._drop()
            self._revision += 1
            return "local_recovery_required" if self._committed else "cancelled"

    def observe(self, at, points, *, hidden_to=None, retry=False):
        """An invalid packet retires its entire history, including any outstanding proposal."""
        with self._lock:
            try:
                self.receive_frame(Frame(at, points, hidden_to), retry=retry)
            except Exception:
                self._invalidate()
                raise

    def receive_frame(self, frame: Frame, *, retry=False):
        """Feed frames even while an interpreter is busy. Gaps must be explicit."""
        with self._lock:
            check(not self._fault and not self._committed, "session_unavailable")
            try:
                check(type(retry) is bool, "retry")
                self._previous = self._history.last
                self._history.observe(frame)
                if retry:
                    self._history.bind_retry(frame.at)
                # Any observation after dispatch invalidates the parked-cell plan.
                # The simulator must replan before descent if the view changes.
                self._permit = self._travel = None
            except Exception:
                self._invalidate()
                raise

    def begin(self, text, *, ttl=25.0):
        """Receipt of a replacement supersedes the previous request before validation."""
        with self._lock:
            self.cancel()
            check(not self._fault and not self._committed, "session_unavailable")
            check(type(text) is str and 0 < len(text) <= 1024 and text.strip()
                  and text.isprintable(), "instruction")
            check(finite(ttl) and 0 < ttl <= 25., "ttl")
            now = self._time()
            check(finite(now + ttl), "clock")
            self._fresh_after = self._history.sequence
            self._outstanding = Request(secrets.token_hex(16), self._generation,
                                        self._revision, text, now, now + ttl)
            return self._outstanding

    def poll(self):
        """Called every control tick, independently of a blocked provider."""
        with self._lock:
            now = self._time()
            if self._outstanding and now >= self._outstanding.expires:
                self._drop()
                return "expired_reply"
            if self._parsed and now >= self._parsed[0].expires:
                self._drop()
                return "expired_goal"
            if self._travel and now >= self._travel.expires:
                self._drop()
                return "expired_motion"
            return "fault" if self._fault else "ok"

    def answer(self, request, reply, *, local_check=None):
        """Consume a first reply before parsing. A separate local veto can only restrict it."""
        with self._lock:
            check(type(request) is Request and request is self._outstanding, "stale_request")
            self._outstanding = None
            check(self._time() < request.expires, "expired_reply")
        # A validator cannot block the control thread or hold off a cancellation.
        goal = Goal.parse(reply)
        if local_check is not None:
            check(local_check(request.text, goal) is True, "local_veto")
        with self._lock:
            check(not self._fault and request.revision == self._revision
                  and request.generation == self._generation, "revoked")
            check(self._time() < request.expires, "expired_reply")
            self._parsed = (request, goal)
            return goal

    def _live(self):
        check(self.poll() == "ok" and not self._fault and not self._committed, "inactive")
        check(self._parsed is not None, "no_decision")
        return self._parsed

    def propose(self, at, *, reachable=(0, 1, 2), parked=False, settle_slack=.0032):
        """Require fresh, stable observations plus the fixture's parked interlock."""
        with self._lock:
            request, goal = self._live()
            check(self._permit is None and self._travel is None, "busy")
            check(parked is True, "not_parked")
            check(finite(settle_slack) and 0 <= settle_slack <= self._bounds.pair_slack,
                  "settle_threshold")
            check(type(reachable) is tuple and all(type(k) is int and k in (0, 1, 2)
                                                    for k in reachable), "reachable")
            h = self._history
            candidates = h.resolve(goal, at)
            check(candidates, "ambiguous")
            check(h.sequence >= self._fresh_after + 2, "fresh_pair")
            a, b = self._previous, h.last
            check(a is not None and a.hidden_to is None and a.at >= h.retry.at
                  and .05 - 1.e-8 <= b.at - a.at <= .101, "fresh_pair")
            for p, q in zip(a.points, b.points):
                check((p[0] - q[0])**2 + (p[1] - q[1])**2 <= settle_slack**2,
                      "not_settled")
            feasible = [k for k in candidates if k in reachable]
            check(feasible, "unreachable")
            k = feasible[0]
            self._permit = Permit(self._generation, self._revision, h.sequence,
                                  b.at, k, b.points[k], min(request.expires, self._time() + 2.))
            return self._permit

    def depart(self, token, at):
        with self._lock:
            check(type(token) is Permit and token is self._permit, "stale_permit")
            self._permit = None
            self._live()
            check(finite(at) and 0 <= at - token.at <= self._bounds.fresh_s
                  and self._time() < token.expires, "departure_deadline")
            self._travel = token
            self._departed_at = at
            return token.xy

    def close(self, token, at, *, parked=False):
        """Consume the last authorization. A simulator must supply its own contact checks."""
        with self._lock:
            check(type(token) is Permit and token is self._travel, "revoked")
            self._travel = None
            self._live()
            check(token.revision == self._revision and token.generation == self._generation
                  and token.sample == self._history.sequence, "changed")
            check(parked is True and finite(at) and self._departed_at <= at
                  and 0 <= at - token.at <= 1.80
                  and self._time() < token.expires, "close_interlock")
            self._drop()
            self._committed = True
            return "close"

    def confirm_release(self, *, supported_and_released):
        """Only the local simulator may report a completed place or controlled recovery."""
        with self._lock:
            check(self._committed and supported_and_released is True, "local_recovery_required")
            self._committed = False
            self.reset()
