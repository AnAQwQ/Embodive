from __future__ import annotations
from dataclasses import dataclass, field
from hashlib import sha256
import json
from typing import Any, Iterable
class OperatorBlocked(ValueError): pass
def _digest(v: Any) -> str: return sha256(json.dumps(v, sort_keys=True, separators=(",", ":"), default=str).encode()).hexdigest()
@dataclass(frozen=True, slots=True)
class ObservationPacket:
    epoch: str; seq: int; capture_time: float; arrival_time: float; frame_digest: str; calibration_id: str; quality: float=1.0; source: str="local"; valid_until: float|None=None
    def __post_init__(self):
        if not self.epoch or not self.frame_digest or not self.calibration_id or self.seq < 0 or self.capture_time < 0 or self.arrival_time < 0 or not 0 <= self.quality <= 1: raise OperatorBlocked("invalid observation")
        if self.valid_until is not None and self.valid_until < self.capture_time: raise OperatorBlocked("observation expiry precedes capture")
    def fresh(self, now): return self.valid_until is None or now <= self.valid_until
@dataclass(frozen=True, slots=True)
class BaselineSnapshot:
    packet: ObservationPacket; tracks: tuple[str,...]; complete: bool=True; kind: str="baseline"; digest: str=field(init=False)
    def __post_init__(self):
        if not self.complete or not self.tracks or len(set(self.tracks)) != len(self.tracks) or any(not x.startswith("track:") for x in self.tracks): raise OperatorBlocked("invalid baseline")
        object.__setattr__(self,"digest",_digest((self.packet.epoch,self.packet.seq,self.packet.frame_digest,self.packet.calibration_id,self.tracks,self.kind)))
class BeliefState:
    def __init__(self, epoch, baseline=None):
        if not epoch or baseline is not None and baseline.packet.epoch != epoch: raise OperatorBlocked("invalid belief epoch")
        self.epoch=epoch; self.revision=0; self._baseline=baseline; self._observation=None; self._hypotheses=()
    @property
    def baseline(self): return self._baseline
    @property
    def observation(self): return self._observation
    @property
    def hypotheses(self): return self._hypotheses
    @property
    def hypothesis_digest(self): return _digest([sorted(x) for x in self._hypotheses])
    def observe(self, packet, candidates: Iterable[Iterable[str]]):
        if packet.epoch != self.epoch or self._observation is not None and packet.seq <= self._observation.seq: raise OperatorBlocked("stale observation")
        h=tuple(frozenset(x) for x in candidates)
        if not h or any(not x for x in h) or any(any(not y.startswith("track:") for y in x) for x in h): raise OperatorBlocked("invalid hypotheses")
        self._observation=packet; self._hypotheses=h; self.revision+=1
    def shared_target(self):
        if not self._hypotheses: raise OperatorBlocked("no hypothesis")
        s=set.intersection(*(set(x) for x in self._hypotheses))
        if len(s)!=1 or any(x != s for x in self._hypotheses): raise OperatorBlocked("identity is ambiguous")
        return next(iter(s))
@dataclass(frozen=True, slots=True)
class ActionChunk:
    skill_id: str; args: tuple[tuple[str,Any],...]; epoch: str; issued_seq: int; expires_at: float; preconditions: tuple[str,...]=(); interruptible: bool=True
    def __post_init__(self):
        if not self.skill_id or self.issued_seq < 0 or self.expires_at < 0 or any(x in self.skill_id.lower() for x in ("raw_script","joint_torque","shell","python")) or not self.interruptible: raise OperatorBlocked("invalid action chunk")
    def active(self, now): return now < self.expires_at
@dataclass(frozen=True, slots=True)
class FailureEvent:
    epoch: str; seq: int; stage: str; reason: str; evidence_digest: str; action_digest: str; outcome: str; known: tuple[str,...]=()
    def __post_init__(self):
        if self.stage not in {"perception","authorization","execution","verification","transport"} or not self.epoch or self.seq < 0 or not self.reason: raise OperatorBlocked("invalid failure event")
class ExperienceLedger:
    def __init__(self): self._events=[]
    @property
    def events(self): return tuple(self._events)
    def append(self,event):
        if self._events and event.epoch == self._events[-1].epoch and event.seq < self._events[-1].seq: raise OperatorBlocked("non-monotonic failure")
        self._events.append(event)
    def promote(self,*args,**kwargs): raise OperatorBlocked("promotion requires offline evaluation")