"""Local authorization envelope. Model output is a candidate only."""
from __future__ import annotations
from dataclasses import dataclass
from enum import Enum
from typing import Iterable
from embodive.temporal import Blocked,Session,Permit
class Hold(str,Enum):
    MISSING='missing';CONFLICT='conflict';REVOKED='revoked';STALE='stale';GEOMETRY='geometry';AMBIGUOUS='ambiguous'
@dataclass(frozen=True,slots=True)
class Candidate:
    epoch:str|None
    side:str|None
    color:str|None
    source:str
    generation:int
    revision:int
    expires:float
@dataclass(frozen=True,slots=True)
class LocalFacts:
    original_slots:tuple[int,...]
    retry_slots:tuple[int,...]
    same_identity:bool
    cancelled:bool
    geometry_ok:bool
    observed_at:float
    frame_age:float
    max_age:float=.151
    def validate(self):
        if self.cancelled:raise Blocked(Hold.REVOKED.value)
        if self.frame_age>self.max_age:raise Blocked(Hold.STALE.value)
        if not self.original_slots or not self.retry_slots:raise Blocked(Hold.AMBIGUOUS.value)
        if not self.same_identity:raise Blocked(Hold.CONFLICT.value)
        if not self.geometry_ok:raise Blocked(Hold.GEOMETRY.value)
@dataclass(frozen=True,slots=True)
class PermitEnvelope:
    candidate:Candidate
    generation:int
    revision:int
    issued_at:float
    expires:float
    rank:int
def authorize(candidates:Iterable[Candidate],facts:LocalFacts,*,generation,revision,now):
    facts.validate()
    valid=[]
    for c in candidates:
        if not isinstance(c,Candidate):continue
        if c.generation!=generation or c.revision!=revision or c.expires<=now:continue
        if c.epoch not in ('KEEP','RETRY') or c.side not in ('LEFT','RIGHT') or c.color not in ('RED','GREEN','BLUE','YELLOW'):continue
        valid.append(c)
    if len(valid)!=1:raise Blocked(Hold.CONFLICT.value if valid else Hold.MISSING.value)
    return PermitEnvelope(valid[0],generation,revision,now,min(valid[0].expires,now+2.),facts.retry_slots[0])
def revoke(env,*,generation,revision,now):
    if env.generation!=generation or env.revision!=revision or now>=env.expires:raise Blocked(Hold.STALE.value)
    raise Blocked(Hold.REVOKED.value)
