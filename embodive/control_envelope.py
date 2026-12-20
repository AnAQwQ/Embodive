"""Provisional local joint envelope for short action chunks.

Values are simulation parameters until official G1 limits or measured actuator
data are loaded. The provider never supplies joint or torque commands.
"""
from __future__ import annotations
from dataclasses import dataclass
from typing import Mapping, Sequence, Tuple

@dataclass(frozen=True)
class JointEnvelope:
    names: Tuple[str, ...]
    q_min: Tuple[float, ...]
    q_max: Tuple[float, ...]
    max_step: Tuple[float, ...]
    max_velocity: float
    max_acceleration: float
    source: str = "provisional_simulation_envelope"

    def __post_init__(self) -> None:
        n=len(self.names)
        if n == 0 or any(len(x) != n for x in (self.q_min,self.q_max,self.max_step)):
            raise ValueError("joint envelope dimensions do not match")
        if any(lo >= hi or step <= 0 for lo,hi,step in zip(self.q_min,self.q_max,self.max_step)):
            raise ValueError("invalid joint limit")
        if self.max_velocity <= 0 or self.max_acceleration <= 0:
            raise ValueError("positive velocity and acceleration required")

    def bounded_targets(self, target: Mapping[str, float]) -> Tuple[float, ...]:
        if set(target) != set(self.names):
            raise ValueError("target joint set mismatch")
        return tuple(max(lo,min(hi,float(target[name])))
                     for name,lo,hi in zip(self.names,self.q_min,self.q_max))

    def interpolate(self, start: Mapping[str, float], target: Mapping[str, float], steps: int = 12):
        if steps < 1 or steps > 12:
            raise ValueError("chunk horizon must be 1..12")
        if set(start) != set(self.names):
            raise ValueError("start joint set mismatch")
        q0=tuple(float(start[n]) for n in self.names)
        q1=self.bounded_targets(target)
        out=[]
        for i in range(1,steps+1):
            row={}
            alpha=i/steps
            for j,n in enumerate(self.names):
                desired=q0[j]+alpha*(q1[j]-q0[j])
                delta=max(-self.max_step[j],min(self.max_step[j],desired-q0[j]))
                row[n]=q0[j]+delta
            out.append(row)
        return tuple(out)
