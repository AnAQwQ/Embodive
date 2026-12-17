"""A one-shot task interface for simulation. No network, actuators or model calls.

A transport sends only the 'instruction' string and 'rgb' bytes. It associates
the first text response with a request ID locally. Outputs are intents that
still require a planner, updated observations and simulation checks.
"""
from dataclasses import dataclass
from pathlib import Path
from threading import Lock
import hashlib
import json
import math
import secrets
import time

from PIL import Image
from experiments.g1.g1_bins import mapping
from experiments.cloud import parse_partition, parse_point

WINDOW = 25.
ROOT = Path(__file__).resolve().parents[1]
ERRORS = ("invalid_observation","busy","stale_request","expired","invalid_first_answer","view_changed")


def describe():
    """Public capability manifest. No object classes, coordinates or answer keys."""
    return {
        "scope":"simulation","transport":"single RGB frame and one text reply",
        "size":[1280,720],"deadline_seconds":WINDOW,"max_answers":1,"errors":list(ERRORS),
        "g1":{
            "camera":"calibrated external oblique","input_size":[960,540],
            "answer":"ij|k|l","objects":"1..4 from left to right, each exactly once",
            "slot_order":["A center","B left","C right"],"counts":[2,1,1]},
        "point":{
            "camera":"X5 head","input_size":[640,480],"answer":"X,Y",
            "units":"integers 0..999 inclusive on each axis",
            "origin":"top left","axes":["right","down"]}}


def digest(data):
    return hashlib.sha256(data).hexdigest()


class Rejected(ValueError):
    """Stable error codes for control flow. No raw response retained."""


@dataclass(frozen=True)
class Request:
    request_id: str
    generation: int
    mode: str
    instruction: str
    original_size: tuple
    source_rgb_sha256: str
    rgb_sha256: str
    expires: float

    def payload(self,rgb):
        """Return only visible task information and verified display pixels."""
        if type(rgb) is not bytes or digest(rgb)!=self.rgb_sha256:
            raise Rejected("view_changed")
        return self.instruction,rgb


@dataclass(frozen=True)
class Intent:
    request: Request
    decision: str | tuple
    destinations: tuple = ()
    point: tuple | None = None


class AgentPort:
    """Call reset whenever the simulator restarts, even for an identical view.

    submit is the only handoff. It consumes a matching request before parsing.
    Its return value is for immediate use in the same simulator epoch.
    """
    def __init__(self, clock=time.monotonic):
        self._clock=clock
        self._lock=Lock()
        self._generation=0
        self._req=None

    def reset(self):
        with self._lock:
            self._req=None
            self._generation+=1

    def begin(self,mode,instruction,source):
        """The simulator supplies a trusted RGB image and instruction."""
        with self._lock:
            if self._req is not None:raise Rejected("busy")
            if (mode not in ("g1","point") or not isinstance(source,Image.Image) or
                source.mode!="RGB" or list(source.size)!=describe()[mode]["input_size"] or
                type(instruction) is not str or not 1<=len(instruction.strip())<=2000
                or len(instruction)>2000):
                raise Rejected("invalid_observation")
            img=source.copy()
            rgb=img.resize((1280,720),Image.Resampling.LANCZOS).tobytes()
            deadline=self._clock()+WINDOW
            if not math.isfinite(deadline):raise Rejected("invalid_observation")
            req=Request(secrets.token_hex(16),self._generation,mode,instruction,img.size,
                        digest(img.tobytes()),digest(rgb),deadline)
            self._req=req
            return req,rgb

    def submit(self,request_id,first_text,*,sent_sha256,current_view):
        """Consume one answer, returning fixture destinations or an image point."""
        with self._lock:
            req=self._req
            if req is None or req.generation!=self._generation or request_id!=req.request_id:
                raise Rejected("stale_request")
            self._req=None
            if (sent_sha256!=req.rgb_sha256 or not isinstance(current_view,Image.Image)
                or current_view.mode!="RGB" or current_view.size!=req.original_size or
                digest(current_view.tobytes())!=req.source_rgb_sha256):
                raise Rejected("view_changed")
            if type(first_text) is not str or len(first_text)>7:
                raise Rejected("invalid_first_answer")
            if req.mode=="g1":
                decoded=parse_partition(first_text)
                if decoded is None:raise Rejected("invalid_first_answer")
                targets=tuple(sorted(mapping(decoded).items()))
                answer=Intent(req,decoded,destinations=targets)
            else:
                xy=parse_point(first_text)
                if xy is None:raise Rejected("invalid_first_answer")
                pixel=tuple(round(a*(n-1)/999) for a,n in zip(xy,req.original_size))
                answer=Intent(req,tuple(xy),point=pixel)
            if not 0<=req.expires-self._clock()<=WINDOW:
                raise Rejected("expired")
            return answer


def replay():
    """Reparse three recorded decisions with a replay clock. No simulation."""
    results={}
    for name in ("g1_color_a","g1_color_b","x5_d7"):
        folder=ROOT/"evidence"/("live_"+name)
        frozen=(folder/"precommit.json").read_bytes()
        pre=json.loads(frozen)
        recorded=json.loads((folder/"summary.json").read_bytes())
        path=ROOT/("media/g1_input.jpg" if name.startswith("g1_") else "evidence/x5_d7/head.png")
        if (digest(frozen)!=recorded["precommit_sha256"] or digest(path.read_bytes())!=pre["image_sha256"]
            or pre["task"]!=name or recorded["task"]!=name):
            raise ValueError("recording mismatch")
        t=0.
        port=AgentPort(clock=lambda:t)
        with Image.open(path) as im:
            frame=im.convert("RGB")
        delay=recorded["first_rgb_to_response_s"]
        if (recorded["status"]!="received" or recorded["valid"] is not True or recorded["attempts"]!=1
            or recorded["hardware_commands"]!=0 or pre["original_size"]!=list(frame.size)
            or pre["mode"]!=("g1" if name.startswith("g1_") else "point")
            or type(delay) not in (int,float) or not math.isfinite(delay) or not 0<=delay<=WINDOW):
            raise ValueError("invalid archived record")
        req,rgb=port.begin(pre["mode"],pre["prompt"],frame)
        _,sent=req.payload(rgb)
        if digest(sent)!=pre["rgb_sha256"]:raise ValueError("frame mismatch")
        t=recorded["first_rgb_to_response_s"]
        intent=port.submit(req.request_id,recorded["raw_action"],sent_sha256=digest(sent),current_view=frame)
        decoded=list(intent.decision) if intent.point is not None else intent.decision
        if decoded!=recorded["decision"]:raise ValueError("planner handoff mismatch")
        results[name]=list(intent.point) if intent.point is not None else intent.decision
    return results


if __name__=="__main__":
    print(json.dumps(dict(capabilities=describe(),recorded_handoffs=replay()),indent=2))
