"""Bounded receding-horizon controller for an abstract tabletop. No hardware I/O."""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable, Protocol

XYZ = tuple[float, float, float]
BINS = {"L": -.29, "M": 0., "R": .29}
HOME = {"left": (-.38, -.245, .15), "right": (.38, -.245, .15)}
HORIZON = 8
STEP_LIMIT = .018  # simulated metres per tick

class Interrupt(Exception):
    """Recoverable issue requiring a new decision."""


@dataclass(frozen=True)
class Track:
    uid: str
    xyz: XYZ
    basket: str | None


@dataclass(frozen=True)
class Frame:
    sequence: int
    stamp: float
    tracks: tuple[Track, ...]
    hands: dict[str, tuple[float, float, float, float]]
    attached: str | None
    # Optional synchronized images. The analytic fixture doesn't require them.
    rgb: dict[str, bytes] | None = None

    def find(self, uid: str) -> Track:
        for track in self.tracks:
            if track.uid == uid:
                return track
        raise Interrupt("跟踪丢失，请重新观察")


@dataclass(frozen=True)
class Goal:
    arm: str
    stage: str
    xyz: XYZ
    openness: float
    object_id: str | None
    basket: str | None


@dataclass(frozen=True)
class Delta:
    dxyz: XYZ
    openness: float


@dataclass(frozen=True)
class Chunk:
    sequence: int
    actions: tuple[Delta, ...]


class Policy(Protocol):
    needs_rgb: bool
    def predict(self, frame: Frame, goal: Goal) -> Chunk: ...


class LinearPolicy:
    """Deterministic test double. No learned weights, rotations or joint model."""
    needs_rgb = False

    def predict(self, frame: Frame, goal: Goal) -> Chunk:
        xyz = frame.hands[goal.arm][:3]
        distance = math.dist(xyz, goal.xyz)
        n = max(1, math.ceil(distance / STEP_LIMIT))
        delta = tuple((b - a) / n for a, b in zip(xyz, goal.xyz))
        return Chunk(frame.sequence, (Delta(delta, goal.openness),) * min(HORIZON, n))


def validated(frame: Frame, goal: Goal, chunk: Chunk, current_seq: int, now: float):
    if frame.sequence != current_seq or chunk.sequence != current_seq or not 0 <= now-frame.stamp <= .25:
        raise Interrupt("动作已过期，请刷新观测")
    if not 1 <= len(chunk.actions) <= HORIZON:
        raise Interrupt("动作块长度异常")
    pos = frame.hands[goal.arm][:3]
    for a in chunk.actions:
        if (len(a.dxyz) != 3 or not all(math.isfinite(v) for v in a.dxyz)
                or math.hypot(*a.dxyz) > STEP_LIMIT + 1e-8
                or a.openness != goal.openness or a.openness not in (0., 1.)):
            raise Interrupt("动作无效或超出单步限制")
        pos = tuple(x + v for x, v in zip(pos, a.dxyz))
        if not (abs(pos[0]) <= .47 and abs(pos[1]) <= .28 and -.0001 <= pos[2] <= .165):
            raise Interrupt("超出模拟操作范围")
    # Commit just one tick at contact, never a whole predicted trajectory.
    return chunk.actions[:1 if goal.stage in ("接近", "夹取", "试提", "下放", "松爪") else 3]


class Controller:
    """Only observes the adapter port. Does not have category labels or a score."""
    def __init__(self, port, policy: Policy | None = None):
        self.port = port
        self.policy = policy or LinearPolicy()
        self.plans = self.ticks = self.retries = 0

    def move(self, arm: str, stage: str, target: XYZ | Callable[[Frame], XYZ],
             opening: float, uid=None, basket=None, carry=False):
        for _ in range(90):
            frame = self.port.observe(self.policy.needs_rgb)
            dest = target(frame) if callable(target) else target
            if carry and frame.attached != uid:
                raise Interrupt("物品脱落，剩余动作已取消")
            if math.dist(frame.hands[arm][:3], dest) < .001 and frame.hands[arm][3] == opening:
                return
            goal = Goal(arm, stage, dest, opening, uid, basket)
            chunk = self.policy.predict(frame, goal)
            prefix = validated(frame, goal, chunk, self.port.sequence, time.monotonic())
            self.plans += 1
            for i, delta in enumerate(prefix):
                if self.port.sequence != frame.sequence + i or time.monotonic() - frame.stamp > .25:
                    raise Interrupt("新观测已使动作失效")
                self.port.apply(arm, delta)
                self.ticks += 1
                yield stage
        raise Interrupt("动作未在预算内收敛")

    def place(self, uid, basket):
        f = self.port.observe()
        start = f.find(uid)
        if start.basket == basket:
            return
        residents = [tr.xyz[0] for tr in f.tracks if tr.basket == basket]
        x = BINS[basket]
        slots = [p for p in (x - .056, x + .056) if all(abs(p-q) > .08 for q in residents)]
        if not slots:
            raise Interrupt("目标篮已满，先调整分篮方案")
        end = (slots[0], .155)
        arm = min(HOME, key=lambda a: math.dist(f.hands[a][:2], start.xyz[:2]) +
                  math.dist(HOME[a][:2], end))
        def follow(height):
            return lambda obs: (*obs.find(uid).xyz[:2], height)
        def step(stage, dest, openness=1., carry=False):
            return self.move(arm, stage, dest, openness, uid, basket, carry)
        for attempt in range(2):
            yield from step("对准", follow(.15))
            yield from step("接近", follow(0.))
            yield from step("夹取", follow(0.), 0.)
            captured = self.port.observe()
            if captured.attached == uid:
                break
            if captured.attached is not None:
                raise Interrupt("夹到其他物品，停止本轮")
            yield from step("松爪", captured.hands[arm][:3])
            if attempt:
                raise Interrupt("两次未抓稳，需要重新观察")
            self.retries += 1
            yield "空抓，重新定位"
        anchor = captured.hands[arm][:2]
        yield from step("试提", (*anchor, .06), 0., True)
        lifted = self.port.observe()
        if lifted.attached != uid or lifted.find(uid).xyz[2] < .05:
            raise Interrupt("试提未通过，取消搬运")
        yield from step("抬升", (*anchor, .15), 0., True)
        yield from step("搬运", (*end, .15), 0., True)
        yield from step("下放", (*end, 0.), 0., True)
        yield from step("松爪", (*end, 0.))
        yield from step("撤离", (*end, .15))
        for _ in range(2):
            self.port.settle()
            check = self.port.observe()
            if check.attached or check.find(uid).basket != basket:
                raise Interrupt("未确认物品留在目标篮，取消后续操作")
            yield "复核入篮"

    def home(self):
        if self.port.observe().attached is not None:
            raise Interrupt("持物状态无法直接归位")
        for arm in HOME:
            yield from self.move(arm, "归位", HOME[arm], 1.)
