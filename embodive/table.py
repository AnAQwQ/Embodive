"""Kinematic harness with explicit synthetic tracks. It is not a G1 dynamics model."""
import base64
import math
import random
import time
from dataclasses import dataclass

from .motion import BINS, HOME, Frame, Track, Interrupt


@dataclass
class Item:
    kind: str
    xyz: tuple


def inside(xyz):
    x, y, z = xyz
    if abs(y - .155) < .049 and abs(z) < .004:
        for name, center in BINS.items():
            if abs(x - center) < .083:
                return name
    return None


class Table:
    def __init__(self, seed):
        rng = random.Random(seed)
        kinds = ["car", "car", "watch", "camera"]
        rng.shuffle(kinds)
        self.items = {str(i + 1): Item(kind, ((i - 1.5) * .22 + rng.uniform(-.022, .022),
                                              rng.uniform(-.17, -.082), 0.))
                      for i, kind in enumerate(kinds)}
        self.hands = {arm: (*pos, 1.) for arm, pos in HOME.items()}
        self.holding = self.arm = None
        self.sequence = 0

    def snapshot(self):
        return ([dict(id=uid, kind=item.kind, x=item.xyz[0], y=item.xyz[1], z=item.xyz[2])
                 for uid, item in self.items.items()], dict(self.hands), self.holding)

    def observe(self, with_rgb=False):
        ts = time.monotonic()
        views = None
        if with_rgb:
            from .draw import render
            views = {k: base64.b64decode(v.split(",", 1)[1])
                     for k, v in render(*self.snapshot()).items()}
        tracks = tuple(Track(uid, item.xyz, None if uid == self.holding else inside(item.xyz))
                       for uid, item in self.items.items())
        return Frame(self.sequence, ts, tracks, dict(self.hands), self.holding, views)

    def apply(self, arm, delta):
        old = self.hands[arm]
        xyz = tuple(x + d for x, d in zip(old, delta.dxyz))
        self.hands[arm] = (*xyz, delta.openness)
        if self.arm == arm and self.holding is not None:
            self.items[self.holding].xyz = xyz
            if delta.openness == 1.:
                self.items[self.holding].xyz = (*xyz[:2], 0.)
                self.holding = self.arm = None
        elif old[3] == 1. and delta.openness == 0. and self.holding is None:
            near = sorted((math.dist(item.xyz, xyz), uid) for uid, item in self.items.items())
            if near[0][0] < .014:
                self.holding, self.arm = near[0][1], arm
        self.sequence += 1

    def settle(self):
        self.sequence += 1

    def judge(self):
        # Local diagnostic only. Evaluator doesn't supply class labels to the controller.
        total = {}
        for item in self.items.values():
            total[item.kind] = total.get(item.kind, 0) + 1
        correct = 0
        for name in BINS:
            kinds = [item.kind for uid, item in self.items.items()
                     if uid != self.holding and inside(item.xyz) == name]
            if kinds and len(set(kinds)) == 1 and len(kinds) == total[kinds[0]]:
                correct += 1
        returned = all(math.dist(self.hands[arm], (*p, 1.)) < .001 for arm, p in HOME.items())
        return correct, correct == 3 and returned and self.holding is None


def compile_moves(frame, assignment):
    """Move into free basket slots first. Reject an unresolvable request."""
    current = {t.uid: t.basket for t in frame.tracks}
    tasks = []
    pending = [(uid, dest) for uid, dest in assignment if current[uid] != dest]
    while pending:
        pick = next((i for i, (_, dest) in enumerate(pending)
                     if list(current.values()).count(dest) < 2), None)
        if pick is None:
            raise Interrupt("目标篮已满，请先把其中物体移到空篮")
        uid, dest = pending.pop(pick)
        tasks.append((uid, dest))
        current[uid] = dest
    return tasks
