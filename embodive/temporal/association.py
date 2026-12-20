"""Bounded temporal reference for a calibrated three-object cell.

A permutation maps a current left-to-right slot to the slot one frame earlier.
All six feasible permutations fit in a mask. A mask is a set, never a confidence.
The motion model assumes one-to-one correspondence, a pairwise displacement
envelope and declared partial coverage. Only the scorer may access object IDs.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from itertools import permutations
from math import hypot, isfinite

POINTS = 3
ORDERS = tuple(permutations(range(POINTS)))
IDENTITY = 1  # bit zero names the identity permutation
ALL = (1 << len(ORDERS)) - 1


class Blocked(ValueError):
    """A missing precondition stops the action."""


def check(valid, reason):
    if not valid:
        raise Blocked(reason)


def finite(t):
    return type(t) in (int, float) and isfinite(t)


_SETS = tuple(tuple(p for i, p in enumerate(ORDERS) if mask & (1 << i))
              for mask in range(ALL + 1))


def paths(bits):
    check(type(bits) is int and 1 <= bits <= ALL, "no_matching")
    return _SETS[bits]


@lru_cache(maxsize=1)
def _table():
    """64 x 64 bytes of shared, observation-independent composition entries."""
    products = [[1 << ORDERS.index(tuple(p[i] for i in q)) for q in ORDERS] for p in ORDERS]
    table = []
    members = [[i for i in range(6) if m & (1 << i)] for m in range(64)]
    for left in members:
        row = bytearray(64)
        for mask, right in enumerate(members):
            for i in left:
                for j in right:
                    row[mask] |= products[i][j]
        table.append(bytes(row))
    return tuple(table)


def compose(left, right):
    paths(left)
    paths(right)
    return _table()[left][right]


@lru_cache(maxsize=512, typed=True)
def matching(edges):
    """Filter a nine-bit proximity graph to its complete bijections."""
    check(type(edges) is int and 0 <= edges < 512, "edges")
    return sum(1 << i for i, p in enumerate(ORDERS)
               if all(edges & (1 << (3 * k + v)) for k, v in enumerate(p)))


@dataclass(frozen=True, slots=True)
class Frame:
    """Sorted object centers on a metric plane at a local monotonic capture time.

    With a declared blind region, missing centroids may lie at x <= hidden_to.
    An unexplained missing or extra observation invalidates the history.
    """
    at: float
    points: tuple[tuple[float, float], ...]
    hidden_to: float | None = None

    def __post_init__(self):
        check(finite(self.at) and self.at >= 0, "time")
        check(type(self.points) is tuple and len(self.points) <= POINTS, "count")
        check(all(type(p) is tuple and len(p) == 2 and all(finite(v) for v in p)
                  for p in self.points), "coordinates")
        check(tuple(sorted(self.points)) == self.points, "order")
        check(len(set(self.points)) == len(self.points), "duplicate_center")
        if self.hidden_to is None:
            check(len(self.points) == POINTS, "unexplained_loss")
        else:
            check(finite(self.hidden_to) and all(x > self.hidden_to for x, _ in self.points),
                  "coverage")

    def endpoint(self, index, noise):
        check(self.hidden_to is None, "hidden_anchor")
        a, b = (0, 1) if index == 0 else (1, 2)
        check(self.points[b][0] - self.points[a][0] > noise, "rank_uncertain")
        return index


@dataclass(frozen=True, slots=True)
class Bounds:
    speed: float = .235
    pair_slack: float = .0032
    fresh_s: float = .151

    def __post_init__(self):
        check(all(finite(x) for x in (self.speed, self.pair_slack, self.fresh_s))
              and self.speed > 0 and self.pair_slack >= 0 and self.fresh_s > 0, "calibration")


def transition(old: Frame, new: Frame, bounds: Bounds) -> int:
    dt = new.at - old.at
    check(dt > 0, "duplicate_or_old_frame")
    radius = bounds.speed * dt + bounds.pair_slack
    check(isfinite(radius), "motion_envelope")
    edges = 0
    before = old.points + (None,) * (POINTS - len(old.points))
    after = new.points + (None,) * (POINTS - len(new.points))
    for i, p in enumerate(after):
        for j, q in enumerate(before):
            if p is None:
                d = 0. if q is None else max(0., q[0] - new.hidden_to)
            elif q is None:
                d = max(0., p[0] - old.hidden_to)
            else:
                d = hypot(p[0] - q[0], p[1] - q[1])
            if d <= radius:
                edges |= 1 << (3 * i + j)
    mask = matching(edges)
    check(mask, "no_matching")
    return mask


@dataclass(frozen=True, slots=True)
class Goal:
    """KEEP follows the initial endpoint. RETRY pins the endpoint at the retry event.

    OTHER permits any item except the initial one. FIRST_OTHER ranks eligible
    items at retry time after excluding that item in each feasible history.
    """
    rule: str
    side: str = "LEFT"
    next_color: str | None = None

    def __post_init__(self):
        check(type(self.rule) is str and type(self.side) is str
              and (self.next_color is None or type(self.next_color) is str), "goal_type")
        check(self.rule in ("KEEP", "RETRY", "ANY", "OTHER", "FIRST_OTHER"), "rule")
        check(self.side in ("LEFT", "RIGHT"), "side")
        check(self.next_color in (None, "BLUE", "RED", "YELLOW", "GREEN"), "color")

    @classmethod
    def parse(cls, raw):
        check(type(raw) is str and len(raw) <= 32 and raw.isascii() and raw.isprintable(), "format")
        if raw == "WAIT":
            raise Blocked("provider_hold")
        fields = raw.split(" ")
        check(len(fields) == 3 and fields[0] in ("KEEP", "RETRY"), "format")
        return cls(*fields)


def common_slots(goal, first, retry, early, late, slack):
    """Intersection of allowed current slots, with the ordering inside the quantifier."""
    check(type(goal) is Goal, "goal")
    endpoint = 0 if goal.side == "LEFT" else 2
    if goal.rule in ("KEEP", "OTHER", "FIRST_OTHER"):
        first.endpoint(endpoint, slack)
    if goal.rule in ("RETRY", "FIRST_OTHER"):
        retry.endpoint(endpoint, slack)
    legal = 0b111
    for p in paths(early):
        # p is the mapping from the retry event to the initial observation.
        original = p.index(endpoint)
        if goal.rule == "ANY":
            eligible = 0b111
        elif goal.rule == "OTHER":
            eligible = 0b111 ^ (1 << original)
        elif goal.rule == "FIRST_OTHER":
            rank = endpoint if original != endpoint else 1
            if original == endpoint:
                retry.endpoint(2 - endpoint, slack)
            eligible = 1 << rank
        else:
            eligible = 1 << (original if goal.rule == "KEEP" else endpoint)
        for q in paths(late):
            current = sum(1 << i for i, j in enumerate(q) if eligible & (1 << j))
            legal &= current
            if not legal:
                return ()
    return tuple(i for i in range(POINTS) if legal & (1 << i))


class History:
    """Two event-aligned intervals. Memory is independent of the number of camera frames."""

    __slots__ = ("bounds", "first", "retry", "last", "early", "late", "sequence", "invalid")

    def __init__(self, bounds=Bounds()):
        check(type(bounds) is Bounds, "calibration")
        self.bounds = bounds
        self.first = self.retry = self.last = None
        self.early = self.late = IDENTITY
        self.sequence = 0
        self.invalid = False

    def observe(self, frame):
        check(not self.invalid, "invalid_history")
        try:
            check(type(frame) is Frame, "frame")
            if self.first is None:
                check(frame.hidden_to is None, "hidden_initial")
                self.first = frame
            else:
                advance = transition(self.last, frame, self.bounds)
                if self.retry is None:
                    self.early = compose(self.early, advance)
                else:
                    self.late = compose(self.late, advance)
            self.last = frame
            self.sequence += 1
        except Exception:
            self.invalid = True
            raise

    def bind_retry(self, at):
        check(not self.invalid and self.last is not None and self.retry is None, "retry_order")
        check(finite(at) and at == self.last.at, "retry_time")
        check(self.last.hidden_to is None, "hidden_retry")
        self.retry = self.last

    def resolve(self, goal, now):
        check(not self.invalid and self.retry is not None, "missing_history")
        check(self.last.hidden_to is None, "covered")
        check(finite(now) and 0 <= now - self.last.at <= self.bounds.fresh_s, "stale_frame")
        return common_slots(goal, self.first, self.retry, self.early, self.late, self.bounds.pair_slack)
