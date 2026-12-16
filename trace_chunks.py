"""Offline action-window queue and virtual-clock replay. Python 3.10+.

    python -B trace_chunks.py ../G1-GenieSim/results --summary-only

Omit --summary-only for per-layout details. The only I/O is reading JSONL
and printing a JSON report. Each request simply returns an exact slice of
the previously recorded commands after a hypothetical 150 ms. There is no
policy, live observation, simulator step or robot connection in this tool.
It measures queue stalls under a timing assumption. It cannot measure
inference, closed-loop task outcomes, or faster physical motion.

At each control boundary a single owner may call request(), dispatch the
result asynchronously, pass the response to submit(), and pop() one window.
While a response is pending, the frozen prefix may continue to drain.
If pop() returns None there is no instruction to execute. Reset invalidates
all pending responses. The queue has no threads and owns no actuators.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path


HZ = 240
WINDOW_STEPS = 12
WAIT_MS = 150
MODES = {"single": (1, 0), "sync8": (8, 0), "prefetch8": (8, 4)}
# All virtual clock arithmetic uses an integer multiple of both rates.
CLOCK = math.lcm(HZ, 1000)
TICKS_PER_STEP = CLOCK // HZ
Command = tuple[tuple[str, float], ...]


def _finite(value):
    return type(value) in (float, int) and math.isfinite(value)


@dataclass(frozen=True, slots=True)
class Window:
    """Zero-based contiguous index, with one immutable command per physical step."""
    index: int
    commands: tuple[Command, ...]

    def __post_init__(self):
        if type(self.index) is not int or self.index < 0:
            raise ValueError("invalid window index")
        if type(self.commands) is not tuple or not 1 <= len(self.commands) <= WINDOW_STEPS:
            raise ValueError("a window must contain 1 to 12 commands")
        for command in self.commands:
            if type(command) is not tuple:
                raise ValueError("commands must be immutable tuples of joint targets")
            seen = set()
            for pair in command:
                if type(pair) is not tuple or len(pair) != 2:
                    raise ValueError("expected (joint, target) pairs")
                name, value = pair
                if not isinstance(name, str) or not name or name in seen or not _finite(value):
                    raise ValueError("invalid or duplicate joint target")
                seen.add(name)


@dataclass(frozen=True, slots=True)
class Request:
    generation: int
    start: int
    count: int
    frozen: tuple[Window, ...]


class ActionChunkQueue:
    """At most one request in flight. Never append a frozen window twice."""

    def __init__(self, total_windows: int, horizon: int = 8, prefetch: int = 4):
        if type(horizon) is not int or type(prefetch) is not int or not 0 <= prefetch < horizon:
            raise ValueError("require 0 <= prefetch < horizon")
        self.horizon = horizon
        self.prefetch = prefetch
        self._generation = 0
        self._ready: deque[Window] = deque()
        self.reset(total_windows)

    def reset(self, total_windows: int):
        if type(total_windows) is not int or total_windows < 0:
            raise ValueError("total_windows must be a nonnegative integer")
        self._generation += 1
        self._pending: Request | None = None
        self._ready.clear()
        self._total = total_windows
        self._cursor = 0

    @property
    def done(self):
        return self._cursor == self._total

    @property
    def ready(self):
        return len(self._ready)

    def request(self) -> Request | None:
        if self._pending is not None or self.ready > self.prefetch:
            return None
        count = min(self.horizon, self._total - self._cursor)
        if count <= self.ready:  # final windows already buffered
            return None
        self._generation += 1
        self._pending = Request(self._generation, self._cursor, count, tuple(self._ready))
        return self._pending

    def submit(self, request: Request, windows) -> bool:
        """Return False for stale/duplicate replies. Reject malformed chunks atomically."""
        if self._pending is None or self._pending != request:
            return False
        chunk = tuple(windows)
        if len(chunk) != request.count:
            raise ValueError("wrong response length")
        for index, w in enumerate(chunk, request.start):
            if not isinstance(w, Window) or w.index != index:
                raise ValueError("window order or index mismatch")
            if index + 1 < self._total and len(w.commands) != WINDOW_STEPS:
                raise ValueError("only a final window may be short")
        overlap = len(request.frozen)
        if chunk[:overlap] != request.frozen:
            raise ValueError("changed frozen prefix, including already consumed windows")
        self._ready.extend(chunk[overlap:])
        self._pending = None
        return True

    def pop(self) -> Window | None:
        if not self._ready:
            return None
        self._cursor += 1
        return self._ready.popleft()


@dataclass(frozen=True)
class Timing:
    requests: int
    idle_ticks: int
    motion_ticks: int


def replay(windows: tuple[Window, ...], mode: str, wait_ms: int = WAIT_MS) -> Timing:
    """Use the original trace as a deterministic mock response for every request."""
    if mode not in MODES or type(wait_ms) is not int or wait_ms < 0:
        raise ValueError("unknown mode or invalid wait_ms")
    queue = ActionChunkQueue(len(windows), *MODES[mode])
    pending = None
    due = 0
    now = idle = requests = emitted = 0
    while not queue.done:
        if pending is not None and now >= due:
            response = windows[pending.start:pending.start + pending.count]
            if not queue.submit(pending, response):
                raise RuntimeError("stale replay response")
            pending = None
        req = queue.request()
        if req is not None:
            pending = req
            due = now + wait_ms * (CLOCK // 1000)
            requests += 1
        window = queue.pop()
        if window is None:
            if pending is None:
                raise RuntimeError("queue stalled without a pending request")
            idle += due - now
            now = due
            continue
        # Compare every immutable sequence of commands, not just the final targets.
        if window.index != emitted or window.commands != windows[emitted].commands:
            raise RuntimeError("replay diverged from the recorded command sequence")
        emitted += 1
        now += len(window.commands) * TICKS_PER_STEP
    motion = sum(len(w.commands) for w in windows) * TICKS_PER_STEP
    if emitted != len(windows) or now != motion + idle:
        raise RuntimeError("lost or duplicated physical steps")
    return Timing(requests, idle, motion)


def _unique(items):
    result = {}
    for k, v in items:
        if k in result:
            raise ValueError(f"duplicate JSON key {k!r}")
        result[k] = v
    return result


def read_trace(path):
    """Group consecutive physical steps in file order. Never interpolate samples."""
    windows = []
    commands = []
    last_t = initial_z = None
    longest = streak = 0
    with Path(path).open(encoding="utf-8") as stream:
        for line_no, line in enumerate(stream, 1):
            try:
                row = json.loads(line, object_pairs_hook=_unique)
                if not isinstance(row, dict):
                    raise ValueError("expected an object")
                t, cmd, obj = row["t"], row["cmd"], row["obj"]
                if not _finite(t) or not isinstance(cmd, dict) or not isinstance(row["phase"], str):
                    raise ValueError("invalid t, cmd or phase")
                # Allow millisecond timestamp rounding, but reject gaps and duplicates.
                if last_t is not None and abs((t - last_t) * HZ - 1) > .5:
                    raise ValueError("timestamp does not follow the 240 Hz cadence")
                if type(row["both"]) is not bool or not isinstance(obj, list) or len(obj) != 3 or not all(map(_finite, obj)):
                    raise ValueError("expected boolean both and finite object xyz")
                if initial_z is None:
                    initial_z = obj[2]
                last_t = t
                # This describes historical contact only. One sample represents one tick.
                streak = streak + 1 if row["both"] and obj[2] > initial_z + .05 else 0
                longest = max(streak, longest)
                commands.append(tuple(cmd.items()))
                if len(commands) == WINDOW_STEPS:
                    windows.append(Window(len(windows), tuple(commands)))
                    commands = []
            except (ValueError, KeyError, OverflowError) as exc:
                raise ValueError(f"{path} line {line_no}: {exc}") from exc
    if commands:
        windows.append(Window(len(windows), tuple(commands)))
    if not windows:
        raise ValueError(f"{path} has no recorded steps")
    return tuple(windows), longest


@dataclass
class Episode:
    trace: str
    steps: int
    windows: int
    history_streak: int
    timing: dict[str, Timing]


def _summarize(episodes):
    steps = sum(e.steps for e in episodes)
    modes = {}
    idle = {m: sum(e.timing[m].idle_ticks for e in episodes) for m in MODES}
    for mode in MODES:
        motion = sum(e.timing[mode].motion_ticks for e in episodes)
        modes[mode] = {
            "requests": sum(e.timing[mode].requests for e in episodes),
            "idle_s": idle[mode] / CLOCK,
            "virtual_elapsed_s": (motion + idle[mode]) / CLOCK,
            "saved_vs_single_s": (idle["single"] - idle[mode]) / CLOCK,
            "saved_vs_sync8_s": (idle["sync8"] - idle[mode]) / CLOCK,
        }
    return {
        "episodes": len(episodes), "physical_steps": steps, "recorded_motion_s": steps / HZ,
        "windows": sum(e.windows for e in episodes),
        "historical_contact_lift_count": sum(e.history_streak >= 72 for e in episodes),
        "commands_verified_identical": True, "modes": modes,
    }


def analyze(results, *, summary_only=False):
    groups, all_episodes = {}, []
    for group in ("batch", "batch_open"):
        episodes = []
        for layout in range(10):
            trace = f"{group}/layout{layout}/steps.jsonl"
            windows, streak = read_trace(Path(results) / trace)
            timing = {mode: replay(windows, mode) for mode in MODES}
            episodes.append(Episode(trace, sum(len(w.commands) for w in windows), len(windows), streak, timing))
        groups[group] = _summarize(episodes)
        all_episodes.extend(episodes)
    report = {
        "scope": "Offline virtual queue clock. No policy inference, closed-loop evaluation or physical speedup.",
        "physics_hz": HZ, "steps_per_window": WINDOW_STEPS, "window_ms": 50,
        "assumed_request_ms": WAIT_MS, "cold_start_per_trace": True,
        "history_only": "Both contacts and z > first recorded z + 0.05 m for at least 72 consecutive 240 Hz steps.",
        "modes": {k: {"horizon": h, "frozen_overlap": p} for k, (h, p) in MODES.items()},
        "groups": groups, "total": _summarize(all_episodes),
    }
    if not summary_only:
        report["traces"] = [
            {"path": e.trace, "longest_historical_streak_steps": e.history_streak,
             "tail_steps": (e.steps - 1) % WINDOW_STEPS + 1, **_summarize([e])}
            for e in all_episodes
        ]
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("results", type=Path, help="directory containing batch and batch_open")
    parser.add_argument("--summary-only", action="store_true")
    args = parser.parse_args()
    try:
        print(json.dumps(analyze(args.results, summary_only=args.summary_only), allow_nan=False, indent=2))
    except (OSError, ValueError, OverflowError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
