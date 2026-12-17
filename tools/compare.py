"""Paired comparison of full-task throughput and success on the same layouts.

    python -m tools.compare baseline.jsonl candidate.jsonl [--reps 10000 --seed 42]

Each file contains exactly one JSON object per attempted (layout_id, seed).
Example record (the candidate must use a different method name)

    {"protocol_id":"sort-v1","method":"vla","layout_id":"A","seed":7,"success":true,"wall_s":18.4,"first_action_s":0.9,"status":"ok","timeout_s":45}

Use status ok only for complete task success.
Otherwise use failed, timeout or abort. All attempts have the same positive
deadline. Successful attempts cost elapsed wall time. Every other attempt
costs the entire budget, including early failures. Include perception,
planning, motion, verification, recovery and required return in elapsed time.
The first effective action is measured from the same start, or null if
unavailable. Latency quantiles are conditional on an observed first action.

The caller must precommit all layouts/seeds and a strong baseline. Bind the
robot, sensors, task/scorer, resources, timing and reset rules to protocol_id.
Two matching logs alone cannot detect shared omissions or prove independence.
The percentile bootstrap resamples independent layout IDs, carrying both
methods and every seed together. Aggregate rates weight individual attempts,
not per-layout averages. The two 2.5% lower tails give a joint conservative
screen under the bootstrap assumptions. A collapsed interval, especially
for tied successes, gives no information about unseen rare failures.

The screen requires at least 25 distinct layouts and 1000 resamples.
The candidate/baseline tasks-per-hour ratio and candidate-minus-baseline
success-rate difference must reach 2 and 0 respectively in both the point
estimate and lower confidence bound. A zero baseline in any draw blocks
the ratio claim. Rates are fractions. Missing first-action times are
counted separately and do not alter the primary measures.

Valid input prints one JSON report and exits 0 even if the screen fails.
Malformed or mismatched input exits 2. There is no write to the input files.
"""

import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
import json
import math
from pathlib import Path
import random


MIN_LAYOUTS = 25
FIELDS = frozenset("protocol_id method layout_id seed success wall_s first_action_s status timeout_s".split())
STATUSES = ("ok", "failed", "timeout", "abort")


@dataclass(frozen=True)
class Trial:
    status: str
    cost: float
    first: float | None


@dataclass
class Group:
    protocol_id: str
    method: str
    timeout_s: float
    trials: dict[tuple[str, int], Trial]


def _unique_object(items):
    obj = {}
    for key, value in items:
        if key in obj:
            raise ValueError(f"duplicate JSON field {key!r}")
        obj[key] = value
    return obj


def _seconds(value, field):
    if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
        raise ValueError(f"{field} must be a finite nonnegative number")
    return float(value)


def _parse(line):
    row = json.loads(line, object_pairs_hook=_unique_object)
    if not isinstance(row, dict) or row.keys() != FIELDS:
        keys = set(row) if isinstance(row, dict) else set()
        raise ValueError(f"expected JSON object, missing={sorted(FIELDS - keys)}, extra={sorted(keys - FIELDS)}")
    for key in ("protocol_id", "method", "layout_id"):
        value = row[key]
        if not isinstance(value, str) or not value or value.strip() != value:
            raise ValueError(f"{key} must be a nonempty string without surrounding whitespace")
    if type(row["seed"]) is not int:
        raise ValueError("seed must be an integer")
    status = row["status"]
    if status not in STATUSES or type(row["success"]) is not bool or row["success"] != (status == "ok"):
        raise ValueError("status must be ok/failed/timeout/abort and agree with boolean success")
    timeout = _seconds(row["timeout_s"], "timeout_s")
    wall = _seconds(row["wall_s"], "wall_s")
    if timeout <= 0 or wall > timeout or (status == "ok" and wall == 0):
        raise ValueError("require positive timeout_s, wall_s <= timeout_s and positive successful wall_s")
    first = row["first_action_s"]
    if first is not None:
        first = _seconds(first, "first_action_s")
        if first > wall:
            raise ValueError("first_action_s exceeds wall_s")
    signature = row["protocol_id"], row["method"], timeout
    key = row["layout_id"], row["seed"]
    return signature, key, Trial(status, wall if status == "ok" else timeout, first)


def load(path):
    trials = {}
    signature = None
    with Path(path).open(encoding="utf-8") as stream:
        for lineno, line in enumerate(stream, 1):
            try:
                current, key, trial = _parse(line)
                if signature is not None and current != signature:
                    raise ValueError("protocol_id, method or timeout_s changed within file")
                signature = current
                if key in trials:
                    raise ValueError(f"duplicate trial {key!r}")
                trials[key] = trial
            except (ValueError, OverflowError) as exc:
                raise ValueError(f"{path} line {lineno}: {exc}") from exc
    if not trials:
        raise ValueError(f"{path} has no trials")
    return Group(*signature, trials)


def _quantile(ordered, p):
    if not ordered:
        return None
    position = (len(ordered) - 1) * p
    lo = int(position)
    a, b = ordered[lo], ordered[math.ceil(position)]
    return a + (b - a) * (position - lo)


def _describe(group):
    trials = group.trials.values()
    observed = sorted(t.first for t in trials if t.first is not None)
    counts = Counter(t.status for t in trials)
    missing = Counter(t.status for t in trials if t.first is None)
    return {
        "method": group.method,
        "counts": {s: counts[s] for s in STATUSES},
        "charged_s": math.fsum(t.cost for t in trials),
        "first_action_s": {
            "observed": len(observed), "missing": len(trials) - len(observed),
            "missing_by_status": {s: missing[s] for s in STATUSES},
            **{f"p{p}": _quantile(observed, p / 100) for p in (0, 25, 50, 75, 90, 95, 100)},
        },
    }


def _layout_totals(baseline, candidate):
    by_layout = defaultdict(list)
    for key in sorted(baseline.trials):
        by_layout[key[0]].append(key)
    totals = []
    for keys in by_layout.values():
        row = [len(keys)]
        for group in (baseline, candidate):
            trials = [group.trials[key] for key in keys]
            row.extend((sum(t.status == "ok" for t in trials), math.fsum(t.cost for t in trials)))
        totals.append(row)
    return totals


def _metrics(rows):
    # Rows are sampled whole, preserving all paired repeats and their durations.
    n, wins_b, cost_b, wins_c, cost_c = map(math.fsum, zip(*rows))
    b, c = 3600 * wins_b / cost_b, 3600 * wins_c / cost_c
    result = {
        "baseline_tasks_per_hour": b, "candidate_tasks_per_hour": c,
        "baseline_success_rate": wins_b / n, "candidate_success_rate": wins_c / n,
        "throughput_ratio": c / b if b else None,
        "success_rate_delta": (wins_c - wins_b) / n,
    }
    if any(x is not None and not math.isfinite(x) for x in result.values()):
        raise ValueError("times produce a non-finite metric")
    return result


def compare(baseline, candidate, *, reps=10000, seed=42):
    """Read two JSONL paths. Success rate delta is candidate minus baseline."""
    if type(reps) is not int or reps < 1 or type(seed) is not int:
        raise ValueError("use positive integer reps and integer bootstrap seed")
    a, b = load(baseline), load(candidate)
    if a.protocol_id != b.protocol_id or a.timeout_s != b.timeout_s:
        raise ValueError("protocol_id and timeout_s must agree across files")
    if a.method == b.method:
        raise ValueError("method names must differ across files")
    if a.trials.keys() != b.trials.keys():
        missing = sorted(a.trials.keys() - b.trials.keys())
        extra = sorted(b.trials.keys() - a.trials.keys())
        raise ValueError(f"unpaired trials, candidate missing {len(missing)} {missing[:3]}, extra {len(extra)} {extra[:3]}")

    rows = _layout_totals(a, b)
    point = _metrics(rows)
    samples = {name: [] for name in point}
    rng = random.Random(seed)
    for _ in range(reps):
        draw = _metrics(rng.choices(rows, k=len(rows)))
        for name, value in draw.items():
            if value is not None:
                samples[name].append(value)
    ci = {}
    for name, values in samples.items():
        values.sort()
        # Never discard undefined ratios and condition on baseline wins.
        ci[name] = [_quantile(values, p) for p in (.025, .975)] if len(values) == reps else None

    ratio = point["throughput_ratio"]
    delta = point["success_rate_delta"]
    observed = ratio is not None and ratio >= 2 and delta >= 0
    reasons = []
    if len(rows) < MIN_LAYOUTS:
        reasons.append("fewer_than_25_layouts")
    if reps < 1000:
        reasons.append("fewer_than_1000_bootstrap_draws")
    if ratio is None:
        reasons.append("zero_baseline_throughput")
    if ci["throughput_ratio"] is None:
        reasons.append("undefined_bootstrap_ratio")
    elif min(ratio, ci["throughput_ratio"][0]) < 2:
        reasons.append("throughput_ratio_below_2")
    if min(delta, ci["success_rate_delta"][0]) < 0:
        reasons.append("success_rate_decline_not_excluded")
    return {
        "protocol_id": a.protocol_id, "timeout_s": a.timeout_s,
        "pairs": len(a.trials), "layouts": len(rows),
        "baseline": _describe(a), "candidate": _describe(b),
        "point": point, "ci95": ci,
        "bootstrap": {
            "unit": "paired_layout", "reps": reps, "seed": seed,
            "undefined_ratios": reps - len(samples["throughput_ratio"]),
            "degenerate_intervals": [k for k, v in ci.items() if v and v[0] == v[1]],
        },
        "meets_observed_target": observed,
        "passes_bootstrap_gate": not reasons, "gate_blockers": reasons,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--reps", type=int, default=10000)
    parser.add_argument("--seed", type=int, default=42, help="bootstrap RNG seed, independent of trial seeds")
    args = parser.parse_args()
    try:
        report = compare(args.baseline, args.candidate, reps=args.reps, seed=args.seed)
        print(json.dumps(report, allow_nan=False, indent=2))
    except (OSError, ValueError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
