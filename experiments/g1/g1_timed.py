"""Time the G1 local pipeline from a recorded decision through Kit exit.

Run in the Linux fixture workspace. This does not open a model session.
The default mode validates the portable timing report without a simulator.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent
ORDER = "abba"
SOURCES = ("g1_bins.py", "g1_bins_sim.py", "g1_timed.py")


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def profile(run, summary):
    """Collapse contiguous log segments, preserving the exact step counts."""
    segments = []
    steps = 0
    with (run / "steps.jsonl").open() as stream:
        for steps, line in enumerate(stream, 1):
            row = json.loads(line)
            require(abs(row["t"] - steps / summary["hz"]) < 1e-7, "broken simulation clock")
            key = [row["item"], row["phase"]]
            if not segments or segments[-1][:2] != key:
                segments.append(key + [0])
            segments[-1][2] += 1
    require(steps == summary["steps"], "truncated log")
    return segments


def measure(tag, archive):
    require(re.fullmatch("[A-Za-z0-9_-]+", tag), "use a simple run tag")
    folder = ROOT / "results" / tag
    folder.mkdir(parents=True, exist_ok=False)
    runs = []
    report = dict(order=ORDER, clock="time.perf_counter_ns", runs=runs,
                  code={name: digest(ROOT / name) for name in SOURCES})
    for i, case in enumerate(ORDER):
        source = archive / ("live_g1_color_" + case)
        name = f"{tag}_{i}_{case}"
        path = folder.parent / name
        require(not path.exists(), "choose an unused run tag")
        command = [sys.executable, "-B", str(ROOT / "g1_bins.py"), name]
        with (folder / (name + ".log")).open("xb") as log:
            def invoke(*args):
                return subprocess.run([*command, *args], cwd=ROOT, stdout=log,
                                      stderr=subprocess.STDOUT, timeout=480, check=True)
            t0 = time.perf_counter_ns()
            invoke("--source", str(source), "--plan-only")
            t1 = time.perf_counter_ns()
            invoke("--from-plan")
            t2 = time.perf_counter_ns()
        summary = read(path / "summary.json")
        plan = read(path / "plan.json")
        require(plan["source_summary_sha256"] == digest(source / "summary.json") and
                plan["decision"] == summary["decision"] and
                summary["plan_sha256"] == digest(path / "plan.json"), "source or plan changed")
        require(not summary["counterfactual"] and not summary["open_control"], "wrong trial mode")
        row = {k: summary[k] for k in (
            "decision", "plan_sha256", "cold_start_s", "setup_s", "elapsed_s", "steps",
            "hz", "simulation_s", "complete", "placed", "transported", "home", "passed",
            "cloud_calls", "physical_robot_commands", "backend")}
        row.update(case=case, source_sha256=plan["source_summary_sha256"],
                   trace_sha256=digest(path / "steps.jsonl"), phases=profile(path, summary),
                   plan_wall_s=(t1-t0)/1e9, process_wall_s=(t2-t1)/1e9, total_wall_s=(t2-t0)/1e9)
        runs.append(row)
        print(name, row["total_wall_s"], "s", row["transported"], "of 4", flush=True)
        (folder / "results.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    return report


def verify(report, archive):
    runs = report["runs"]
    require(report["order"] == ORDER == "".join(r["case"] for r in runs), "incomplete series")
    require(report["clock"] == "time.perf_counter_ns", "clock changed")
    for row in runs:
        case = row["case"]
        src = archive / ("live_g1_color_" + case) / "summary.json"
        require(row["source_sha256"] == digest(src) and row["decision"] == read(src)["decision"],
                "decision mismatch")
        require(row["complete"] and row["physical_robot_commands"] == row["cloud_calls"] == 0,
                "wrong execution mode")
        require(0 < row["setup_s"] <= row["elapsed_s"] and 0 < row["cold_start_s"] and
                row["elapsed_s"] + row["cold_start_s"] <= row["process_wall_s"] and
                row["plan_wall_s"] > 0 and math.isfinite(row["total_wall_s"]) and
                abs(row["plan_wall_s"] + row["process_wall_s"] - row["total_wall_s"]) < 1e-8,
                "inconsistent timing boundaries")
        require(all(type(n) is int and n > 0 for _, _, n in row["phases"]) and
                sum(n for _, _, n in row["phases"]) == row["steps"] and row["hz"] == 240 and
                row["steps"]/row["hz"] == row["simulation_s"], "step count mismatch")
        require(not row["passed"] or (row["transported"] == row["placed"] == 4 and row["home"]),
                "inconsistent score")
    totals = [r["total_wall_s"] for r in runs]
    print("Local runs", len(runs), "passed", sum(r["passed"] for r in runs))
    print("Wall seconds (min / median / max)", min(totals), statistics.median(totals), max(totals))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", metavar="NEW_TAG", help="start four local physics runs")
    parser.add_argument("--archive", type=Path, default=ROOT / "evidence")
    args = parser.parse_args()
    archive = args.archive.resolve()
    report = measure(args.run, archive) if args.run else read(archive / "g1_timed01/results.json")
    verify(report, archive)
