"""Report archived simulation timings without loading a simulator or a model.

    python -m embodive timing
    python -m embodive timing --json
    python -m embodive timing --evidence /path/to/evidence

Python 3.10+, standard library only. Writes to stdout.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics


EVIDENCE = Path(__file__).resolve().parents[1] / "evidence"
REFERENCE = "x5_reference01"
VALIDATION = "validation_a"
START = ("kit_launch_s", "reset_s", "warm_camera_s")
CONTROL = ("perception_wall_s", "planning_wall_s", "first_action_s", "motion_wall_s",
           "simulation_s", "wall_s", "total_s")
NOTES = (
    "Seconds throughout. Only plan_wall_s and process_wall_s in the local repeat series are consecutive.",
    "G1 RGB timing starts after the media adapter flushes the frame and ends at the first ready text event. "
    "This includes transport. Launch timing starts before the local client process. "
    "Cloud elapsed covers the receive call, cleanup and parsing (rgb_adapter.py, real_batch.py).",
    "G1 Kit cold start ends after the first app update. Executor elapsed includes setup, simulation "
    "and scoring through the final save timestamp, before teardown (fixture/run_isaac.py, "
    "g1_bins_sim.py). Simulated seconds are steps / physics Hz. Both decisions preceded "
    "the separate executions. No end-to-end G1 wall time was logged (cloud_campaign.py).",
    "The G1 local repeats run from a stored decision through process exit. The plan timer includes "
    "binding and IK. Kit start and executor time are inside process_wall_s. Total excludes cloud "
    "inference, offline analysis and video encoding. Each trace digest matches the original case.",
    "Portable G1 execution summaries use relative model paths. This report checks task, decision "
    "and plan IDs. Server summary hashes apply before path editing (docs/PROTOCOL.md).",
    "X5 Kit launch covers evaluator initialization through environment construction. Reset includes "
    "the first capture. Camera warm-up is a further paused interval. Each layout starts a fresh simulator.",
    "The X5 first-action timer starts after writing the observation and stops just before the "
    "motion loop. It includes perception, planning and plan serialization. It does not measure "
    "physical motion onset. Evaluation wall spans that same start through scoring (x5_eval.py).",
    "X5 detection is nested in perception. CPU runs load a detector per layout (x5_detect.py). "
    "GPU inference is synchronized and nested inside the resident worker and local round trip "
    "(resident.py, gpu_launch.py). Shared GPU startup is separate from all per-layout timers.",
    "X5 motion wall time covers the command loop. Simulated motion is commands / 25 Hz, with "
    "250 Hz physics (x5_env.py). First-action and motion statistics include only moving layouts. "
    "A dash means unavailable or inapplicable. JSON retains the empty-loop timer.",
    "X5 total is the outer case timer from input recheck through process exit and audit "
    "(x5_suite.py, gpu_validation.py). Case totals exclude shared startup and inter-case work. "
    "Different layouts and detector lifecycles preclude a paired speed comparison.",
)


def require(test, reason):
    if not test:
        raise ValueError(reason)


def seconds(record, key):
    value = record[key]
    require(type(value) in (int, float) and math.isfinite(value) and value >= 0,
            f"invalid duration: {key}")
    return value


class Archive:
    """Keep the relative names and SHA-256 of every JSON input used."""

    def __init__(self, folder):
        self.folder = Path(folder)
        self.hashes = {}

    def read(self, name):
        data = (self.folder / name).read_bytes()
        self.hashes[name] = hashlib.sha256(data).hexdigest()
        return json.loads(data)


def g1_cases(archive):
    trials = archive.read("campaign_00.json")["trials"]
    require([r["name"] for r in trials] == ["g1_color_a", "g1_color_b"], "G1 campaign order")
    rows = []
    for i, trial in enumerate(trials):
        name = trial["name"]
        live, execution = f"live_{name}", f"exec_{name}"
        cloud = archive.read(f"{live}/summary.json")
        score = archive.read(f"{live}/physics.json")
        measured = archive.read(f"{execution}/summary.json")
        started = archive.read(f"{execution}/started.json")
        launch = archive.read(f"{live}/started.json")
        archive.read(f"{live}/precommit.json")
        require(cloud["task"] == score["task"] == name and launch["sequence"] == i
                and archive.hashes[f"{live}/precommit.json"] == trial["precommit_sha256"]
                and launch["precommit_sha256"] == trial["precommit_sha256"] == cloud["precommit_sha256"]
                and cloud["status"] == "received" and cloud["valid"] is True and cloud["attempts"] == 1
                and score["decision"] == cloud["decision"] == measured["decision"]
                and started["plan_sha256"] == score["plan_sha256"] == measured["plan_sha256"]
                and measured["complete"] is True and measured["passed"] is score["task_success"],
                f"{name}: unbound execution")
        steps, hz = measured["steps"], measured["hz"]
        sim = seconds(measured, "simulation_s")
        require(type(steps) is int and steps > 0 and hz == 240
                and math.isclose(steps / hz, sim, abs_tol=1e-8), f"{name}: simulation clock")
        row = dict(task=name, success=score["task_success"], steps=steps, hz=hz, simulation_s=sim,
                   first_rgb_to_response_s=seconds(cloud, "first_rgb_to_response_s"),
                   first_text_from_launch_s=seconds(cloud, "first_text_from_launch_s"),
                   cloud_elapsed_s=seconds(cloud, "elapsed_s"), cold_start_s=seconds(measured, "cold_start_s"),
                   setup_s=seconds(measured, "setup_s"), executor_elapsed_s=seconds(measured, "elapsed_s"),
                   end_to_end_wall_s=None)
        require(row["setup_s"] <= row["executor_elapsed_s"]
                and row["first_text_from_launch_s"] <= row["cloud_elapsed_s"], f"{name}: timer nesting")
        rows.append(row)
    return rows


def x5_case(archive, series, outer):
    gpu = series == VALIDATION
    i = outer["layout"]
    run = f"x5_{series.removeprefix('x5_')}_{i}"
    case = f"{run}/x5_d{i}"
    summary = archive.read(f"{case}/summary.json")
    pred = archive.read(f"{case}/dino.json")
    results = archive.read(f"{run}/results.json")
    require(summary["layout"] == i and summary["paused"] is True and summary["mode"] == "dino"
            and results["attempts"] == [summary] and not results["not_started"]
            and summary["detection"] == pred and pred["warm"] is gpu
            and pred["device"] == ("cuda" if gpu else "cpu"), f"{run}: detection or trial mismatch")
    count = summary["steps"]
    require(type(count) is int and 0 <= count == outer["steps"] <= summary["planned"] <= 200
            and summary["success"] is (outer["status"] == "success")
            and summary["success"] is (summary["reward"] > .999 and count > 0)
            and outer["reward"] == summary["reward"], f"{run}: outcome mismatch")
    row = dict(layout=i, status=outer["status"], steps=count, total_s=seconds(outer, "total_s"),
               model_load_s=seconds(pred, "model_load_s"), inference_s=seconds(pred, "inference_s"))
    for key in START + CONTROL[:-1]:
        row[key] = None if key == "first_action_s" and not count else seconds(summary, key)
    require(row["simulation_s"] == count / 25 and row["first_action_s"] == summary["first_action_s"]
            == outer["first_s" if gpu else "first_action_s"], f"{run}: command clock")
    if gpu:
        receipt = archive.read(f"{case}/receipt.json")
        ready = archive.read(f"{case}/ready.json")
        row.update(roundtrip_s=seconds(receipt, "roundtrip_s"), worker_s=seconds(pred, "worker_s"))
        require(ready == pred["binding"] and ready["layout"] == i
                and receipt["request"] == pred["request_sha256"] == archive.hashes[f"{case}/ready.json"]
                and receipt["prediction"] == archive.hashes[f"{case}/dino.json"]
                and row["model_load_s"] == 0
                and row["inference_s"] <= row["worker_s"] <= row["roundtrip_s"] <= row["perception_wall_s"]
                and outer["inference_s"] == row["inference_s"] and outer["roundtrip_s"] == row["roundtrip_s"]
                and outer["perception_s"] == row["perception_wall_s"]
                and outer["planning_s"] == row["planning_wall_s"], f"{run}: GPU request mismatch")
    else:
        require(outer["motion_s"] == row["motion_wall_s"]
                and row["model_load_s"] + row["inference_s"] <= row["perception_wall_s"],
                f"{run}: CPU detector mismatch")
    # These lower bounds use disjoint intervals only. Uninstrumented gaps
    # (file writes, imports and teardown) are not reconstructed.
    ready_at = row["perception_wall_s"] + row["planning_wall_s"]
    motion_at = row["first_action_s"] if count else ready_at
    require(ready_at <= motion_at and motion_at + row["motion_wall_s"] <= row["wall_s"]
            and sum(row[k] for k in START) + row["wall_s"] <= row["total_s"],
            f"{run}: timer nesting")
    return row


def stats(rows, key):
    values = [r[key] for r in rows if r[key] is not None and (key != "motion_wall_s" or r["steps"])]
    return dict(n=len(values), median=statistics.median(values) if values else None,
                mean=statistics.fmean(values) if values else None,
                min=min(values, default=None), max=max(values, default=None))


def local_repeats(archive):
    series = archive.read("g1_timed01/results.json")
    runs = series["runs"]
    keys = ("plan_wall_s", "process_wall_s", "total_wall_s", "cold_start_s", "setup_s", "elapsed_s")
    require(series["clock"] == "time.perf_counter_ns" and
            series["order"] == "".join(r["case"] for r in runs) == "abba", "changed repeat order")
    for r in runs:
        folder = "live_g1_color_" + r["case"]
        original = archive.read(folder + "/physics.json")
        require(r["trace_sha256"] == original["trace_sha256"] and
                r["decision"] == original["decision"] and
                r["source_sha256"] == archive.hashes[folder + "/summary.json"] and
                r["cloud_calls"] == r["physical_robot_commands"] == 0,
                "repeat not bound to the original simulation")
        require(r["complete"] and r["passed"] and r["home"] and
                r["transported"] == r["placed"] == 4, "changed repeat outcome")
        require(r["hz"] == 240 and r["steps"] == 13758 == sum(n for _, _, n in r["phases"])
                and all(type(n) is int and n > 0 for _, _, n in r["phases"])
                and r["simulation_s"] == r["steps"] / r["hz"], "repeat simulation clock")
        plan, process, total, cold, setup, elapsed = (seconds(r, k) for k in keys)
        require(plan > 0 and cold > 0 and 0 < setup <= elapsed and cold + elapsed <= process
                and abs(plan + process - total) < 1e-8, "repeat timer boundaries")
    return dict(rows=runs, stats={k: stats(runs, k) for k in keys})


def x5_series(archive, series, ids):
    manifest = archive.read(f"{series}/manifest.json")
    results = archive.read(f"{series}/results.json")
    require(manifest["ids"] == ids == [r["layout"] for r in results["rows"]]
            and results["registered"] == len(ids)
            and results["manifest_sha256"] == archive.hashes[f"{series}/manifest.json"],
            f"{series}: roster or manifest mismatch")
    rows = []
    for outer in results["rows"]:
        require(outer == archive.read(f"{series}/case_{outer['layout']}.json"), f"{series}: case changed")
        rows.append(x5_case(archive, series, outer))
    successes = sum(r["status"] == "success" for r in rows)
    require(successes == results["successes"], f"{series}: count mismatch")
    detector = ("model_load_s", "inference_s")
    shared = threshold = None
    if series == VALIDATION:
        require(manifest["reference"] == archive.hashes[f"{REFERENCE}/manifest.json"], "validation reference")
        cold = archive.read(f"{series}/startup.json")
        shared = {key: seconds(cold, key) for key in ("setup_s", "load_s", "warmup_s")}
        require(manifest["first_action_threshold_s"] == 20, "validation deadline changed")
        met = [r["first_action_s"] is not None and r["first_action_s"] <= 20 for r in rows]
        require(all(r["within_20_s"] is ok for r, ok in zip(results["rows"], met)), "validation deadline count")
        threshold = sum(met)
        detector = ("inference_s", "worker_s", "roundtrip_s")
    return dict(rows=rows, successes=successes, shared_startup=shared, command_hz=25, physics_hz=250,
                within_20_s=threshold, no_action_layouts=[r["layout"] for r in rows if r["first_action_s"] is None],
                sum_case_totals_s=math.fsum(r["total_s"] for r in rows),
                stats={k: stats(rows, k) for k in START + detector + CONTROL})


def report(evidence=EVIDENCE):
    archive = Archive(evidence)
    g1 = g1_cases(archive)
    x5 = {name: x5_series(archive, name, list(ids))
          for name, ids in ((REFERENCE, range(6)), (VALIDATION, range(12, 15)))}
    return dict(g1=g1, g1_repeats=local_repeats(archive), x5=x5, notes=NOTES, input_sha256=archive.hashes)


def fmt(x):
    if x is None:
        return "-"
    return f"{x:.3f}" if isinstance(x, float) else str(x)


def table(lines, labels, values):
    lines.extend(["", "| " + " | ".join(labels) + " |", "|" + "---|" * len(labels)])
    lines.extend("| " + " | ".join(map(fmt, row)) + " |" for row in values)


def markdown(data):
    lines = ["# Archived simulation timings", "", "## AgiBot G1, seconds"]
    labels = ("Task", "RGB to reply", "Launch to text", "Cloud elapsed", "Kit cold", "Setup",
              "Executor elapsed", "Steps", "Hz", "Sim time", "End to end")
    keys = ("task", "first_rgb_to_response_s", "first_text_from_launch_s", "cloud_elapsed_s",
            "cold_start_s", "setup_s", "executor_elapsed_s", "steps", "hz", "simulation_s", "end_to_end_wall_s")
    table(lines, labels, ([r[k] for k in keys] for r in data["g1"]))
    local = data["g1_repeats"]
    keys = list(local["stats"])
    lines.extend(["", "## G1 local repeats from stored decisions", "",
                  "No cloud calls. All four runs placed 4/4 blocks and returned home."])
    table(lines, ["Run", *keys], ([f"{i} {r['case'].upper()}", *(r[k] for k in keys)]
                                  for i, r in enumerate(local["rows"], 1)))
    summary = local["stats"]["total_wall_s"]
    lines.extend(["", f"Local wall time {fmt(summary['median'])} s median "
                  f"({fmt(summary['min'])} to {fmt(summary['max'])} s)."])
    for name, group in data["x5"].items():
        shared, rows = group["shared_startup"], group["rows"]
        mode = "resident GPU detector" if shared else "cold CPU detector"
        lines.extend(["", f"## X5 layouts {rows[0]['layout']}-{rows[-1]['layout']}, {mode} (`{name}`)", "",
                      f"{group['command_hz']} Hz commands, {group['physics_hz']} Hz physics. "
                      f"Successes {group['successes']}/{len(rows)}. "
                      f"First actions {group['stats']['first_action_s']['n']}/{len(rows)}. "
                      f"Sum of outer case timers {fmt(group['sum_case_totals_s'])} s."])
        if shared:
            lines.extend(["", f"First action within 20 s on {group['within_20_s']}/{len(rows)} layouts.",
                          f"Once per validation run, setup {fmt(shared['setup_s'])} s, "
                          f"model load {fmt(shared['load_s'])} s, warm-up detection {fmt(shared['warmup_s'])} s."])
        metrics = group["stats"]
        early = [k for k in metrics if k not in CONTROL]
        table(lines, ["ID", *early], ([r["layout"], *(r[k] for k in early)] for r in rows))
        table(lines, ["ID", "Outcome", "Steps", *CONTROL],
              ([r["layout"], r["status"], r["steps"],
                *(None if k == "motion_wall_s" and not r["steps"] else r[k] for k in CONTROL)] for r in rows))
        table(lines, ["Timer (s)", "n", "Median", "Mean", "Min", "Max"],
              ([k, s["n"], s["median"], s["mean"], s["min"], s["max"]] for k, s in metrics.items()))
    lines.extend(["", "## Timer definitions", "", *(f"- {s}" for s in data["notes"]), "",
                  "Use `--json` for unrounded values and SHA-256 digests of the evidence files."])
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="Read archived G1 and X5 timings without running a simulation.")
    parser.add_argument("--evidence", type=Path, default=EVIDENCE)
    parser.add_argument("--json", action="store_true", help="emit full precision and input hashes")
    args = parser.parse_args()
    data = report(args.evidence)
    print(json.dumps(data, indent=2, allow_nan=False) if args.json else markdown(data))


if __name__ == "__main__":
    main()
