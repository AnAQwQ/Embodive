"""Read-only evidence gate for two specific RoboDojo General Pickup archives.

Run from the Embodive root with Python 3.10 or later.
python -B -S -m tools.check_robodojo --embodive . --rua ../Skydive-RUA --dojo ../RoboDojo

This checks historical files only. No upstream code or policy is executed.
Exit 0 for matching evidence, 2 for invalid evidence, 3 for an inadmissible
comparison. --inspect checks integrity only and still reports ineligibility.
"""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys


IDS = tuple(range(6))
SERIES = "x5_reference01"
MANIFEST = "62b1395b8cd2752628fc21b10b8f6e1e47d506d50eba9de824efcf30bd3c4664"
RESULTS = "e2000b165cffc68eb1080ba4dd8a488f866c88847d8f52a2bcbd1b4e2a0adb90"
PAYLOAD = "97f37076531669545c624785078fc89482dcc2b88baf77c4e70cf8bd34066347"
TASK_PATH = "task/RoboDojo/tasks/general_pickup.py"
TASK_SHA = "05af8636e8975abc235ceafe57a8f7048a69f7da32f810ca985586d560586bc5"
RUA_REV = "bf8da46bf814eeee68ebde18b7a6bd31bfcdf2c5"
RUA_FILES = {
    "README.md": "087cfa279da655bd51dc3a9f39d308ee11ba7ab00f03131e42d43454d2c5340c",
    "USAGE.md": "572d6611363d5ceb0cab7c0ec3247192e789724e8176db6d30851324e0e25f24",
    "docs/robodojo/README.md": "2d75e89761110d5f56ec4b5c68e25005e9f6e2b80381ec93fb460b48e1f7b6f5",
    "docs/robodojo/episodes.csv": "9693ce5fc87eeafe53882b665f7250fb8d0213219e0bb56cfef5eb5cb736f50e",
    "docs/robodojo/timings.csv": "eb2dd50d77e14e6e1a4cea5ea6d0bb23b2b336d693e6f85bccfcabb274b170a9",
}
RUNS = ("Skydive-JSON", "Skydive-buttons", "DeepSeek-JSON", "DeepSeek-buttons")
# Only the labels are cross-walked. Short labels do not establish identical inputs.
LABEL = dict(zip(("mint green scissors", "lavender plastic shovel", "conch shell",
                  "white toy car", "blue race toy car", "mint green alarm clock"),
                 ("scissors", "shovel", "conch shell", "toy car", "race car", "alarm clock")))


def check(ok, why):
    if not ok:
        raise ValueError(why)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    value = json.loads(path.read_bytes())
    json.dumps(value, allow_nan=False)
    return value


def verify_files(root, expected):
    for name, digest in expected.items():
        check(sha(root / name) == digest, f"changed file {name}")


def revision(root):
    if not (root / ".git").exists():
        return None
    return subprocess.check_output(
        ["git", "--no-optional-locks", "-C", str(root), "rev-parse", "HEAD"],
        text=True, stderr=subprocess.DEVNULL).strip()


def read_csv(path):
    rows = list(csv.DictReader(io.StringIO(path.read_bytes().decode("utf-8"))))
    check(all(None not in r and None not in r.values() for r in rows), f"malformed CSV {path.name}")
    return rows


def check_csv(episodes, timings):
    """Cross-check the separate episode and decision tables, including non-executed replies."""
    groups = {(run, i): [] for run in RUNS for i in IDS}
    seen = set()
    for t in timings:
        key = t["run"], int(t["layout"])
        ticket = int(t["ticket"])
        check(key in groups and ticket > 0 and (key, ticket) not in seen, "foreign or duplicate ticket")
        seen.add((key, ticket))
        for field in ("decision_ms", "frame_to_execution_ms"):
            if field == "frame_to_execution_ms" and t[field] == "":
                continue
            check(math.isfinite(float(t[field])) and float(t[field]) >= 0, "invalid latency")
        groups[key].append(t)
    selected, visited = {}, set()
    for e in episodes:
        key = e["run"], int(e["layout"])
        check(key in groups and key not in visited, "foreign or duplicate episode")
        visited.add(key)
        cohort = groups[key]
        check(len(cohort) == int(e["decisions"]) <= int(e["invites"])
              and sum(t["frame_to_execution_ms"] != "" for t in cohort) == int(e["actions"]),
              "episode and timing counts disagree")
        check(0 <= int(e["hold"]) <= int(e["steps"]) <= 1500 and e["passed"] in ("0", "1"),
              "invalid outcome or control budget")
        if key[0] == RUNS[0]:
            selected[key[1]] = e
    check(visited == set(groups), "missing public episodes")
    valid = [r for r in timings if r["run"] == RUNS[0]]
    executed = [float(r["frame_to_execution_ms"]) for r in valid if r["frame_to_execution_ms"]]
    return selected, dict(episodes=len(episodes), valid_decisions=len(timings),
                          selected=RUNS[0], selected_episodes=len(selected),
                          selected_invites=sum(int(e["invites"]) for e in selected.values()),
                          selected_decisions=len(valid), selected_executions=len(executed),
                          median_valid_reply_ms=statistics.median(float(t["decision_ms"]) for t in valid),
                          median_executed_frame_ms=statistics.median(executed))


def public_archive(root):
    verify_files(root, RUA_FILES)
    rev = revision(root)
    check(rev in (None, RUA_REV), "unexpected RUA checkout revision")
    folder = root / "docs" / "robodojo"
    episodes, counts = check_csv(read_csv(folder / "episodes.csv"), read_csv(folder / "timings.csv"))
    # Protocol facts from the hash-bound README files. Unknown fields stay unknown.
    return dict(revision=rev, source_sha256=RUA_FILES, audit=counts,
                conditions=dict(task="general_pickup", robot="ARX X5 dual", isaac="5.1",
                                seed=0, hz=25, cap=1500, advance_during_inference=True,
                                policy_views=["head", "left", "right"], image_stride=4,
                                action="direct JSON moves with generic IK", timing="control loop only",
                                policy="Skydive low, continuous WebRTC"),
                cases=[dict(layout=i, label=episodes[i]["object"],
                            recorded_steps=int(episodes[i]["steps"])) for i in IDS])


def current_archive(project, dojo=None):
    evidence = project / "evidence"
    series = evidence / SERIES
    verify_files(series, {"manifest.json": MANIFEST, "results.json": RESULTS})
    m, res = read(series / "manifest.json"), read(series / "results.json")
    source = project / "experiments" / "x5"
    # The archived server checkout predates the experiments/x5 directory.
    verify_files(source if source.is_dir() else project, m["hashes"])
    check(m["ids"] == m["reset_seeds"] == list(IDS) and m["paused"] and m["cap"] == 200,
          "unexpected X5 protocol")
    if dojo is not None:
        check(revision(dojo) in (None, m["revision"]), "unexpected RoboDojo revision")
        verify_files(dojo, {**m["assets"], TASK_PATH: TASK_SHA})
    payload = hashlib.sha256()
    cases = []
    for i in IDS:
        run = evidence / f"{SERIES}_{i}"
        case = run / f"x5_d{i}"
        for p in (run / "protocol.json", run / "results.json", case / "obs.json", case / "camera.json",
                  case / "warmup.json", case / "summary.json", case / "dino.json", case / "plan.json",
                  case / "head.png"):
            payload.update(bytes.fromhex(sha(p)))
        protocol, results = read(run / "protocol.json"), read(run / "results.json")
        s, obs = read(case / "summary.json"), read(case / "obs.json")
        row = read(series / f"case_{i}.json")
        check(protocol["options"]["layouts"] == protocol["reset_seeds"] == [i]
              and protocol["hashes"] == m["hashes"] and protocol["config_seed"] == m["config_seed"]
              and row == res["rows"][i] and row["layout"] == s["layout"] == i
              and results["attempts"] == [s] and not results["not_started"], f"layout {i} identity")
        check(s["task"] == "general_pickup" and s["mode"] == "dino" and s["paused"]
              and s["native_limit"] == m["cap"] and s["simulation_s"] == s["steps"] / 25
              and 0 <= s["steps"] <= s["planned"] <= m["cap"]
              and s["success"] is (s["reward"] > .999 and s["steps"] > 0)
              and s["success"] is (row["status"] == "success"), f"layout {i} protocol")
        check(s["instruction"] == obs["instruction"] and s["head_sha256"] == sha(case / "head.png")
              and s["plan_sha256"] == sha(case / "plan.json") and s["detection"] == read(case / "dino.json")
              and s["detection"]["weights_sha256"] == m["detector"]["model.safetensors"],
              f"layout {i} bindings")
        label = LABEL[obs["instruction"].removeprefix("Pick up the ").removesuffix(" by 10 cm.")]
        layout_path = f"Assets/Eval_Layout/RoboDojo/arx_x5/0/general_pickup_{i}.json"
        cases.append(dict(layout=i, label=label, recorded_steps=s["steps"],
                          layout_sha256=m["assets"][layout_path],
                          reset_seed=protocol["reset_seeds"][0], instruction=obs["instruction"],
                          head_sha256=s["head_sha256"], camera_sha256=sha(case / "camera.json"),
                          state_and_task_sha256=sha(case / "obs.json")))
    check(payload.hexdigest() == PAYLOAD, "changed X5 input or result")
    return dict(manifest_sha256=MANIFEST, results_sha256=RESULTS, payload_sha256=PAYLOAD,
                dojo_files_verified=dojo is not None,
                conditions=dict(task="general_pickup", robot="ARX X5 dual", isaac="5.1",
                                seed=m["config_seed"], hz=25, cap=m["cap"],
                                advance_during_inference=not m["paused"], policy_views=["head"],
                                image_stride="single decision frame", action="scripted joint sequence",
                                timing="cold process and audit", policy="CPU Grounding DINO and local IK",
                                dojo_revision=m["revision"], native_task_sha256=TASK_SHA if dojo else None,
                                wall_deadline_s=m["deadline_s"], fresh_process=m["independent_processes"]),
                cases=cases)


def compare_fields(left, right, required):
    unknown = [k for k in required if left.get(k) is None or right.get(k) is None]
    different = [k for k in required if k not in unknown and left[k] != right[k]]
    return dict(unknown=unknown, different=different,
                same=[k for k in required if k not in unknown + different])


def gate(rua, local):
    """A label match alone cannot establish a common observation or control clock."""
    fields = ("task", "robot", "isaac", "seed", "hz", "cap", "advance_during_inference",
              "policy_views", "image_stride", "action", "timing", "dojo_revision",
              "native_task_sha256", "wall_deadline_s", "fresh_process")
    global_check = compare_fields(rua["conditions"], local["conditions"], fields)
    inputs = ("label", "layout_sha256", "reset_seed", "instruction", "head_sha256",
              "camera_sha256", "state_and_task_sha256", "scene_reset_sha256")
    pairs = []
    for archive in (rua, local):
        check([row["layout"] for row in archive["cases"]] == list(IDS), "unmatched roster")
    for a, b in zip(rua["cases"], local["cases"]):
        over_budget = (a["recorded_steps"] > local["conditions"]["cap"]
                       if "recorded_steps" in a else None)
        pairs.append(dict(layout=a["layout"], label=a["label"], rua_exceeds_x5_cap=over_budget,
                          **compare_fields(a, b, inputs)))
    missing = []
    if not rua.get("native_executor_sha256") or not rua.get("session_config_sha256"):
        missing.append("RUA Isaac runner and original execution configuration")
    if not rua.get("evaluator_manifest_sha256"):
        missing.append("evaluator, asset, and reset provenance for the published RUA episodes")
    if not all(a.get("observation_and_clock_log_sha256") for a in (rua, local)):
        missing.append("common observation and clock records from both native controllers")
    eligible = (not missing and all(p["rua_exceeds_x5_cap"] is False for p in pairs)
                and all(not (c["unknown"] or c["different"]) for c in [global_check, *pairs]))
    return dict(eligible=eligible, protocol=global_check, layouts=pairs, unavailable=missing,
                decision="Ready for review." if eligible else
                         "Refuse paired scores, speed ratios and parity claims.")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--embodive", type=Path, required=True, help="Embodive project root")
    parser.add_argument("--rua", type=Path, required=True, help="pinned upstream source or checkout")
    parser.add_argument("--dojo", type=Path, help="also verify native task and layout files")
    parser.add_argument("--inspect", action="store_true", help="exit 0 for intact data even when ineligible")
    args = parser.parse_args(argv)
    try:
        local = current_archive(args.embodive, args.dojo)
        public = public_archive(args.rua)
        result = gate(public, local)
    except (OSError, ValueError, TypeError, LookupError, csv.Error, subprocess.SubprocessError) as exc:
        print(f"Invalid or missing evidence: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(dict(rua=public, x5=local, comparison=result), indent=2, allow_nan=False))
    return 0 if args.inspect or result["eligible"] else 3


if __name__ == "__main__":
    raise SystemExit(main())
