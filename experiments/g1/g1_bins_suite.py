"""Freeze and run the three declared simulation-only sorting conditions once."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
RESULTS = HERE/"results"
ROOT = HERE.parent/"G1-GenieSim"
SOURCE = RESULTS/"sort_20261217_014402"
CASES = {
    "bins_primary": ("24|3|1", []),
    "bins_swapped": ("34|2|1", ["--decision", "34|2|1"]),
    "bins_open": ("24|3|1", ["--open-control"]),
}


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def freeze():
    files = [HERE/k for k in ("g1_bins.py", "g1_bins_sim.py", "g1_bins_suite.py")]
    files += [ROOT/k for k in ("launch.sh", "run_isaac.py", "stage_g1.py", "batch_cups.py",
                               "cup_path.py", "task_assets.py", "measured_replay.py",
                               "GenieSimAssets/robot/G1_omnipicker/robot.usda")]
    files += [SOURCE/k for k in ("precommit.json", "summary.json")]
    return {str(k.relative_to(HERE.parent)):sha(k) for k in files}


def read(path):
    return json.loads(path.read_text())


def record(name, data):
    with (RESULTS/name).open("x") as out:
        json.dump(data, out, indent=2, sort_keys=True, allow_nan=False)


def plans():
    actual = {k:read(RESULTS/k/"plan.json") for k in CASES}
    first = actual["bins_primary"]
    same_keys = ("ids", "initial", "size_m", "mass_kg", "bin_centers", "bin_half_inner",
                 "deck_z", "labels", "offset_m", "precommit_sha256", "source_summary_sha256")
    if first["ids"] != ["3","2","1","4"]:
        raise ValueError("source order mismatch")
    for tag, p in actual.items():
        if (any(p[k] != first[k] for k in same_keys) or
                p["decision"] != CASES[tag][0] or p["recorded_decision"] != "24|3|1" or
                p["open_control"] != (tag == "bins_open") or p["counterfactual"] != (tag == "bins_swapped")):
            raise ValueError("plan mismatch "+tag)
        if len(p["jobs"]) != 4:
            raise ValueError("missing object")
    for b, s, n in zip(*(x["jobs"] for x in actual.values())):
        if any(b[key] != s[key] or b[key] != n[key] for key in ("id", "source", "arm", "jaw", "slot")):
            raise ValueError("initial conditions differ")
        changed = b["id"] in ("2","3")
        if (b["destination"] != s["destination"]) != changed or (b["path"] != s["path"]) != changed:
            raise ValueError("swapping assignments did not change corresponding arm commands")
        if b["destination"] != n["destination"] or len(b["path"]) != len(n["path"]):
            raise ValueError("negative control changed target or length")
        for (phase, dt, cmd), row in zip(b["path"], n["path"]):
            if row != [phase, dt, {**cmd, b["jaw"]:.785}]:
                raise ValueError("negative control changed more than the jaw")
    return {tag:sha(RESULTS/tag/"plan.json") for tag in CASES}


def main():
    pinned = freeze()
    if any((RESULTS/key).exists() for key in CASES):
        raise RuntimeError("a declared condition already exists")
    record("bins_frozen.json", dict(conditions=CASES, sha256=pinned, time=time.time(),
            measurement="Four surrogate rigid blocks. One fixed recorded decision. No live inference."))
    for tag, (_, flags) in CASES.items():
        with (RESULTS/(tag+".log")).open("x") as log:
            subprocess.run([sys.executable,"-B","-u","g1_bins.py",tag,"--plan-only",*flags],
                           cwd=HERE,stdout=log,stderr=subprocess.STDOUT,check=True)
    manifests = plans()
    record("bins_plans.json", dict(time=time.time(), plan_sha256=manifests))
    print("PLANS_FROZEN", manifests, flush=True)
    exits = {}
    for tag in CASES:
        if freeze() != pinned or plans() != manifests:
            raise ValueError("code or plan changed since freeze")
        with (RESULTS/(tag+".log")).open("a") as log:
            result = subprocess.run([sys.executable,"-B","-u","g1_bins.py",tag,"--from-plan"],
                                    cwd=HERE,stdout=log,stderr=subprocess.STDOUT)
        exits[tag] = result.returncode
        print("CASE_END", tag, result.returncode, flush=True)
    record("bins_exits.json", dict(time=time.time(), returncodes=exits))


if __name__ == "__main__":
    main()
