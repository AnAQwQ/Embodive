"""Recompute the three physics checks from frozen plans and 240 Hz JSONL traces.

    ../G1-GenieSim/.probe/bin/python -B g1_bins_audit.py

Returns nonzero for missing files, changed controls, mismatched poses or
failed checks. The swapped trial should move correctly and fail the original
semantic answer key. The open-gripper control should move nothing into bins.
"""
import hashlib
import json
import math
from collections import deque
import sys

import numpy as np

if __package__:
    from . import g1_bins_suite as suite, g1_bins_sim as sim
else:
    import g1_bins_suite as suite
    import g1_bins_sim as sim


def check(condition, msg):
    if not condition:
        raise ValueError(msg)


def commanded(plan):
    """Independent expansion of the full declared path, including rests."""
    prev = dict(plan["initial"]["joints"])
    for _ in range(240):
        yield plan["ids"][0], "initial_settle", {}
    for job in plan["jobs"]:
        for phase, dt, targets in job["path"]:
            n = round(240*dt)
            for i in range(1, n+1):
                alpha = .5 - .5*math.cos(math.pi*i/n)
                yield job["id"], phase, {k:prev[k]+(v-prev[k])*alpha for k,v in targets.items()}
            prev.update(targets)
    for _ in range(240):
        yield plan["ids"][-1], "final_settle", {}


def inspect(tag):
    root = suite.RESULTS/tag
    plan = suite.read(root/"plan.json")
    summary = suite.read(root/"summary.json")
    check(summary["complete"] and summary["hz"] == 240, tag+" incomplete")
    check(summary["plan_sha256"] == suite.sha(root/"plan.json") ==
          suite.read(root/"started.json")["plan_sha256"], tag+" plan changed")
    check(summary["executor_sha256"] == suite.sha(suite.HERE/"g1_bins_sim.py"), tag+" executor")
    check(summary["physical_robot_commands"] == summary["cloud_calls"] == 0, tag+" isolation")
    ids = plan["ids"]
    streak = dict.fromkeys(ids, 0)
    longest = dict.fromkeys(ids, 0)
    maximum = dict.fromkeys(ids, 0.)
    over_bin = {k:[] for k in ids}
    arms = {k:hashlib.sha256() for k in ids}
    initial = None
    final = deque(maxlen=120)
    commands = iter(commanded(plan))
    count = 0
    with (root/"steps.jsonl").open() as stream:
        for count, line in enumerate(stream, 1):
            row = json.loads(line)
            key, phase, cmd = next(commands)
            check(row["item"] == key and row["phase"] == phase and row["t"] == count/240,
                  f"{tag} phase/time at step {count}")
            check(cmd.keys() == row["cmd"].keys() and all(abs(v-row["cmd"][k]) < 1e-12 for k,v in cmd.items()),
                  f"{tag} trajectory mismatch at step {count}")
            relevant = {k:v for k,v in row["cmd"].items() if "_arm_" in k}
            arms[key].update(json.dumps([phase,relevant],sort_keys=True).encode())
            if count == 240:
                initial = row
            if initial is None:
                continue
            check(row["obj"] == row["scene"][key][:3], tag+" tracked body")
            both = all(any(name.startswith(f"/G1/gripper_{row['hand']}_{pad}") for name in row["contacts"])
                       for pad in ("inner","outer"))
            check(row["both"] == both, tag+" contacts")
            dz = row["scene"][key][2] - initial["scene"][key][2]
            maximum[key] = max(maximum[key], dz)
            streak[key] = streak[key]+1 if dz > .05 and both else 0
            longest[key] = max(streak[key], longest[key])
            if phase == "over_bin":
                over_bin[key].append((both, dz))
            final.append(row)
    check(next(commands, None) is None and count == summary["steps"], tag+" missing samples")
    # The rigid-link log is sampled at 30 Hz while poses are logged at 240 Hz.
    # The last recorded link frame can precede the end of the hold by 7 ticks.
    last_links = next(row["links"] for row in reversed(final) if "links" in row)
    home_error = max(float(np.linalg.norm(np.subtract(last_links[k], v)))
                     for k,v in initial["links"].items())
    check(home_error <= .015 and summary["home"], tag+" home")
    landed = {}
    transported = 0
    for job in plan["jobs"]:
        k = job["id"]
        landing = sim.landing(plan, job, final)
        landed[k] = landing["landed_bin"]
        check(landed[k] == summary["items"][k]["landed_bin"], tag+" landing")
        held = (sum(v[0] for v in over_bin[k])/len(over_bin[k]) >= .60 and over_bin[k][-1][1] > .025)
        transported += int(landing["placed"] and held and longest[k] >= 72)
    check(summary["transported"] == transported, tag+" inconsistent measured transport")
    if plan["open_control"]:
        check(transported == 0 and max(maximum.values()) < .005 and all(v is None for v in landed.values()),
              tag+" unexpected control lift or landing")
    else:
        check(transported == 4, tag+" incomplete transfer")
    return dict(steps=count, simulation_s=count/240, max_lift_mm={k:v*1000 for k,v in maximum.items()},
                bilateral_lift_s={k:v/240 for k,v in longest.items()}, landed=landed,
                home_max_link_error_mm=home_error*1000, transported=transported,
                semantic_match=summary["semantic_match"], wall_s=summary["elapsed_s"],
                arm_hashes={k:v.hexdigest() for k,v in arms.items()},
                sha256={p:suite.sha(root/p) for p in ("plan.json","summary.json","steps.jsonl","measured.usdc")})


def audit():
    frozen = suite.read(suite.RESULTS/"bins_frozen.json")
    declared = suite.read(suite.RESULTS/"bins_plans.json")
    exits = suite.read(suite.RESULTS/"bins_exits.json")
    check(suite.freeze() == frozen["sha256"], "source or code hashes changed")
    check(suite.plans() == declared["plan_sha256"], "plan hashes changed")
    check(frozen["time"] <= declared["time"] <= exits["time"], "incorrect freeze order")
    # The Kit app prints the task status immediately before app.close().
    # Fast shutdown may exit with 0 before Python reaches sys.exit(status).
    # Check the task verdict independently and preserve both values.
    status = {}
    for tag, expected in zip(suite.CASES, (0, 1, 0)):
        lines = (suite.RESULTS/(tag+".log")).read_text(errors="replace").splitlines()
        emitted = [int(l.split()[-1]) for l in lines if l.startswith("STATUS ")]
        check(emitted == [expected], tag+" unexpected evaluator status")
        status[tag] = emitted[0]
        check(exits["returncodes"][tag] in (0, expected), tag+" failed process")
        check(suite.read(suite.RESULTS/tag/"summary.json")["passed"] == (expected == 0),
              tag+" inconsistent summary")
    results = {tag:inspect(tag) for tag in suite.CASES}
    base, swap, negative = results.values()
    check(base["semantic_match"] and not swap["semantic_match"], "expected semantic mismatch on swap")
    check(base["arm_hashes"] == negative["arm_hashes"], "open-control arm commands differ")
    for field in ("arm_hashes","landed"):
        changed = {k for k in base[field] if base[field][k] != swap[field][k]}
        check(changed == {"2","3"}, "unexpected swap "+field)
    return dict(passed=True, same_arm_commands_open=True, swapped_ids=["2","3"],
                evaluator_status=status, process_returncodes=exits["returncodes"], trials=results)


if __name__ == "__main__":
    try:
        print(json.dumps(audit(), indent=2, allow_nan=False))
    except (OSError, KeyError, ValueError, StopIteration) as exc:
        sys.exit("Audit failed: " + repr(exc))
