"""Run frozen G1 assignments on a new CPU PhysX stage. Simulator only.

    python3 -B execute_native.py --historical g1_color_a
    python3 -B execute_native.py g1_color_a

The historical smoke test uses a previous, non-RTX decision. Production input
is a completed real_batch record in native_live/<task>. No model call, camera
replay, login or robot control. Physics and RTX run in separate processes.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time


HERE = Path(__file__).resolve().parent
BRIDGE = Path(os.getenv("G1_BRIDGE", HERE.parent.parent/"G1-Bridge")).resolve()
ROOT = Path(os.getenv("G1_FIXTURE", HERE.parent.parent/"G1-GenieSim")).resolve()
HEAD = HERE/"run03"
VIEW = ["2","3","4","1"]
SLOTS = ["car","watch","camera"]
SHOULDERS = {"idx21_arm_l_joint1", "idx61_arm_r_joint1"}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_text())


def write(path, data):
    with path.open("x") as out:
        json.dump(data, out, indent=2, allow_nan=False)
        out.write("\n")


def require(valid, message):
    if not valid:
        raise ValueError(message)


def check_source(folder, task, historical):
    pre = read(folder/"precommit.json")
    res = read(folder/"summary.json")
    require(res["precommit_sha256"] == sha(folder/"precommit.json"), "precommit mismatch")
    require(pre["task"] == res["task"] == task and pre["mode"] == "g1", "task mismatch")
    require(res["valid"] is True and res["status"] == "received" and
            res["hardware_commands"] == 0 and res["attempts"] == 1, "unverified response")
    require(pre["ids"] == ["3","2","1","4"] and pre["view"] == VIEW and
            pre["slots"] == SLOTS, "fixture assignment changed")
    raw = res["raw_action"]
    require(type(raw) is str and re.fullmatch(r"[1-4]{2}\|[1-4]\|[1-4]", raw) and
            sorted(raw.replace("|","")) == list("1234"), "invalid partition")
    decoded = "".join(VIEW[int(c)-1] if c!="|" else c for c in raw)
    require(decoded == res["decision"], "visual index mapping mismatch")
    head = read(HEAD/"summary.json")
    require(head["success"] and head["camera_path"] == "/G1/head_link2/Head_Camera" and
            head["resolution"] == [1280,800] and head["clock"]["physics_steps"] == 242,
            "unexpected head reference")
    require(sha(BRIDGE/"g1_bins_sim.py") == head["scene_builder_sha256"] and
            sha(ROOT/"stage_g1.py") == head["head_stage_sha256"], "stage code changed")
    require(set(head["initial_joint_overrides"]) == SHOULDERS, "missing observed shoulders")
    if not historical:
        require(pre["image_sha256"] == head["files"]["head.png"] == sha(HEAD/"head.png")
                and pre["native_rgb_sha256"] == head["stats"]["rgb_sha256"]
                and pre["original_size"] == head["resolution"]
                and pre["transform"] == "1152x720, black 64px sides", "not a run03 image")
    return pre, res, head


# Insert only startup and safety checks. Keep planning, contact gating,
# placement checks and final scoring in the original controller.
RESTORE = '''
            first = plan["jobs"][0]
            home = plan["controller_home"]
            obs = plan["observation"]
            targets = {name:home[name] for name in obs["joint_overrides"]}
            reference = {job["id"]: np.array([*job["source"], plan["deck_z"]+plan["size_m"][2]/2])
                         for job in plan["jobs"]}
            def error(row):
                return max(float(np.linalg.norm(reference[k]-row["scene"][k][:3])) for k in reference)
            report["observation"] = obs
            report["initial_xyz_error_m"] = error(settled[-1])
            save()
            if report["initial_xyz_error_m"] > .001 or any(r["touching_robot"] for r in settled):
                raise ValueError("initial scene mismatch or contact")
            returned = execute(first, [("observe_to_home", 1., targets), ("home_settle", .50, {})])
            drift = max(error(r) for r in returned)
            touched = any(r["touching_robot"] for r in returned)
            report["restoration"] = dict(steps=len(returned), max_xyz_error_m=drift,
                block_contact=touched, at_home_step=sim.i, interpolation="half cosine")
            save()
            if drift > .001 or touched or any(abs(v-state[k]) > 1e-7 for k,v in home.items()):
                raise ValueError("unsafe approach to original home")
'''


def adapt(src):
    for before, after in (
        ('source = Path(plan["source_dir"])', 'source = Path(__file__).resolve().parent/plan["source_dir"]'),
        ('[("initial_settle", 1., {})]', '[("initial_settle", 242/HZ, {})]'),
        ('            initial_home = track()', RESTORE+'            initial_home = track()'),
        ('for k,v in meta["joints"].items()', 'for k,v in plan["controller_home"].items()'),
        ('hz=HZ, model=meta["model"],', 'hz=HZ, model=Path(meta["model"]).name,'),
    ):
        require(src.count(before)==1, "review changed execution code")
        src = src.replace(before, after)
    compile(src, "g1_bins_sim.py", "exec")
    return src


def run(task, historical):
    src = BRIDGE/"results"/("live_"+task) if historical else HERE/"native_live"/task
    out = HERE/("history_physics" if historical else "native_physics")/task
    folder = out/"source"
    episode = out/"results/episode"
    out.mkdir(parents=True, exist_ok=False)
    folder.mkdir()
    for name in ("summary.json","precommit.json"):
        shutil.copyfile(src/name, folder/name)
    pre,res,head = check_source(folder, task, historical)
    # Store only relative paths in the retained planning and execution JSON.
    planner = (BRIDGE/"g1_bins.py").read_text()
    require(planner.count("source_dir=str(source)")==1, "review changed planner")
    (out/"g1_bins.py").write_text(planner.replace("source_dir=str(source)", 'source_dir="source"'))
    (out/"g1_bins_sim.py").write_text(adapt((BRIDGE/"g1_bins_sim.py").read_text()))
    fixture = read(HERE/"fixture/plan.json")
    # Compare the compact fixture to the exact initial fields of the original
    # camera stage. No historical destinations enter the new planning request.
    ref = BRIDGE/"results/exec_g1_color_a/plan.json"
    require(sha(ref)==head["plan_sha256"], "original camera plan changed")
    def layout(p):
        return {k:p[k] for k in fixture if k!="jobs"} | {
            "jobs":[{"id":j["id"],"source":j["source"]} for j in p["jobs"]]}
    require(layout(read(ref))==fixture, "fixture differs from observed layout")
    source_hash = sha(folder/"summary.json")
    record = dict(task=task, historical=historical, raw_action=res["raw_action"],
                  decision=res["decision"], simulation_only=True, hardware_commands=0,
                  cloud_calls=0, status="started", precommit_sha256=res["precommit_sha256"],
                  source_summary_sha256=source_hash, image_sha256=pre["image_sha256"],
                  rgb_sha256=pre["rgb_sha256"], native_rgb_sha256=pre.get("native_rgb_sha256"),
                  scene_builder_sha256=head["scene_builder_sha256"],
                  original_planner_sha256=sha(BRIDGE/"g1_bins.py"),
                  script_sha256=sha(Path(__file__)), executor_sha256=sha(out/"g1_bins_sim.py"),
                  head_summary_sha256=sha(HEAD/"summary.json"), fixture_sha256=sha(HERE/"fixture/plan.json"),
                  app_sha256=sha(ROOT/"run_isaac.py"), planner_sha256=sha(out/"g1_bins.py"),
                  evaluation="separate fresh PhysX stage matching observation layout")
    write(out/"started.json", record)
    env = {"PATH":"/usr/bin:/bin", "HOME":str(Path.home()), "LANG":"C.UTF-8",
           "PYTHONNOUSERSITE":"1", "PYTHONDONTWRITEBYTECODE":"1", "PYTHONUNBUFFERED":"1",
           "PXR_USDC_EMIT_DEPRECATION_WARNINGS":"0"}
    cmd=[sys.executable,"-B",str(out/"g1_bins.py"),"episode","--source",str(folder),"--root",str(ROOT)]
    def call(option):
        with (out/(option[2:]+".log")).open("xb") as sink:
            return subprocess.run(cmd+[option], cwd=out, env=env,
                                  stdout=sink, stderr=subprocess.STDOUT, timeout=480).returncode
    start = time.monotonic()
    require(call("--plan-only")==0, "IK failed")
    plan = read(episode/"plan.json")
    require(layout(plan)==fixture and plan["decision"]==res["decision"] and
            plan["source_summary_sha256"]==source_hash and not plan["counterfactual"]
            and not plan["open_control"], "new plan mismatch")
    plan["controller_home"] = dict(plan["initial"]["joints"])
    changes = head["initial_joint_overrides"]
    for name,entry in changes.items():
        require(entry["original_rad"] == plan["controller_home"][name], "home changed")
        plan["initial"]["joints"][name] = entry["observed_target_rad"]
    plan["observation"] = dict(joint_overrides=changes, settle_steps=242, restore_s=1.,
                              home_settle_s=.5, source_summary_sha256=sha(HEAD/"summary.json"),
                              capture_isaacsim=head["isaacsim_version"], camera_path=head["camera_path"])
    (episode/"plan.json").rename(episode/"home_plan.json")
    write(episode/"plan.json", plan)
    record["plan_sha256"] = sha(episode/"plan.json")
    record["planning_s"] = time.monotonic()-start
    print("PLAN",task,record["plan_sha256"],flush=True)
    rc = call("--from-plan")
    record.update(returncode=rc, elapsed_s=time.monotonic()-start, status="incomplete",
                  physical=False, task_success=False)
    if (episode/"summary.json").is_file():
        metrics = read(episode/"summary.json")
        require(metrics["plan_sha256"]==record["plan_sha256"]==sha(episode/"plan.json")
                and metrics["decision"]==res["decision"] and
                sha(folder/"summary.json")==source_hash and sha(src/"summary.json")==source_hash
                and sha(src/"precommit.json")==res["precommit_sha256"], "execution input changed")
        for name in ("backend","hz","complete","physical_completed","measured_picks","placed",
                     "transported","home","home_max_link_error_m","steps","simulation_s",
                     "semantic_match","initial_xyz_error_m","restoration","passed"):
            record[name]=metrics.get(name)
        record["summary_sha256"]=sha(episode/"summary.json")
        if metrics["complete"]:
            physical = bool(metrics["physical_completed"] and metrics["transported"]==4 and
                            metrics["home"] and metrics["initial_xyz_error_m"]<=.001 and
                            metrics["restoration"]["max_xyz_error_m"]<=.001 and
                            not metrics["restoration"]["block_contact"])
            require(metrics["semantic_match"]==res["semantically_correct"], "semantic score mismatch")
            record.update(status="complete",physical=physical,
                          semantic=metrics["semantic_match"],
                          task_success=physical and metrics["passed"] and rc==0,
                          trace_sha256=sha(episode/"steps.jsonl"),
                          replay_sha256=sha(episode/"measured.usdc"))
    write(out/"physics.json",record)
    print("RESULT",task,record["status"],record.get("transported"),record["task_success"],flush=True)
    return 0 if record["task_success"] else 1


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task",choices=["g1_color_a","g1_color_b"])
    parser.add_argument("--historical",action="store_true")
    args=parser.parse_args()
    sys.exit(run(args.task,args.historical))
