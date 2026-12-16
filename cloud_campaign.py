"""Offline staging and unattended evaluation of fixed simulation tasks.

Use a separate, already authorized real_batch.run_once worker. This module
never handles credentials. Each request is append-only and has a deadline.
"""
from pathlib import Path
import json
import math
import os
import subprocess
import shutil
import sys
import time
from real_batch import DATA, ROOT, G1, freeze, dump, sha

def read(p):
    return json.loads(p.read_text())

def code_hashes():
    return {f:sha((ROOT/f).read_bytes()) for f in (
        "g1_bins.py","g1_bins_sim.py","real_batch.py","cloud_campaign.py",
        "channel.py","rgb_adapter.py","sandbox_check.py","sort_live.py")}

def stage(names, index=0):
    if index<0 or index+len(names)>12:
        raise ValueError("session limit exceeded")
    return dict(index=index,version=code_hashes(),trials=freeze(names),
                reference=settled(DATA/"bins_primary") if any(name in G1 for name in names) else {},
                camera="oblique, from robot toward +X, image left is +Y. See g1_movie.py",
                xyz_tolerance_m=0.001,order="left to right",deadline_s=30*60)

def publish(folder,item,index):
    if not 0<=index<12:raise ValueError("budget")
    dest=folder/("batch-%02d"%index)
    tmp=dest.with_suffix(".tmp")
    dump(tmp,item)
    os.link(tmp,dest)
    tmp.unlink()

def dispatch(protocol,folder,deadline):
    if code_hashes()!=protocol["version"]:raise ValueError("changed executable code")
    for n,item in enumerate(protocol["trials"],start=protocol["index"]):
        if time.monotonic()+60>deadline:raise TimeoutError("batch time")
        out=DATA/("live_"+item["name"])
        if sha((out/"precommit.json").read_bytes())!=item["precommit_sha256"] or (out/"started.json").exists():
            raise ValueError("reused or changed trial")
        publish(folder,item,n)
        limit=min(deadline,time.monotonic()+85)
        while not (out/"summary.json").is_file():
            if time.monotonic()>limit:raise TimeoutError("worker")
            time.sleep(.25)
        result=read(out/"summary.json")
        if result["precommit_sha256"]!=item["precommit_sha256"] or not result["valid"]:
            raise ValueError("invalid decision")
        print("RESPONSE",item["name"],result["decision"],flush=True)
        yield out

def settled(folder):
    with (folder/"steps.jsonl").open() as f:
        last=None
        for line in f:
            r=json.loads(line)
            if r["phase"]!="initial_settle":break
            last=r
    if last is None:raise ValueError("no initial settle")
    return last["scene"]

def physical(out,protocol):
    if code_hashes()!=protocol["version"]:raise ValueError("changed arm controller")
    clouds=read(out/"summary.json")
    if clouds["task"] not in G1:raise ValueError("wrong task")
    tag="exec_"+clouds["task"]
    # Compose the unmodified frozen controller with an additional pre-motion
    # guard, isolated from the earlier control suite and its hash manifest.
    staging=ROOT/"results"/("controller_"+tag)
    staging.mkdir(exist_ok=False)
    shutil.copy2(ROOT/"g1_bins.py",staging/"g1_bins.py")
    original=(ROOT/"g1_bins_sim.py").read_text()
    hook='            initial_home = track()'
    if original.count(hook)!=1:raise ValueError("executor changed")
    guard=(
          "            reference = "+repr(protocol["reference"])+"\n"
          "            error = max(math.dist(reference[k][:3],settled[-1]['scene'][k][:3]) for k in '1234')\n"
          "            report['initial_xyz_error_m'] = error\n"
          "            save()\n"
          "            if not math.isfinite(error) or error > 0.001: raise ValueError('fixture reset drift')\n")
    (staging/"g1_bins_sim.py").write_text(original.replace(hook,guard+hook))
    log=DATA/(tag+".log")
    with log.open("xb") as sink:
        proc=subprocess.run([sys.executable,"-B",str(staging/"g1_bins.py"),tag,"--source",str(out),"--root",str(ROOT.parent/"G1-GenieSim")],
            cwd=ROOT,stdout=sink,stderr=subprocess.STDOUT,timeout=480,check=False)
    dest=DATA/tag
    if (staging/"results"/tag).exists(): (staging/"results"/tag).rename(dest)
    report=dict(task=clouds["task"],decision=clouds["decision"],semantic=clouds["semantically_correct"],
                returncode=proc.returncode,physical=False,task_success=False)
    if (dest/"summary.json").is_file():
        metrics=read(dest/"summary.json")
        actual,ref=settled(dest),protocol["reference"]
        error=max(math.dist(actual[k][:3],ref[k][:3]) for k in "1234")
        plan=read(dest/"plan.json")
        match=plan["source_summary_sha256"]==sha((out/"summary.json").read_bytes())
        good=(match and plan["decision"]==metrics["decision"]==clouds["decision"]
              and metrics.get("initial_xyz_error_m",1)==error and error<=protocol["xyz_tolerance_m"] and metrics["complete"]
              and metrics["physical_completed"] and metrics["transported"]==4 and metrics["home"])
        report.update(physical=good,task_success=good and report["semantic"],
                      max_reset_error_m=error,transported=metrics["transported"],
                      summary_sha256=sha((dest/"summary.json").read_bytes()),
                      trace_sha256=sha((dest/"steps.jsonl").read_bytes()),
                      plan_sha256=sha((dest/"plan.json").read_bytes()))
    dump(out/"physics.json",report)
    print("G1_OUTCOME",report,flush=True)

def campaign(control,names,index):
    protocol=stage(names,index)
    dump(DATA/("campaign_%02d.json"%index),protocol)
    print("FROZEN",names,index,flush=True)
    received=[]
    try:
        for out in dispatch(protocol,control,time.monotonic()+1800):
            if read(out/"summary.json")["task"] in G1: received.append(out)
    finally:
        for out in received:
            physical(out,protocol)

if __name__=="__main__":
    import argparse
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("names",nargs="+")
    ap.add_argument("--start",type=int,default=0)
    ap.add_argument("--control",type=Path,required=True)
    args=ap.parse_args()
    campaign(args.control,args.names,args.start)
