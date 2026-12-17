"""Prepare isolated, simulation-only trials without editing any frozen reference file."""
from pathlib import Path
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time

from g1_bins import bind
from g1_recover import dump, read, sha

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent/"G1-GenieSim"
DATA = HERE/"results"
FILES = ("g1_recover.py","g1_relocate.py","g1_bins.py","g1_movie.py","g1_offset.py","pitch_route.py")
CODE = FILES+("g1_bins_sim.py","recovery_suite.py")
DEV = [("a","3",95,7)]
EVAL = [("a","2",-82,-9),("b","1",94,11)]


def registration(dev):
    trials=[]
    for i,(rule,k,dx,dy) in enumerate(DEV if dev else EVAL):
        source = DATA/("live_g1_color_"+rule)
        plan = bind(source)
        slots = {job["id"]:list(job["source"]) for job in plan["jobs"]}
        slots[k][0] += dx/1000
        slots[k][1] += dy/1000
        for item,(x,y) in slots.items():
            if not (-.44<x<.14 and .266<abs(y)<.42):
                raise ValueError("edge or bin clearance")
            if any(max(abs(x-a),abs(y-b))<.065 for key,(a,b) in slots.items() if key!=item):
                raise ValueError("block separation")
        trials.append(dict(rule=rule,target=k,dx_mm=dx,dy_mm=dy,decision=plan["decision"],
                           source_sha256=sha(source/"summary.json"),
                           order=["rgb"] if dev else (["repeat","rgb"] if i==0 else ["rgb","repeat"])))
    return dict(dev=dev,trials=trials,deadline_s=480,code={name:sha(HERE/name) for name in CODE},
                event="initial offset before settling, not a physical push",
                gate="same simulated target, bilateral fraction >=0.5 for transfer over last 0.2s",
                cap=2,score="four transported and correctly sorted, stable and home")


def prepare(work,trial,mode):
    work.mkdir()
    dump(work/"mode.json",mode)
    for name in FILES:
        shutil.copyfile(HERE/name,work/name)
    # Adapt only the build position and retry hook of the recorded v0.1 executor.
    # All scoring, delays, original IK, guard and contact collection stay identical.
    text = (HERE/"g1_bins_sim.py").read_text()
    if sha(HERE/"g1_bins_sim.py")!="9d904f1bf622087648285386be23a48dd21369e77a6a39e3f20b9539be9598e5":
        raise ValueError("review updated reference")
    offset = [trial["dx_mm"]/1000,trial["dy_mm"]/1000]
    before='        obj = sg.block(stage, object_path(job["id"])'
    change=f"""        if job['id']=={trial['target']!r}:
            center[:2]=[a+b for a,b in zip(center[:2],{offset!r})]
"""
    if text.count(before)!=1:
        raise ValueError("changed build")
    text=text.replace(before,change+before)
    left=text.index('                path = job["path"]')
    right=text.index('                item = dict(arm=',left)
    text=text[:left]+"""                from g1_recover import run_item
                rows,bilateral,dispatch,events=run_item(job,sim,dest,plan,execute,track,initial_home,settled,HZ,rest)
                report.setdefault("attempts",{})[k]=events
                report["visual_closed_loop"]=any("frame_sha256" in e for log in report["attempts"].values() for e in log)
                report["policy"]="Local retry on failed bilateral grasp, recorded semantic decision"
"""+text[right:]
    (work/"g1_bins_sim.py").write_text(text)


def evaluate(work,trial,mode):
    source = DATA/("live_g1_color_"+trial["rule"])
    if sha(source/"summary.json")!=trial["source_sha256"]:
        raise ValueError("source changed")
    prepare(work,trial,mode)
    result = dict(mode=mode,target=trial["target"],success=False)
    t = time.monotonic()
    try:
        with (work/"console.log").open("xb") as stream:
            proc=subprocess.run(["python3","-B",str(work/"g1_bins.py"),"episode","--root",str(ROOT),
                                 "--source",str(source)],stdout=stream,stderr=subprocess.STDOUT,
                                cwd=HERE,timeout=480)
        result["exit"]=proc.returncode
        run=work/"results/episode"
        raw=read(run/"summary.json")
        if not raw["complete"] or raw["decision"]!=trial["decision"] or raw["plan_sha256"]!=sha(run/"plan.json"):
            raise ValueError("incomplete trial")
        if raw["physical_robot_commands"] or raw["cloud_calls"] or raw["hz"]!=240:
            raise ValueError("unexpected backend")
        with (run/"steps.jsonl").open() as stream:
            for line in stream:
                row=json.loads(line)
                if row["phase"]!="initial_settle":break
                xyz={k:v[:3] for k,v in row["scene"].items()}
        for job in bind(source)["jobs"]:
            ref=list(job["source"])
            if job["id"]==trial["target"]:
                ref=[ref[0]+trial["dx_mm"]/1000,ref[1]+trial["dy_mm"]/1000]
            if math.dist(xyz[job["id"]][:2],ref)>.001:
                raise ValueError("initial pose drift")
        for key,events in raw["attempts"].items():
            if "frame_sha256" not in events[0]:continue
            folder=run/("retry_"+key)
            shot=folder/"frame.jpg"
            if sha(shot)!=events[0]["frame_sha256"]:raise ValueError("image differs")
            shutil.copyfile(shot,work.parent/(work.name+"_"+key+".jpg"))
            events[0]["measured_xy"]=read(folder/"capture.json")["frame"]["scene"][key][:2]
            if "estimate" in events[0]:
                events[0]["residual_mm"]=1000*math.dist(events[0]["measured_xy"],events[0]["estimate"])
        result.update(success=raw["passed"],initial=xyz,trace=sha(run/"steps.jsonl"),
                      summary=sha(run/"summary.json"),attempts=raw["attempts"],items=raw["items"],
                      transported=raw["transported"],home=raw["home"],semantic=raw["semantic_match"],
                      steps=raw["steps"],cold_s=raw["cold_start_s"],elapsed_s=raw["elapsed_s"])
    except (subprocess.TimeoutExpired,OSError,ValueError,KeyError) as exc:
        result["abort"]=type(exc).__name__
        print("ABORT",repr(exc),flush=True)
    result["wall_s"]=time.monotonic()-t
    dump(work.parent/(work.name+".json"),result)
    return result


def run(tag,dev):
    if not re.fullmatch("recovery_[a-z0-9]+",tag):
        raise ValueError("trial name")
    path=DATA/tag
    path.mkdir()
    reg=registration(dev)
    dump(path/"protocol.json",reg)
    rows=[]
    for i,trial in enumerate(reg["trials"]):
        for mode in trial["order"]:
            if registration(dev)!=reg:
                raise RuntimeError("source changed during trial")
            name=str(i)+"_"+mode
            print("START",name,time.time(),flush=True)
            row=evaluate(path/name,trial,mode)
            rows.append(dict(name=name,success=row["success"],sha256=sha(path/(name+".json"))))
            print("RESULT",name,row["success"],row.get("transported"),row.get("abort"),flush=True)
    dump(path/"results.json",dict(protocol=sha(path/"protocol.json"),rows=rows))


if __name__=="__main__":
    if len(sys.argv)!=3 or sys.argv[2] not in ("dev","eval"):
        raise SystemExit("recovery_NAME dev|eval")
    run(sys.argv[1],sys.argv[2]=="dev")
