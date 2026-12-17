"""Paired fixed-calibration vs single-frame correction under lateral displacements.

Simulation only. The renderer and scorer know the controlled displacements.
The visual estimator only receives two unannotated RGB views.
"""
from pathlib import Path
import argparse
import copy
import hashlib
import json
import math
import os
import statistics
import subprocess
import sys
import time

import numpy as np
from PIL import Image

HERE=Path(__file__).resolve().parent
DATA=HERE/"results"
FIXTURE=HERE.parent/"G1-GenieSim"
SOURCE=DATA/"live_g1_color_a"
REFERENCE=HERE/"media"/"g1_input.jpg"
IDS=("3","2","1","4")
NOMINAL={"3":.294,"2":.379,"1":-.379,"4":-.294}
DEVELOPMENT=((12,12,12,12),(-21,20,-20,21))
EVALUATION=((16,16,16,16),(-16,-16,-16,-16),(22,22,22,22),(-22,-22,-22,-22),
            (-18,14,-12,22),(-12,22,-19,16),(13,21,-22,-11),(-22,-11,12,21))
SWATCHES={"2":(48,173,205),"3":(146,96,219),"4":(255,207,37),"1":(242,109,52)}
PX_PER_M=880.

def read(path):
    return json.loads(path.read_bytes())

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def save(path,obj):
    with path.open("x") as f:json.dump(obj,f,allow_nan=False,indent=2,sort_keys=True)

def centres(rgb):
    if rgb.shape!=(540,960,3):raise ValueError("calibration resolution")
    result={}
    for k,c in SWATCHES.items():
        values=rgb.astype(np.float32)-np.array(c,np.float32)
        y,x=np.nonzero(np.sum(values*values,axis=2)<28**2)
        if not (650<=x.size<=2450 and 28<=np.ptp(x)<=54 and 28<=np.ptp(y)<=54):
            raise ValueError("ambiguous top face "+k)
        if not (x.mean()<265 or x.mean()>695):
            raise ValueError("outside pick zones")
        result[k]=float(x.mean())
    return result

def correct(reference,image):
    a,b=centres(reference),centres(image)
    offsets={k:(a[k]-b[k])/PX_PER_M for k in IDS}
    if max(map(abs,offsets.values()))>.027:raise ValueError("offset outside calibration")
    return offsets

def prepare_views(dest,layouts):
    from g1_movie import read_run,Scene
    src=DATA/"bins_primary"
    plan,_,rows,_=read_run(src)
    camera=Scene(src,plan,rows,1.)
    for i,vector in enumerate(layouts):
        folder=dest/f"pair_{i:02d}"
        folder.mkdir()
        row=copy.deepcopy(rows[0])
        for k,d in zip(IDS,vector):row["scene"][k][1]+=d*.001
        photo=camera.render(0,row,clean=True)
        photo.save(folder/"input.jpg",quality=95,subsampling=0)
    del camera

def compose(work,placement,estimates):
    # Separate controller and scene builder. Only the latter sees the disturbance.
    planner=(HERE/"g1_bins.py").read_text()
    hook='    start = np.array([*job["source"], PICK_Z])\n    top = np.array([*job["source"], CARRY_Z])'
    if planner.count(hook)!=1:raise ValueError("review new IK code")
    lines=('    xy=list(job["source"])\n    xy[1]+='+repr(estimates)+'[job["id"]]\n'
           '    start = np.array([*xy, PICK_Z])\n    top = np.array([*xy, CARRY_Z])')
    (work/"g1_bins.py").write_text(planner.replace(hook,lines))
    sim=(HERE/"g1_bins_sim.py").read_text()
    hook='        obj = sg.block(stage, object_path(job["id"])'
    if sim.count(hook)!=1:raise ValueError("review new scene builder")
    guard='        center[1] += '+repr(placement)+'[job["id"]]\n'
    (work/"g1_bins_sim.py").write_text(sim.replace(hook,guard+hook))

def settled(dest):
    positions=None
    with (dest/"steps.jsonl").open() as f:
        for line in f:
            row=json.loads(line)
            if row["phase"]!="initial_settle":break
            positions=row["scene"]
    return positions

def condition(work,placement,visual,photo):
    work.mkdir()
    t0=time.monotonic()
    estimates={k:0. for k in IDS}
    record=dict(visual=visual,success=False,transported=0,first_failure="localization")
    try:
        if visual:estimates=correct(np.asarray(Image.open(REFERENCE).convert("RGB")),np.asarray(Image.open(photo).convert("RGB")))
        record.update(localization_s=time.monotonic()-t0,estimates_m=estimates,first_failure="planning")
        compose(work,placement,estimates)
        with (work/"run.log").open("xb") as log:
            proc=subprocess.run(["python3","-B",str(work/"g1_bins.py"),"episode","--source",str(SOURCE),"--root",str(FIXTURE)],
                                cwd=HERE,stdout=log,stderr=subprocess.STDOUT,timeout=480)
        record["returncode"]=proc.returncode
        run=work/"results"/"episode"
        if (run/"plan.json").is_file():
            record["plan_sha256"]=sha(run/"plan.json")
            record["first_failure"]="simulator"
        info=read(run/"summary.json")
        if not info["complete"]:raise ValueError("simulation incomplete")
        xyz=settled(run)
        actual={k:xyz[k][1]-NOMINAL[k] for k in IDS}
        residual={k:1000*(estimates[k]-actual[k]) for k in IDS}
        if max(abs(actual[k]-placement[k]) for k in IDS)>.001:
            record["first_failure"]="reset_drift"
            raise ValueError("layout differs by >1mm")
        failure=None
        flags={}
        for k in IDS:
            item=info["items"][k]
            flags[k]={f:item[f] for f in ("measured_pick","max_lift_mm","held_to_bin","landed_bin","placed","transported")}
            if failure is None and not item["transported"]:
                phase="pick" if not item["measured_pick"] else "transfer" if not item["held_to_bin"] else "release"
                failure=k+"/"+phase
        if not failure and not info["home"]:failure="home"
        if not failure and not info["semantic_match"]:failure="assignment"
        record.update(steps=info["steps"],transported=info["transported"],success=bool(info["passed"] and not failure),
                      actual_m=actual,residual_mm=residual,first_failure=failure,items=flags,
                      trace_sha256=sha(run/"steps.jsonl"),loop_s=info["elapsed_s"],cold_s=info["cold_start_s"])
    except (ValueError,OSError,subprocess.TimeoutExpired) as e:
        record["error"]=type(e).__name__
    record["wall_s"]=time.monotonic()-t0
    save(work/"outcome.json",record)
    return record

def summarize(records):
    keys={"both":0,"rescued":0,"harmed":0,"neither":0}
    for fixed,vision in records:
        keys[("neither","rescued","harmed","both")[2*int(fixed["success"])+int(vision["success"])]]+=1
    results=dict(pairs=len(records),contingency=keys)
    for n,key in enumerate(("fixed","rgb")):
        rows=[pair[n] for pair in records]
        errors=[abs(e) for r in rows for e in r.get("residual_mm",{}).values()]
        results[key]=dict(full=sum(r["success"] for r in rows),transported=sum(r["transported"] for r in rows),
                          median_error_mm=statistics.median(errors) if errors else None,max_error_mm=max(errors,default=None),
                          wall_s=sum(r["wall_s"] for r in rows),failures=[r["first_failure"] for r in rows],
                          localization_s=[r.get("localization_s") for r in rows])
    return results

def run(tag,dev):
    layouts=DEVELOPMENT if dev else EVALUATION
    out=DATA/tag
    out.mkdir(exist_ok=False)
    if read(SOURCE/"summary.json")["decision"]!="24|3|1":raise ValueError("source assignment mismatch")
    for v in layouts:
        new=sorted(NOMINAL[k]+d*.001 for k,d in zip(IDS,v))
        if min(b-a for a,b in zip(new,new[1:]))<.065-1e-6:raise ValueError("clearance")
    files=[Path(__file__).resolve(),HERE/"g1_bins.py",HERE/"g1_bins_sim.py",HERE/"g1_movie.py",REFERENCE,SOURCE/"summary.json"]
    frozen={p.name:sha(p) for p in files}
    save(out/"protocol.json",dict(ids=IDS,shifts_mm=layouts,hashes=frozen,dev=dev,
                                   order="even fixed first, odd visual first",time=time.time()))
    prepare_views(out,layouts)
    print("VIEWS_READY",len(layouts),flush=True)
    pairs=[]
    for i,vector in enumerate(layouts):
        folder=out/f"pair_{i:02d}"
        pair=[None,None]
        for v in (i%2,1-i%2):
            if any(frozen[p.name]!=sha(p) for p in files):raise ValueError("code changed")
            record=condition(folder/("rgb" if v else "fixed"),{k:mm*.001 for k,mm in zip(IDS,vector)},bool(v),folder/"input.jpg")
            pair[v]=record
            print("OFFSET",i,v,record["transported"],record["first_failure"],record.get("residual_mm"),flush=True)
        pairs.append(pair)
        save(folder/"pair.json",pair)
        if any(x.get("first_failure")=="simulator" for x in pair):break
    save(out/"results.json",dict(summary=summarize(pairs),records=pairs))
    print("FINISHED",summarize(pairs),flush=True)

if __name__=="__main__":
    import re
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("tag")
    p.add_argument("--dev",action="store_true")
    args=p.parse_args()
    if not re.fullmatch(r"offset_[a-zA-Z0-9_]+",args.tag):p.error("use offset_NAME")
    run(args.tag,args.dev)
