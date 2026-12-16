"""Post-validation engineering diagnostics on previously seen X5 images.

One fresh reset per triggered case, no replacement of any original score.
The controller gets only head RGB, instruction, calibration and joint angles.
"""
import os
import sys
from pathlib import Path
import math
from PIL import Image
import numpy as np
import subprocess

from gpu_launch import publish, read, require, sha
from x5_eval import first_box, warm_camera
from x5_suite import LIMIT

ROOT=Path(__file__).resolve().parent
DATA=ROOT/"results"
GROUP=DATA/"revision_a"
LAB=ROOT.parent/"Embodive-Lab"
URDF=LAB/"RoboDojo/Assets/Robots/x5/X5A.urdf"
IDS=(12,13,14)


def recover_box(pred,reason):
    """Only a weak near tie with a failed initial gripper-region proposal."""
    if reason!="no_supported_foreground" or len(pred["candidates"])<2:return False
    a,b=pred["candidates"][:2]
    def geometry(c):
        x,y,r,d=c["box"]
        return (x+r)/2,(y+d)/2,(r-x)*(d-y)
    x,y,area=geometry(a)
    u,v,size=geometry(b)
    return ((x<=160 or x>=480) and 240<=y<=410 and area>=.04*640*480 and
            160<u<480 and 96<v<316 and 0<size<.07*640*480 and
            0<=a["score"]-b["score"]<=.05 and b["score"]>=.90*a["score"])


def thin(box,diag):
    if box is None or not diag.get("ok") or diag.get("thin_prior") or diag.get("edge_height_m") is not None:
        return False
    w,h=box[2]-box[0],box[3]-box[1]
    width=diag["grasp"]["width"]
    return (max(w,h)>=2*min(w,h) and .014<=width<=.035 and
            diag["estimated_object_height_m"]>=1.6*width)


def revise(rgb,q,K,pred):
    from x5_anchor import anchored
    from x5_policy import head_projector,MAX_OPEN,build_plan
    def solve(opt,lower=False):
        box,center=first_box(opt,640,480)
        if not box:return [],dict(ok=False,reason="no_detection"),None
        eligible,_=anchored(rgb,center,head_projector(K),.765,.025,.022,MAX_OPEN)
        options=dict(grasp_height=.016,projection_height=.009) if lower else {}
        actions,diagnostic=build_plan(rgb,q,box,URDF,point=center if eligible else None,
            K=K,max_steps=200,tcp=.145,anchor=True,slender=True,**options)
        return actions,diagnostic,box
    actions,diag,box=solve(pred)
    original=diag
    reason="unchanged"
    rank=1
    if thin(box,diag):
        reason="thin_handle"
        actions,diag,_=solve(pred,True)
    elif recover_box(pred,diag["reason"]):
        reason="unsupported_gripper_region"
        rank=2
        actions,diag,_=solve({"candidates":pred["candidates"][1:2]})
    audit=dict(reason=reason,rank=rank,original=original,revised=diag,eligible=False)
    if reason=="unchanged" or not diag["ok"]:return [],audit
    grasp=diag["grasp"]
    if reason=="thin_handle":
        a=original["grasp"]
        audit["pixel_shift"]=math.hypot(a["u"]-grasp["u"],a["v"]-grasp["v"])
        if audit["pixel_shift"]>12 or not .014<=grasp["width"]<=.035:return [],audit
    if reason=="unsupported_gripper_region" and not .02<=grasp["width"]<=.08:return [],audit
    if diag["estimated_tip_clearance_m"]<.001 or diag["tool_separation_m"]<.115:return [],audit
    audit["eligible"]=True
    return actions,audit


def from_disk(d):
    with Image.open(d/"head.png") as im:rgb=np.asarray(im.convert("RGB"))
    return revise(rgb,np.asarray(read(d/"obs.json")["q"]),read(d/"camera.json")["K"],read(d/"dino.json"))


def freeze():
    source=DATA/"validation_a/manifest.json"
    ref=read(DATA/"x5_reference01/manifest.json")
    require(ref["hashes"]=={p.name:sha(p) for p in ROOT.glob("x5_*.py")},"frozen X5 source differs")
    require(sha(URDF)==ref["assets"]["Assets/Robots/x5/X5A.urdf"],"changed robot")
    return dict(code=sha(Path(__file__)),source=sha(source),ids=list(IDS),limit_s=LIMIT,
        inputs={str(i):{n:sha(DATA/f"x5_validation_a_{i}/x5_d{i}"/n)
            for n in ("head.png","camera.json","obs.json","dino.json")} for i in IDS},
        selection="all three screened offline. One new trial per eligible edit. No tuning or substitutions.")


def screen():
    GROUP.mkdir(exist_ok=False)
    publish(GROUP/"protocol.json",freeze())
    eligible=[]
    for i in IDS:
        folder=DATA/f"x5_validation_a_{i}/x5_d{i}"
        actions,audit=from_disk(folder)
        publish(GROUP/f"screen_{i}.json",audit)
        print("SCREEN",i,audit["reason"],audit["eligible"],len(actions),audit["revised"].get("reason"),flush=True)
        if audit["eligible"]:eligible.append(i)
    publish(GROUP/"eligible.json",eligible)


def execute(i):
    from x5_env import X5Env
    from x5_run import args
    require(i in read(GROUP/"eligible.json") and freeze()==read(GROUP/"protocol.json"),"invalid trial")
    d=GROUP/f"trial_{i}"/f"x5_d{i}"
    d.mkdir(parents=True,exist_ok=False)
    with X5Env(fast_reset=True,kit_args=args) as e:
        obs=warm_camera(e,d,e.reset(i,initial_renders=10))
        Image.fromarray(obs["rgb"]["head"]).save(d/"head.png")
        publish(d/"camera.json",e.calibration()["head"])
        publish(d/"obs.json",dict(q=obs["q"].tolist(),instruction=obs["instruction"]))
        env={k:v for k,v in os.environ.items() if k not in ("PYTHONHOME","PYTHONPATH","LD_PRELOAD")}
        env["HF_HUB_OFFLINE"]="1"
        subprocess.run([str(LAB/".vision128/bin/python"),"-B",str(ROOT/"x5_detect.py"),str(i),
                        "--data",str(d.parent),"--device","cuda"],cwd=ROOT,env=env,timeout=200,check=True)
        actions,audit=from_disk(d)
        publish(d/"review.json",audit)
        original=read(GROUP/f"screen_{i}.json")
        allowed=(audit["eligible"] and audit["reason"]==original["reason"] and
                 obs["instruction"]==read(DATA/f"x5_validation_a_{i}/x5_d{i}/obs.json")["instruction"])
        if not allowed:actions=[]
        publish(d/"plan.json",dict(actions=np.asarray(actions).tolist()))
        for j in range(0,len(actions),8):
            if e.done:break
            e.step(actions[j:j+8])
        result=e.judge()
        summary=dict(layout=i,success=bool(e.steps and result["success"]),steps=e.steps,allowed=allowed,
                planned=len(actions),lift_m=result["height_delta_m"],reward=result["reward"],score=result["score"],
                hashes={n:sha(d/n) for n in ("head.png","obs.json","camera.json","dino.json","review.json","plan.json")})
        Image.fromarray(e.observe()["rgb"]["head"]).save(d/"end.jpg",quality=90)
        publish(d/"summary.json",summary)
        print("RESULT",i,summary["success"],e.steps,summary["lift_m"],flush=True)


def batch():
    require(freeze()==read(GROUP/"protocol.json"),"changed screen")
    ids=read(GROUP/"eligible.json")
    require(ids==[i for i in IDS if read(GROUP/f"screen_{i}.json")["eligible"]],"selection")
    publish(GROUP/"started.json",dict(ids=ids))
    rows=[]
    for i in ids:
        d=GROUP/f"trial_{i}"/f"x5_d{i}"
        row=dict(layout=i,success=False)
        with (GROUP/f"run_{i}.log").open("xb") as log:
            r=subprocess.run(["timeout","--signal=KILL",str(LIMIT),str(LAB/".sim51/bin/python"),
                             "-u","-B",str(Path(__file__).resolve()),str(i)],stdout=log,stderr=subprocess.STDOUT)
        if r.returncode==0 and (d/"summary.json").is_file():row=read(d/"summary.json")
        else:row.update(abort=True,code=r.returncode)
        rows.append(row)
        print("CASE",i,row["success"],row.get("steps"),row.get("lift_m"),flush=True)
    publish(GROUP/"results.json",dict(rows=rows,attempts=len(ids),successes=sum(r["success"] for r in rows)))


if __name__=="__main__":
    if sys.argv[1:]==["screen"]:screen()
    elif sys.argv[1:]==["batch"]:batch()
    elif len(sys.argv)==2 and int(sys.argv[1]) in IDS:execute(int(sys.argv[1]))
    else:raise SystemExit("screen | batch")
