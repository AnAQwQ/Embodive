"""Three separate X5 validation simulations sharing one loaded GPU detector.

Run from the RoboDojo checkout in a dedicated CUDA Python environment. No
network service is started. Fresh run directories bind the observations.
"""
import time
START=time.monotonic()
import argparse
import os
from pathlib import Path
import secrets
import signal
import subprocess

from gpu_launch import IDS, ROOT, observation, publish, read, require, sha, task_folder
from resident import Resident
from x5_suite import LAYOUT, LIMIT

FLAGS=["--mode","dino","--detector-device","cuda","--anchor","--slender","--warm-camera","--capture-end"]
FILES=("gpu_launch.py","gpu_validation.py","resident.py")
MODEL=ROOT.parent/"Embodive-Lab/gdino"


def manifest(tag,source):
    import transformers,torch
    ref=source/"x5_reference01/manifest.json"
    frozen=read(ref)
    require(frozen["hashes"]=={p.name:sha(p) for p in ROOT.glob("x5_*.py")},"changed policy")
    require(frozen["detector"]=={p.name:sha(p) for p in MODEL.iterdir()
        if p.is_file() and p.suffix in (".txt",".json",".safetensors")},"changed detector")
    assets={s:sha(Path(s)) for s in frozen["assets"]}
    require(assets==frozen["assets"],"reference assets differ")
    revision=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip()
    require(revision==frozen["revision"],"changed checkout")
    return dict(tag=tag,ids=list(IDS),deadline_s=LIMIT,launcher_s=190,watchdog_s=2000,cap=200,flags=FLAGS,
                first_action_threshold_s=20,score="one native reward each, all three in denominator",
                reference=sha(ref),revision=revision,model=frozen["detector"]["model.safetensors"],
                layout_sha256={str(i):sha(Path(LAYOUT.format(i))) for i in IDS},
                code={s:sha(ROOT/s) for s in FILES},cuda=torch.__version__,
                transformers=transformers.__version__,device=torch.cuda.get_device_name())


def detect(engine,folder,seq,nonce,weights,alive):
    from PIL import Image
    start=time.monotonic()
    request=read(folder/"ready.json")
    require(request==observation(folder,nonce,seq,request["deadline"]),"foreign request")
    if not 0<request["deadline"]-start<=190:raise TimeoutError()
    task=read(folder/"obs.json")["instruction"]
    with Image.open(folder/"head.png") as img:
        require(img.size==(640,480) and img.mode=="RGB","invalid frame")
        frame=img.copy()
    result=engine.predict(IDS.index(seq)+1,frame,task)
    require(request==observation(folder,nonce,seq,request["deadline"]),"frame changed during detection")
    pred=dict(**result["pred"],binding=request,device="cuda",warm=True,
              weights_sha256=weights,inference_s=result["seconds"],model_load_s=0.,
              rgb_sha256=result["rgb"],worker_s=time.monotonic()-start)
    from x5_detect import noun
    require(pred["query"]==noun(task),"altered detector query")
    pred["request_sha256"]=sha(folder/"ready.json")
    if time.monotonic()>=request["deadline"] or not alive():raise TimeoutError()
    publish(folder/"dino.json",pred)


def audit(folder,m,i,nonce):
    from x5_detect import noun
    protocol=read(folder.parent/"protocol.json")
    require(protocol["hashes"]==m["hashes"] and protocol["config_seed"]==0
            and protocol["reset_seeds"]==[i],"unfrozen trial")
    opts=protocol["options"]
    require(opts==dict(tag=folder.parent.name,layouts=[i],mode="dino",detector_device="cuda",
            close=None,height=None,plane=None,tcp=.145,capture_end=True,warm_camera=True,
            anchor=True,slender=True,diagnostics=False),"policy options")
    results=read(folder.parent/"results.json")
    require(not results["not_started"] and len(results["attempts"])==1,"incomplete")
    row=results["attempts"][0]
    require(row["layout"]==i,"layout mismatch")
    if row.get("abort"):return dict(status="abort",error=row["abort"])
    require(row==read(folder/"summary.json") and row["native_limit"]==200 and row["paused"],"missing summary")
    require(row["head_sha256"]==sha(folder/"head.png") and row["plan_sha256"]==sha(folder/"plan.json")
            and len(read(folder/"plan.json")["actions"])==row["planned"]
            and 0<=row["steps"]<=row["planned"]<=200 and (folder/"end.jpg").stat().st_size>0,"missing trajectory")
    pred=read(folder/"dino.json")
    request=read(folder/"ready.json")
    require(pred==row["detection"] and pred["binding"]==request==observation(folder,nonce,i,request["deadline"])
            and pred["warm"] and pred["device"]=="cuda" and pred["weights_sha256"]==m["detector"]["model.safetensors"]
            and pred["query"]==noun(read(folder/"obs.json")["instruction"]),"wrong prediction")
    receipt=read(folder/"receipt.json")
    require(receipt["request"]==pred["request_sha256"]==sha(folder/"ready.json")
            and receipt["prediction"]==sha(folder/"dino.json"),"wrong receipt")
    success=row["reward"]>.999 and row["steps"]>0
    require(success==row["success"] and int(success)==results["successes"],"bad reward")
    require(not success or row["target_lift_m"]>.1,"success below threshold")
    warm=read(folder/"warmup.json")
    baseline=warm["boot"]["before"]
    require([r["n"] for r in warm["rows"]]==[12,24] and warm["boot"]["renders"]==10,"warmup schedule")
    for state in [warm["boot"]["after"],warm["boot"]["first"],*[r["clock"] for r in warm["rows"]]]:
        require(baseline["commands"]==state["commands"]==0 and baseline["frame"]==state["frame"]
                and baseline["substep"]==state["substep"] and abs(baseline["sim_time"]-state["sim_time"])<=1e-6
                and len(baseline["joints"])==len(state["joints"])==14
                and all(abs(x-y)<=1e-6 for x,y in zip(baseline["joints"],state["joints"])), "physics drift")
    status="success" if success else row.get("failure","execution_failed")
    delay=row["first_action_s"]
    return dict(status=status,score=row["score"],reward=row["reward"],lift_m=row["target_lift_m"],
                steps=row["steps"],roundtrip_s=receipt["roundtrip_s"],inference_s=pred["inference_s"],perception_s=row["perception_wall_s"],
                planning_s=row["planning_wall_s"],first_s=delay,within_20_s=row["steps"]>0 and delay is not None and delay<=20)


def trial(i,tag,engine,sim_python,out,reference):
    folder=task_folder(ROOT,tag,i)
    nonce=secrets.token_hex(16)
    cmd=["timeout","--signal=KILL",str(LIMIT),str(sim_python),"-B","-u",str(ROOT/"x5_eval.py"),folder.parent.name,str(i),*FLAGS]
    env=dict(os.environ,EMB_SERIES=tag,EMB_LAYOUT=str(i),EMB_EPISODE=nonce,
             X5_POLICY_PY=str(ROOT/"gpu_launch.py"),ROBODOJO_ROOT=str(Path.cwd()))
    begin=time.monotonic()
    sent=False
    with (out/f"{i}.log").open("xb") as log:
        child=subprocess.Popen(cmd,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            while child.poll() is None:
                if time.monotonic()-begin>=LIMIT:raise TimeoutError()
                if not sent and (folder/"ready.json").is_file():
                    sent=True
                    detect(engine,folder,i,nonce,reference["detector"]["model.safetensors"],
                           lambda:child.poll() is None and time.monotonic()-begin<LIMIT)
                time.sleep(.005 if not sent else .1)
            if child.returncode in (124,137,-9) and time.monotonic()-begin>=LIMIT-1:raise TimeoutError()
            require(child.returncode==0,"Kit process failed")
            if time.monotonic()-begin>LIMIT:raise TimeoutError()
        finally:
            if child.poll() is None:
                try:os.killpg(child.pid,signal.SIGKILL)
                except ProcessLookupError:pass
                child.wait()
    return audit(folder,reference,i,nonce)


def main():
    from PIL import Image
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("tag")
    ap.add_argument("--source",type=Path,default=ROOT/"results")
    ap.add_argument("--sim-python",type=Path,default=ROOT.parent/"Embodive-Lab/.sim51/bin/python")
    args=ap.parse_args()
    tag=args.tag
    os.umask(0o077)
    for i in IDS:
        require(not task_folder(ROOT,tag,i).parent.exists(),"old trial")
    require(os.access(ROOT/"gpu_launch.py",os.X_OK),"make gpu_launch.py executable")
    require(args.sim_python.is_absolute() and args.sim_python.is_file(),"simulator Python path")
    out=ROOT/"results"/tag
    out.mkdir(parents=True,exist_ok=False)
    registration=manifest(tag,args.source)
    ref=read(args.source/"x5_reference01/manifest.json")
    sample=args.source/"x5_reference01_0/x5_d0"
    registration["warmup_observation"]=sha(sample/"obs.json")
    registration["warmup_image"]=sha(sample/"head.png")
    require(registration["warmup_image"]==read(sample/"summary.json")["head_sha256"],"warmup changed")
    publish(out/"manifest.json",registration)
    start=time.monotonic()
    engine=Resident("cuda",MODEL)
    loaded=time.monotonic()
    with Image.open(sample/"head.png") as img:
        warm=engine.predict(0,img.convert("RGB"),read(sample/"obs.json")["instruction"])
    publish(out/"startup.json",dict(setup_s=start-START,load_s=loaded-start,warmup_s=warm["seconds"],
                                   dtype=engine.dtype))
    rows=[]
    for i in IDS:
        t=time.monotonic()
        row=dict(layout=i,status="abort")
        try:
            actual=manifest(tag,args.source)
            actual["warmup_observation"]=sha(sample/"obs.json")
            actual["warmup_image"]=sha(sample/"head.png")
            require(actual==registration==read(out/"manifest.json"),"changed run")
        except Exception as exc:
            print("FREEZE",repr(exc),flush=True)
            rows.append(dict(row,error="drift"))
            break
        try:
            row.update(trial(i,tag,engine,args.sim_python,out,ref))
        except TimeoutError:
            row["status"]="timeout"
        except Exception as exc:
            print("ERROR",i,repr(exc),flush=True)
            row["error"]=type(exc).__name__
        row["total_s"]=time.monotonic()-t
        rows.append(row)
        publish(out/f"case_{i}.json",row)
        print("CASE",i,row["status"],row.get("first_s"),flush=True)
    rows.extend(dict(layout=i,status="not_started") for i in IDS[len(rows):])
    publish(out/"results.json",dict(registered=3,rows=rows,manifest_sha256=sha(out/"manifest.json"),
            successes=sum(r["status"]=="success" for r in rows)))


def supervise():
    import sys
    require(len(sys.argv)==2,"supply just a new validation tag")
    series=sys.argv[1]
    task_folder(ROOT,series,IDS[0])
    directory=ROOT/"results"/series
    require(not directory.exists(),"old batch")
    try:
        p=subprocess.run([sys.executable,"-B","-u",str(Path(__file__).resolve()),series],
                         env=dict(os.environ,EMB_WATCHED="1"),timeout=2000)
        rc=p.returncode
    except subprocess.TimeoutExpired:
        rc=124
    if rc or not (directory/"results.json").is_file():
        directory.mkdir(exist_ok=True,parents=True)
        rows=[]
        for i in IDS:
            case=directory/f"case_{i}.json"
            started=task_folder(ROOT,series,i).parent.exists()
            fallback="not_started" if not started else ("timeout" if rc==124 else "abort")
            rows.append(read(case) if case.is_file() else dict(layout=i,status=fallback))
        if not (directory/"results.json").exists():
            publish(directory/"results.json",dict(registered=3,rows=rows,watchdog=rc,
                    successes=sum(r["status"]=="success" for r in rows)))
        raise SystemExit(rc or 1)


if __name__=="__main__":
    if os.environ.get("EMB_WATCHED")=="1":main()
    else:supervise()
