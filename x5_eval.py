"""Single-environment RoboDojo pickup evaluation with separate local policy.

A developer run may use layouts 6..11. Keep 12..14 for validation and
0..5 for a final, frozen run. A layout is never chosen by its score.
Runs use native rewards and pause simulation while planning.
"""
from pathlib import Path
import hashlib,json,os,re,sys,subprocess,time,traceback
from PIL import Image
import numpy as np

WORK=Path(__file__).resolve().parent
DATA=WORK/"results"
START=time.monotonic()


def save(path,data):
    with path.open("x") as f:json.dump(data,f,indent=2,allow_nan=False)


def filehash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def transfer(original,current,text,q,cal,point):
    """Development-only cross-reset gate. Neither alignment nor pixel is adjusted."""
    import cv2
    before=np.asarray(Image.open(original/"head.png").convert("RGB"))
    obs=json.loads((original/"obs.json").read_text())
    prev=json.loads((original/"camera.json").read_text())["head"]
    dq=float(np.max(np.abs(np.asarray(obs["q"])-q)))
    intrinsics=bool(np.allclose(cal["K"],prev["K"],rtol=0,atol=1e-6))
    extrinsics=bool(np.allclose(cal["T_world_cv"],prev["T_world_cv"],rtol=0,atol=1e-6))
    state_ok=(dq<=.02 and intrinsics and extrinsics and text==obs["instruction"])
    checks=dict(eligible=False,intrinsics=intrinsics,extrinsics=extrinsics,
                same_task=text==obs["instruction"],max_joint_delta=dq,point=point)
    if point is None or before.shape!=current.shape:return checks
    u,v=point
    if not 32<=u<=current.shape[1]-32 or not 32<=v<=current.shape[0]-32:return checks
    diff=np.abs(before.astype(np.float32)-current)
    roi=np.s_[v-32:v+32,u-32:u+32]
    checks.update(mean_rgb_delta=float(diff.mean()),roi_mean_rgb_delta=float(diff[roi].mean()),
                  exact_pixels=bool(np.array_equal(before,current)))
    if checks["exact_pixels"]:checks["eligible"]=state_ok
    else:
        gray=lambda a:cv2.cvtColor(a[roi],cv2.COLOR_RGB2GRAY).astype(np.float32)
        offset,response=cv2.phaseCorrelate(gray(before),gray(current),cv2.createHanningWindow((64,64),cv2.CV_32F))
        if not np.all(np.isfinite([*offset,response])):return checks
        checks.update(offset_px=list(offset),response=response)
        checks["eligible"]=bool(state_ok and diff.mean()<=3 and diff[roi].mean()<=5
            and response>=.5 and np.linalg.norm(offset)<=3)
    return checks


def first_box(pred,width,height):
    """Only the top-ranked detection is eligible, including when it fails."""
    if not pred["candidates"]:return None,None
    box=pred["candidates"][0]["box"]
    if len(box)!=4 or not np.isfinite(box).all():return None,None
    x,y,r,b=(float(v) for v in np.clip(box,[0]*4,[width-1,height-1,width-1,height-1]))
    if r-x<5 or b-y<5:return None,None
    return [x,y,r,b],[(x+r)/2,(y+b)/2]


def warm_camera(e,case,initial):
    """Collect diagnostics at fixed render counts, with simulation paused."""
    before=e.boot_check["first"]
    prev=initial
    rows=[]
    Image.fromarray(initial["rgb"]["head"]).save(case/"render00.jpg",quality=90)
    for count in (12,24):
        # Eleven explicit render requests plus the observation capture.
        for _ in range(11):e._active().render()
        frame=e.observe()
        now=e.check_render()
        delta=float(np.abs(frame["q"]-initial["q"]).max())
        diff=float(np.abs(frame["rgb"]["head"].astype(float)-prev["rgb"]["head"]).mean())
        rows.append(dict(n=count,mean_rgb_delta=diff,joint_delta=delta,clock=now))
        Image.fromarray(frame["rgb"]["head"]).save(case/f"render{count:02d}.jpg",quality=90)
        if (before["commands"]!=now["commands"] or before["frame"]!=now["frame"]
            or abs(before["sim_time"]-now["sim_time"])>1e-6 or delta>1e-6):raise RuntimeError("render warmup changed the simulation")
        prev=frame
    save(case/"warmup.json",dict(before=before,rows=rows,boot=e.boot_check))
    return prev


def evaluate(e,layout,base,opt,cold):
    from x5_policy import build_plan
    case=base/f"x5_d{layout}"
    case.mkdir()
    t0=time.monotonic()
    obs=e.reset(layout,initial_renders=10 if opt.warm_camera else 0)
    reset=time.monotonic()-t0
    warm_start=time.monotonic()
    if opt.warm_camera:
        if opt.mode!="dino":raise ValueError("render warm-up is specific to the local detector")
        obs=warm_camera(e,case,obs)
    warm_time=time.monotonic()-warm_start
    image=obs["rgb"]["head"]
    cal=e.calibration()["head"]
    img=Image.fromarray(image)
    if not image.std()>8:raise ValueError("blank observation")
    img.save(case/"head.png")
    text=obs["instruction"]
    save(case/"obs.json",dict(q=obs["q"].tolist(),instruction=text))
    save(case/"camera.json",cal)
    begin=time.monotonic()
    info=dict(layout=layout,mode=opt.mode,task="general_pickup",kit_launch_s=cold,reset_s=reset,
              instruction=text,paused=True,head_sha256=filehash(case/"head.png"),
              native_limit=e.step_limit,warm_camera_s=warm_time,success=False)
    print("OBS",layout,text,flush=True)
    prompt_box=point=None
    if opt.mode=="dino":
        env={k:v for k,v in os.environ.items() if k not in ("PYTHONPATH","PYTHONHOME","LD_PRELOAD")}
        env["HF_HUB_OFFLINE"]="1"
        exe=Path(os.environ.get("X5_POLICY_PY",sys.executable))
        subprocess.run([str(exe),"-B",str(WORK/"x5_detect.py"),str(layout),"--data",str(base),
                        "--device",opt.detector_device],check=True,cwd=WORK,env=env,timeout=200)
        pred=json.loads((case/"dino.json").read_text())
        prompt_box,center=first_box(pred,image.shape[1],image.shape[0])
        if opt.anchor and prompt_box is not None:
            from x5_anchor import anchored
            from x5_policy import head_projector,MAX_OPEN
            eligible,diagnostics=anchored(image,center,head_projector(cal["K"]),.765,.025,.022,MAX_OPEN)
            if eligible:
                point=center
                info["branch"]="slender"
            else:
                info["branch"]="box"
            info["branch_evidence"]=diagnostics
            info["detector_center"]=center
        info["detection"]=pred
    elif opt.mode=="cloud":
        # Replay only if observation and instruction are unchanged.
        source=DATA/f"live_x5_d{layout}"
        pre=json.loads((source/"precommit.json").read_text())
        report=json.loads((source/"summary.json").read_text())
        original=DATA/f"x5_d{layout}"
        if (pre["image_sha256"]!=filehash(original/"head.png") or text not in pre["prompt"]
                or report["precommit_sha256"]!=filehash(source/"precommit.json")):
            raise ValueError("cloud image mismatch")
        if report["valid"]:
            x,y=report["decision"]
            point=(round(x*(image.shape[1]-1)/999),round(y*(image.shape[0]-1)/999))
        checks=transfer(original,image,text,obs["q"],cal,point)
        save(case/"transfer.json",checks)
        if not checks["eligible"]:point=None
        info.update(cloud_replay=True,transfer=checks,report=report)
    elif opt.mode=="hold":
        info["negative_control"]=True
    else:raise ValueError("unknown policy")
    info["perception_wall_s"]=time.monotonic()-begin
    plan_start=time.monotonic()
    if opt.mode=="hold":
        plan=np.repeat(obs["q"][None,:],e.step_limit,axis=0)
        diag=dict(ok=True,probe_end=0,reason="negative_control")
    elif prompt_box is None and point is None:
        plan=[]
        diag=dict(ok=False,reason="no_detection")
    else:
        plan,diag=build_plan(image,obs["q"],prompt_box,e.root/"Assets/Robots/x5/X5A.urdf",
             point=point,K=cal["K"],max_steps=e.step_limit,grip_close=opt.close,tcp=opt.tcp,
             grasp_height=opt.height,projection_height=opt.plane,anchor=opt.anchor,slender=opt.slender)
    info["planning_wall_s"]=time.monotonic()-plan_start
    save(case/"plan.json",dict(proposal=diag,actions=np.asarray(plan).tolist()))
    print("PLAN",layout,diag.get("reason","ok"),len(plan),diag.get("grasp"),flush=True)
    info.update(plan_sha256=filehash(case/"plan.json"),planned=len(plan),first_action_s=None)
    if not len(plan):
        info["failure"]="reset_mismatch" if "transfer" in info and not info["transfer"]["eligible"] else diag.get("reason","no_plan")
    motion=time.monotonic()
    if len(plan):info["first_action_s"]=motion-begin
    boundaries={}
    if opt.diagnostics and diag.get("phases"):
        phases=diag["phases"]
        for i,phase in enumerate(phases,1):
            if (i==len(phases) or phases[i]!=phase) and phase in ("descend","close","test_lift","hold"):
                boundaries[i]=phase
    i=0
    snapshots=[]
    proprio=[]
    if opt.diagnostics and diag.get("arm"):
        from x5_motion import X5Model
        arm=diag["arm"]
        manager=e._active().robot_manager
        robot=manager.get_robot_by_arm_name(arm+"_arm")
        model=X5Model(e.root/"Assets/Robots/x5/X5A.urdf",arm,tcp=opt.tcp)
        joint_slice=slice(0,7) if arm=="left" else slice(7,14)
    while i<len(plan) and not e.done:
        j=min([i+8,len(plan)]+[k for k in boundaries if k>i])
        if opt.diagnostics and diag.get("arm"):
            for k in range(i,j):
                e.step(plan[k])
                obsq=np.asarray(manager.get_joint(robot,env_idx_list=[0])[0],float)
                finger=float(manager.get_end_effector_real_val(robot,env_idx_list=[0])[0][0])
                lo,hi=robot.gripper_scale
                proprio.append(dict(step=e.steps,phase=diag["phases"][k],arm_rad=obsq.tolist(),
                    target=plan[k,joint_slice].tolist(),finger= finger,scale_fraction=float((finger-lo)/(hi-lo)),
                    tcp=model.fk(obsq)[:3,3].tolist()))
                if e.done:break
        else:
            e.step(plan[i:j])
        i=j
        if opt.diagnostics and (i in boundaries or e.done):
            name=boundaries.get(i,"finished")
            frame=e.observe()
            snapshots.append(dict(stage=name,step=e.steps,observed=frame["q"].tolist(),
                                  target=plan[e.steps-1].tolist(),ee=frame["ee"].tolist()))
            for cam in ("head",diag.get("arm","left")):
                Image.fromarray(frame["rgb"][cam]).save(case/(name+"_"+cam+".jpg"),quality=92)
    if opt.diagnostics:
        save(case/"tracking.json",snapshots)
        save(case/"proprio.json",proprio)
    info["motion_wall_s"]=time.monotonic()-motion
    info["simulation_s"]=e.steps/25.
    # Independent evaluation. Never use judge output for motion or termination.
    metrics=e.judge()
    info.update(success=bool(metrics["success"] and len(plan)>0),steps=e.steps,
                target_lift_m=metrics["height_delta_m"],score=metrics["score"],reward=metrics["reward"])
    info["wall_s"]=time.monotonic()-begin
    save(case/"summary.json",info)
    print("SCORE",layout,info["success"],info.get("target_lift_m"),e.steps,flush=True)
    if opt.capture_end:
        final_rgb=Image.fromarray(e.observe()["rgb"]["head"])
        final_rgb.save(case/"end.png")
        final_rgb.save(case/"end.jpg",quality=90)
    return info


def main():
    import argparse
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("tag")
    ap.add_argument("layouts",nargs="+",type=int)
    ap.add_argument("--mode",choices=["dino","cloud","hold"],default="dino")
    ap.add_argument("--detector-device",default="cpu")
    ap.add_argument("--close",type=float)
    ap.add_argument("--height",type=float)
    ap.add_argument("--plane",type=float)
    ap.add_argument("--tcp",type=float,default=.145)
    ap.add_argument("--capture-end",action="store_true")
    ap.add_argument("--warm-camera",action="store_true")
    ap.add_argument("--anchor",action="store_true")
    ap.add_argument("--slender",action="store_true")
    ap.add_argument("--diagnostics",action="store_true")
    opt=ap.parse_args()
    if not re.fullmatch("x5_[a-zA-Z0-9_]+",opt.tag) or not set(opt.layouts)<=set(range(15)) or len(set(opt.layouts))!=len(opt.layouts):ap.error("invalid run")
    os.environ.setdefault("X5_POLICY_PY",sys.executable)
    from x5_env import X5Env
    from x5_run import args
    folder=DATA/opt.tag
    folder.mkdir(parents=True,exist_ok=False)
    save(folder/"protocol.json",dict(options=vars(opt),config_seed=0,reset_seeds=opt.layouts,hashes={f.name:filehash(f) for f in WORK.glob("x5_*.py")},
                                    scored_by="RoboDojo native 200-step task reward",start=time.time()))
    e=X5Env(fast_reset=True,kit_args=args)
    cold=time.monotonic()-START
    rows=[]
    try:
        for layout in opt.layouts:
            try:
                row=evaluate(e,layout,folder,opt,cold)
            except Exception as exc:
                traceback.print_exc()
                row=dict(layout=layout,mode=opt.mode,success=False,abort=type(exc).__name__,reason=str(exc)[:175])
                rows.append(row)
                break
            rows.append(row)
    finally:
        save(folder/"results.json",dict(attempts=rows,successes=sum(row["success"] for row in rows),
             not_started=opt.layouts[len(rows):]))
        print("EVALUATED",len(rows),flush=True)
        e.close()


if __name__=="__main__":main()
