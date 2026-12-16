"""Resident RGB detector and a separate, non-scoring playback of frozen requests.

Run each device in a fresh process with 4 passes, in recording order.
Pass zero is the first sweep. Passes 1..3 measure warmed inference.
The simulator is never launched. No commands are sent to the robot.
"""
import time
START=time.monotonic()
import argparse
import hashlib
import json
import os
import math
import inspect
from pathlib import Path
import statistics
import sys

ROOT=Path(__file__).resolve().parent
BATCH="x5_reference01"


def read(p):
    return json.loads(p.read_bytes())


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def write(p,data):
    with p.open("x") as fp:
        json.dump(data,fp,allow_nan=False,indent=2)


class Resident:
    """A single detector for serialized RGB requests, with a frame identity check."""

    def __init__(self, device, model):
        import torch
        from x5_detect import load
        self.device=device
        self.sync=lambda:None
        if device=="cuda":
            if not torch.cuda.is_available():raise RuntimeError("CUDA unavailable")
            torch.backends.cuda.matmul.allow_tf32=False
            torch.backends.cudnn.allow_tf32=False
            torch.set_float32_matmul_precision("highest")
            self.sync=torch.cuda.synchronize
        torch.set_default_dtype(torch.float32)
        self.detect=load(model,device)
        net=inspect.getclosurevars(inspect.unwrap(self.detect)).nonlocals["net"]
        self.dtype=sorted({str(p.dtype) for p in net.parameters()})
        if self.dtype!=["torch.float32"]:raise ValueError("model must run FP32")
        self.sync()
        self.last=-1

    def predict(self, seq, image, instruction):
        """Caller owns the frame, which must be immutable during this call."""
        if type(seq) is not int or seq<=self.last or image.mode!="RGB" or not instruction.strip():
            raise ValueError("invalid or repeated request")
        self.last=seq
        identity=hashlib.sha256(image.tobytes()).hexdigest()
        self.sync()
        begin=time.monotonic()
        pred=self.detect(image,instruction)
        self.sync()
        return dict(sequence=seq,rgb=identity,seconds=time.monotonic()-begin,pred=pred)


def compare_candidates(old,new):
    from prompt_probe import overlap
    import math
    a=old["candidates"]
    b=new["candidates"]
    if not a or not b:
        return dict(presence="both_empty" if not (a or b) else "lost" if a else "gained")
    def center(box):
        x,y,r,d=box
        return ((x+r)*.5,(y+d)*.5)
    a,b=a[0]["box"],b[0]["box"]
    return dict(presence="both",iou=overlap(a,b),delta_px=math.dist(center(a),center(b)))


def replan(frame, pred, urdf):
    from x5_eval import first_box
    from x5_anchor import anchored
    from x5_policy import head_projector, MAX_OPEN, build_plan
    import numpy as np
    obs=frame["obs"]
    K=frame["K"]
    img=frame["image"]
    rgb=np.asarray(img)
    box,center=first_box(pred,*img.size)
    if box is None:return "none",{"ok":False}
    eligible,_=anchored(rgb,center,head_projector(K),.765,.025,.022,MAX_OPEN)
    _,details=build_plan(rgb,np.asarray(obs["q"]),box,urdf,
                         point=center if eligible else None,K=K,max_steps=200,
                         tcp=.145,anchor=True,slender=True)
    return "slender" if eligible else "box",details


def frames(data,manifest,urdf):
    from PIL import Image
    items=[]
    missing=[]
    if sha(urdf)!=manifest["assets"]["Assets/Robots/x5/X5A.urdf"]:
        raise ValueError("changed URDF")
    for i in manifest["ids"]:
        case=data/f"{BATCH}_{i}"/f"x5_d{i}"
        if not all((case/name).is_file() for name in ("head.png","summary.json","plan.json","obs.json","camera.json")):
            missing.append(i)
            continue
        baseline=read(case/"summary.json")
        obs=read(case/"obs.json")
        if (sha(case/"head.png")!=baseline["head_sha256"] or obs["instruction"]!=baseline["instruction"]
            or sha(case/"plan.json")!=baseline["plan_sha256"] or baseline["layout"]!=i):
            raise ValueError("mismatched recording")
        k=read(case/"camera.json")["K"]
        recorded=read(case/"plan.json")["proposal"].get("K")
        if (recorded is not None and recorded!=k) or baseline["detection"]["device"]!="cpu":
            raise ValueError("baseline calibration or backend differs")
        items.append(dict(layout=i,obs=obs,image=Image.open(case/"head.png").convert("RGB"),
                          K=read(case/"camera.json")["K"],old=baseline,original=read(case/"plan.json")["proposal"],
                          checksums={n:sha(case/n) for n in ("head.png","obs.json","camera.json","plan.json")}))
    if not items:raise ValueError("no recorded frames")
    return items,missing


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("tag")
    ap.add_argument("device",choices=["cpu","cuda"])
    ap.add_argument("--source",type=Path,default=ROOT/"results")
    ap.add_argument("--urdf",type=Path,default=ROOT.parent/"Embodive-Lab/RoboDojo/Assets/Robots/x5/X5A.urdf")
    args=ap.parse_args()
    if not args.tag.isidentifier() or not args.tag.startswith("resident_"):ap.error("use resident_ tag")
    out=ROOT/"results"/args.tag
    out.mkdir(parents=True,exist_ok=False)
    os.environ["HF_HUB_OFFLINE"]="1"
    protocol=dict(device=args.device,passes=4,code=sha(Path(__file__)),probe=sha(ROOT/"prompt_probe.py"),
                  started=time.time(),python=sys.version.split()[0])
    write(out/"protocol.json",protocol)
    try:
        import torch,transformers
        import numpy as np
        inputs=args.source/BATCH/"manifest.json"
        m=read(inputs)
        if m["hashes"]!={p.name:sha(p) for p in ROOT.glob("x5_*.py")} or m["ids"]!=list(range(6)):
            raise ValueError("changed suite")
        model=ROOT.parent/"Embodive-Lab/gdino"
        if {p.name:sha(p) for p in model.iterdir() if p.is_file() and
            p.suffix in (".safetensors",".json",".txt")}!=m["detector"]:
            raise ValueError("detector manifest changed")
        cases,missing=frames(args.source,m,args.urdf)
        before=time.monotonic()
        engine=Resident(args.device,ROOT.parent/"Embodive-Lab/gdino")
        loaded=time.monotonic()
        timings=[]
        output=[]
        for sweep in range(4):
            begin=time.monotonic()
            for c in cases:
                r=engine.predict(len(output),c["image"],c["obs"]["instruction"])
                r.update(layout=c["layout"],sweep=sweep)
                output.append(r)
            timings.append(time.monotonic()-begin)
            print("SWEEP",sweep,round(timings[-1],4),flush=True)
        write(out/"timing.json",dict(dtype=engine.dtype,device=args.device,setup_s=before-START,
                                     load_s=loaded-before,sweeps_s=timings,frames=output))
        # Compare plans only after timing all predictions. Do not mix in IK.
        cache={}
        for r in output:
            c=next(c for c in cases if c["layout"]==r["layout"])
            base=c["old"]
            expected=c["original"]
            key=(c["layout"],json.dumps(r["pred"],sort_keys=True))
            if r["pred"]["query"]!=base["detection"]["query"]:raise ValueError("changed query")
            from x5_eval import first_box
            _,a=first_box(base["detection"],*c["image"].size)
            _,b=first_box(r["pred"],*c["image"].size)
            r["planner_center_px"]=math.dist(a,b) if a and b else None
            r["box"]=compare_candidates(base["detection"],r["pred"])
            try:
                if key not in cache:cache[key]=replan(c,r["pred"],args.urdf)
            except Exception as exc:
                r["planning"]={"error":type(exc).__name__}
                continue
            branch,d=cache[key]
            r["planning"]=dict(branch=branch,same_branch=branch==base.get("branch","none"),
                               feasible=bool(d["ok"]),same_feasibility=bool(d["ok"])==bool(base["planned"]),
                               same_arm=(d.get("arm")==expected.get("arm")) if d["ok"] and expected["ok"] else None,
                               same_prior=bool(d.get("thin_prior"))==bool(expected.get("thin_prior")),
                               close=d.get("grip_close"),
                               prior=bool(d.get("thin_prior")),arm=d.get("arm"),grasp=d.get("grasp"))
            if d["ok"] and expected["ok"]:
                a,b=d["grasp"],expected["grasp"]
                r["planning"].update(delta_close=d["grip_close"]-expected["grip_close"],
                                      delta_yaw_rad=math.remainder(a["yaw"]-b["yaw"],2*math.pi))
                r["planning"]["delta_mm"]=float(np.linalg.norm([a[k]-b[k] for k in ("x","y","z")])*1000)
        warm=[r["seconds"] for r in output if r["sweep"]]
        write(out/"results.json",dict(protocol_sha256=sha(out/"protocol.json"),manifest_sha256=sha(inputs),
              dtype=engine.dtype,inputs={c["layout"]:c["checksums"] for c in cases},missing=missing,
              torch=str(torch.__version__),transformers=transformers.__version__,device=args.device,
              gpu=torch.cuda.get_device_name() if args.device=="cuda" else None,
              peak_bytes=torch.cuda.max_memory_allocated() if args.device=="cuda" else None,
              setup_s=before-START,load_s=loaded-before,sweeps_s=timings,first_s=output[0]["seconds"],
              warm_median_s=statistics.median(warm),warm_min_s=min(warm),warm_max_s=max(warm),rows=output))
    except Exception as exc:
        write(out/"abort.json",dict(kind=type(exc).__name__,stage="offline replay",elapsed_s=time.monotonic()-START))
        raise


if __name__=="__main__":main()
