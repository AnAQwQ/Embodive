"""Offline consistency checks for the local detector experiment and prompt probe."""
import hashlib
import json
from pathlib import Path
from PIL import Image

from prompt_probe import CONFIG, assess
from x5_suite import IDS, FLAGS, LIMIT, classify, require
from x5_detect import WEIGHTS

ROOT = Path(__file__).resolve().parent
E = ROOT/"evidence"
SUITE = "x5_reference01"
# Digests of the packaged terminal previews, separate from the input manifest.
END = ['de6fd9b82a76beb89bdaf640c5faadfb714a7d65bfceb359f989d3552f7e28d6', '36dbf82f972115d1b1e472d6dfafcfc2a1460da35036c6dec43bd07e5efbdaf6', 'c696976fa4fac8f1d28daecedb13bded83dd6ecc5fd3aa7d2745ad0e6a9aa115', 'c23cce952ba28997ffa18df2f59cf268ddfacda65a71d9e7e7257f0f1bcfa8ec', '3a082eead12e52d5a06e1c68660e77eff5220a76a76f0f819c83bfe85702186d', '36562d73cc4af0c18a413687b7f5edd3d59e107635babd6d9a252cfbaf694b89']


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def read(p):
    data=json.loads(p.read_bytes())
    json.dumps(data,allow_nan=False)
    return data


def verify_probe():
    protocol=read(E/"probe01/protocol.json")
    data=read(E/"probe01/results.json")
    require(protocol["inputs"]==json.loads(json.dumps(CONFIG)) and protocol["weights"]==WEIGHTS
            and protocol["code"]==sha(ROOT/"prompt_probe.py")
            and protocol["detector"]==sha(ROOT/"x5_detect.py"),"probe inputs changed")
    require(len(data)==4,"missing comparison")
    for i,(name,(full,short,ref,checksum)) in enumerate(CONFIG.items()):
        require(sha(E/name/"head.png")==checksum, "missing development frame")
        for row,query in zip(data[2*i:2*i+2],(full,short)):
            p=row["pred"]
            require(row["frame"]==name and p["query"]==query,"reordered query")
            hits=[assess(c["box"],ref) for c in p["candidates"]]
            rank=next((j for j,r in enumerate(hits,1) if r["center_inside"]),None)
            require(row["measurements"]==hits and row["rank"]==rank, "incorrect ROI check")
    return [row["rank"] for row in data]


def verify_reference():
    batch=E/SUITE
    manifest=read(batch/"manifest.json")
    results=read(batch/"results.json")
    require(manifest["ids"]==manifest["reset_seeds"]==list(IDS) and manifest["config_seed"]==0
            and manifest["flags"]==FLAGS and manifest["deadline_s"]==LIMIT
            and manifest["cap"]==200 and manifest["paused"] and manifest["independent_processes"]
            and manifest["tag"]==SUITE and manifest["detector"]["model.safetensors"]==WEIGHTS
            and manifest["revision"]=="1c1755931445fa74c4ccf3a6dcd240fc9bf2f85e","unexpected protocol")
    require(results["manifest_sha256"]==sha(batch/"manifest.json"),"manifest changed")
    require({f.name:sha(f) for f in ROOT.glob("x5_*.py")}==manifest["hashes"],"frozen source changed")
    require(len(results["rows"])==results["registered"]==len(IDS),"missing layout")
    statuses=[]
    for i,row in zip(IDS, results["rows"]):
        require(row["layout"]==i and row==read(batch/f"case_{i}.json"), "wrong layout or record")
        status=row["status"]
        statuses.append(status)
        folder=E/f"{SUITE}_{i}"
        if status in ("timeout","abort"):
            require("error" in row or (status=="timeout" and row["total_s"]>=LIMIT),"missing failure cause")
            require(not row.get("reward"),"failed trial credited")
            continue
        require(status in ("success","no_plan","no_detection","execution_failed") and row["returncode"]==0,
                "invalid completed trial")
        audited=classify(folder,manifest,i)
        require(all(row[k]==v for k,v in audited.items()),"case output mismatch")
        d=folder/f"x5_d{i}"
        require((status=="success")==bool(row["lift_m"]>.1) and
                (status=="success")==bool(row["reward"]>.999) and row["score"]==(100 if status=="success" else 0),
                "reported height, reward or score mismatch")
        require(sha(d/"end.jpg")==END[i], "changed preview")
        with Image.open(d/"end.jpg") as im:
            im.load()
            require(im.size==(640,480),"invalid preview dimensions")
        with Image.open(d/"head.png") as image:
            require(image.size==(640,480) and image.mode=="RGB","wrong detector frame")
            image.verify()
        pred=read(d/"dino.json")
        if pred["candidates"]:
            require(row["first_box"]==max(pred["candidates"],key=lambda x:x["score"]), "not the first box")
    require(results["successes"]==statuses.count("success"),"incorrect total")
    return statuses


def verify_resident(tag):
    import statistics
    import math
    from resident import compare_candidates
    from x5_eval import first_box
    d=E/tag
    p=read(d/"protocol.json")
    r=read(d/"results.json")
    require(p["code"]==sha(ROOT/"resident.py") and p["probe"]==sha(ROOT/"prompt_probe.py")
            and p["passes"]==4 and p["device"]==r["device"] and tag.startswith("resident_"+p["device"])
            and r["protocol_sha256"]==sha(d/"protocol.json")
            and r["manifest_sha256"]==sha(E/SUITE/"manifest.json")
            and not r["missing"] and r["dtype"]==["torch.float32"], "unbound timing")
    require(len(r["rows"])==24 and len(r["sweeps_s"])==4,"missing playback views")
    warm=[]
    for seq,row in enumerate(r["rows"]):
        i=seq%6
        case=E/f"{SUITE}_{i}"/f"x5_d{i}"
        require(row["layout"]==i and row["sequence"]==seq and row["sweep"]==seq//6 and row["seconds"]>0,
                "reordered timing")
        for name in ("head.png","obs.json","camera.json","plan.json"):
            require(sha(case/name)==r["inputs"][str(i)][name],"recording changed")
        with Image.open(case/"head.png") as im:
            require(hashlib.sha256(im.convert("RGB").tobytes()).hexdigest()==row["rgb"], "input pixels")
            w,h=im.size
        base=read(case/"summary.json")
        old,new=base["detection"],row["pred"]
        require(old["query"]==new["query"] and compare_candidates(old,new)==row["box"],"wrong comparison")
        a,b=first_box(old,w,h)[1],first_box(new,w,h)[1]
        require(row["planner_center_px"]==(math.dist(a,b) if a and b else None),"wrong center")
        policy=row["planning"]
        require("error" not in policy,"missing offline plan comparison")
        require(policy["same_feasibility"]==(policy["feasible"]==bool(base["planned"])) and
                policy["same_branch"]==(policy["branch"]==base.get("branch","none")),"wrong planner outcome")
        prior=read(case/"plan.json")["proposal"]
        require(policy["same_prior"]==(policy["prior"]==bool(prior.get("thin_prior"))), "wrong thickness flag")
        if policy["feasible"] and prior["ok"]:
            require(policy["same_arm"]==(policy["arm"]==prior["arm"]), "wrong arm comparison")
            require(abs(policy["delta_close"]-(policy["close"]-prior["grip_close"]))<1e-8,"wrong grip comparison")
            x,y=policy["grasp"],prior["grasp"]
            diff=1000*math.dist([x[k] for k in "xyz"],[y[k] for k in "xyz"])
            require(math.isclose(diff,policy["delta_mm"],abs_tol=1e-8),"wrong grasp shift")
        if row["sweep"]:warm.append(row["seconds"])
    require(r["first_s"]==r["rows"][0]["seconds"] and
            [min(warm),statistics.median(warm),max(warm)]==[r[k] for k in ("warm_min_s","warm_median_s","warm_max_s")],
            "warm timing summary")
    print(tag,"predictions",len(r["rows"]),"branch changes",
          sum(not row["planning"]["same_branch"] for row in r["rows"]),
          "feasibility changes",sum(not row["planning"]["same_feasibility"] for row in r["rows"]),
          "arm changes",sum(row["planning"]["same_arm"] is False for row in r["rows"]),
          "max grasp drift (mm)",max((row["planning"].get("delta_mm",0) for row in r["rows"])))
    return r["warm_median_s"]


if __name__=="__main__":
    print(verify_reference())
    print(verify_probe())
