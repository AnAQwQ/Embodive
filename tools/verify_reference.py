"""Offline consistency checks for the local detector experiment and prompt probe."""
import hashlib
import json
from pathlib import Path
from PIL import Image

from experiments import enable_x5_scripts

enable_x5_scripts()
from prompt_probe import CONFIG, assess
from x5_suite import IDS, FLAGS, LIMIT, classify, require
from x5_detect import WEIGHTS

PROJECT = Path(__file__).resolve().parents[1]
ROOT = PROJECT / "experiments" / "x5"
E = PROJECT / "evidence"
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


def verify_validation():
    from gpu_validation import audit, FLAGS as gpu_flags, FILES
    tag="validation_a"
    folder=E/tag
    m=read(folder/"manifest.json")
    rec=read(folder/"results.json")
    cold=read(folder/"startup.json")
    ref=read(E/SUITE/"manifest.json")
    require(m["tag"]==tag and m["ids"]==[12,13,14] and m["deadline_s"]==520 and
            m["first_action_threshold_s"]==20 and m["cap"]==200 and m["flags"]==gpu_flags and
            m["reference"]==sha(E/SUITE/"manifest.json") and m["model"]==WEIGHTS and
            m["code"]=={name:sha(ROOT/name) for name in FILES},"changed GPU registration")
    base=E/f"{SUITE}_0/x5_d0"
    require(sha(base/"head.png")==m["warmup_image"] and sha(base/"obs.json")==m["warmup_observation"]
            and cold["dtype"]==["torch.float32"],"wrong warmup")
    require(rec["registered"]==len(rec["rows"])==3 and sha(folder/"manifest.json")==rec["manifest_sha256"],
            "missing validation episode")
    nonces=set()
    sent=0
    for i,row in zip(m["ids"],rec["rows"]):
        require(row["layout"]==i and row==read(folder/f"case_{i}.json"),"changed validation order")
        case=E/f"x5_{tag}_{i}"/f"x5_d{i}"
        if row["status"] in ("abort","timeout"):
            require("error" in row or row["status"]=="timeout","missing abort code")
            continue
        req=read(case/"ready.json")
        require(req["nonce"] not in nonces and req["sequence"]==i-11, "repeated GPU exchange")
        nonces.add(req["nonce"])
        measured=audit(case,ref,i,req["nonce"])
        require(all(row[k]==v for k,v in measured.items()),"wrong GPU summary")
        with Image.open(case/"head.png") as im:
            require(hashlib.sha256(im.convert("RGB").tobytes()).hexdigest()==read(case/"dino.json")["rgb_sha256"],
                    "wrong GPU pixels")
        with Image.open(case/"end.jpg") as im:im.load()
        require(0<row["inference_s"]<=row["roundtrip_s"]<=row["perception_s"], "GPU timing order")
        sent+=row["within_20_s"]
    require(sum(row["status"]=="success" for row in rec["rows"])==rec["successes"],"native reward count")
    final=rec["rows"][-1]
    require(final["status"]=="no_supported_foreground" and final["steps"]==0 and final["first_s"] is None,
            "changed abstention")
    return dict(within_20s=sent,successful=rec["successes"],registered=rec["registered"])


def verify_revision():
    """Reconcile the pre-run selection, fresh inputs, actions and native scores."""
    import math
    from refinement import thin, recover_box
    from x5_eval import first_box
    from x5_detect import noun

    group=E/"revision_a"
    reg=read(group/"protocol.json")
    ids=reg["ids"]
    require(ids==[12,13,14] and reg["limit_s"]==LIMIT and reg["code"]==sha(ROOT/"refinement.py")
            and reg["source"]==sha(E/"validation_a/manifest.json"),"revision source changed")
    frozen=["protocol.json","eligible.json",*[f"screen_{i}.json" for i in ids]]
    require(read(group/"reviewed.json")=={name:sha(group/name) for name in frozen},"screen changed")

    def check_trigger(audit,pred):
        prior=audit["original"]
        result=audit["revised"]
        box,_=first_box(pred,640,480)
        rank=1
        reason="unchanged"
        valid=False
        if thin(box,prior):
            reason="thin_handle"
            if result["ok"]:
                a,b=prior["grasp"],result["grasp"]
                shift=math.hypot(a["u"]-b["u"],a["v"]-b["v"])
                require(math.isclose(shift,audit["pixel_shift"]) and result["grasp_height_m"]==.016
                        and result["projection_height_m"]==.009,"wrong thin handle correction")
                valid=shift<=12 and .014<=b["width"]<=.035
        elif recover_box(pred,prior["reason"]):
            reason="unsupported_gripper_region"
            rank=2
            valid=result["ok"] and .02<=result["grasp"]["width"]<=.08
        else:
            require(prior==result,"unexplained plan change")
        valid=valid and result["estimated_tip_clearance_m"]>=.001 and result["tool_separation_m"]>=.115
        require((rank,reason,valid)==(audit["rank"],audit["reason"],audit["eligible"]),"changed trigger")
        return valid

    selected=[]
    for i in ids:
        case=E/f"x5_validation_a_{i}/x5_d{i}"
        screen=read(group/f"screen_{i}.json")
        require(reg["inputs"][str(i)]=={n:sha(case/n) for n in ("head.png","camera.json","obs.json","dino.json")}
                and screen["original"]==read(case/"plan.json")["proposal"],"wrong parent for revision")
        if check_trigger(screen,read(case/"dino.json")):selected.append(i)
    require(selected==read(group/"eligible.json")==read(group/"started.json")["ids"]==[13,14],"changed selection")
    report=read(group/"results.json")
    require(report["attempts"]==len(selected)==len(report["rows"]),"missing revision case")
    for i,row in zip(selected,report["rows"]):
        case=group/f"trial_{i}/x5_d{i}"
        require(row["layout"]==i and row==read(case/"summary.json"),"wrong revision summary")
        files=("head.png","obs.json","camera.json","dino.json","review.json","plan.json")
        require(row["hashes"]=={n:sha(case/n) for n in files},"changed revision artifacts")
        for file in ("head.png","end.jpg","render24.jpg"):
            with Image.open(case/file) as image:
                image.load()
                require(image.size==(640,480),"unexpected X5 image size")
        pred=read(case/"dino.json")
        target=read(case/"obs.json")["instruction"]
        require(pred["weights_sha256"]==WEIGHTS and pred["device"]=="cuda" and pred["query"]==noun(target)
                and not pred["warm"],"wrong revision detector")
        warm=read(case/"warmup.json")
        boot=warm["boot"]
        start=boot["before"]
        require(boot["renders"]==10 and [r["n"] for r in warm["rows"]]==[12,24],"wrong pre-roll")
        for state in [boot["after"],boot["first"],*[r["clock"] for r in warm["rows"]]]:
            require(state["commands"]==start["commands"]==0 and state["frame"]==start["frame"]
                    and state["substep"]==start["substep"] and abs(state["sim_time"]-start["sim_time"])<=1e-6
                    and len(state["joints"])==len(start["joints"])==14
                    and all(abs(x-y)<=1e-6 for x,y in zip(state["joints"],start["joints"])),"revision pre-roll drift")
        review=read(case/"review.json")
        parent=E/f"x5_validation_a_{i}/x5_d{i}"
        require(target==read(parent/"obs.json")["instruction"],"changed instruction")
        if i==13:
            require(review["reason"]=="thin_handle" and row["success"] and row["steps"]==111
                    and row["planned"]==129 and round(row["lift_m"]*1000,1)==102.1,
                    "wrong spatula trial")
        if i==14:
            require(review["reason"]=="unchanged" and review["original"]["steps"]==124
                    and not row["allowed"] and row["planned"]==row["steps"]==0
                    and row["reward"]==row["lift_m"]==0,"wrong abstention trial")
            old=read(parent/"dino.json")["candidates"][:2]
            new=pred["candidates"][:2]
            require([round(c["score"],4) for c in old+new]==[.3083,.3061,.3025,.2911],"box scores")
            for a,b in zip(old,reversed(new)):
                require(len(a["box"])==len(b["box"])==4 and
                        max(abs(x-y) for x,y in zip(a["box"],b["box"]))<1,"wrong ranking change")
        allowed=(check_trigger(review,pred) and review["reason"]==read(group/f"screen_{i}.json")["reason"])
        actions=read(case/"plan.json")["actions"]
        require(allowed==row["allowed"]==bool(actions) and row["planned"]==len(actions)
                and 0<=row["steps"]<=len(actions)<=200,"unauthorized revision plan")
        require(all(len(a)==14 and all(math.isfinite(v) for v in a) for a in actions),"invalid X5 command")
        if allowed:
            require(review["revised"]["steps"]==len(actions) and row["steps"]>0,"missing revision trajectory")
        success=row["steps"]>0 and row["reward"]>.999
        require(row["success"]==success and (not success or row["lift_m"]>.1 and row["score"]==100)
                and (success or row["steps"]==len(actions)),"changed revision reward")
    require(sum(row["success"] for row in report["rows"])==report["successes"],"revision total")
    return report["successes"],report["attempts"]


if __name__=="__main__":
    print(verify_reference())
    print(verify_probe())
