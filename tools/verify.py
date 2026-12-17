"""Independently check portable records. Does not rerun Isaac or contact a cloud service."""
from pathlib import Path
import hashlib
import json
import math
from PIL import Image
from experiments.cloud import parse_partition

ROOT=Path(__file__).resolve().parents[1]
E=ROOT/"evidence"


def must(condition,why):
    if not condition:raise ValueError(why)


def read(p):
    return json.loads(p.read_bytes())


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def verify_sort(folder):
    pre=read(folder/"precommit.json")
    s=read(folder/"summary.json")
    must(s["precommit_sha256"]==digest(folder/"precommit.json"),"bad sort precommit")
    if pre["seed"]==1239146168:
        must((folder/"input.png").is_file() and (folder/"result.png").is_file(),"missing raw demo images")
    else:
        frozen=E/"sort_validation"/(str(pre["seed"])+".json")
        must(digest(frozen)==s["precommit_sha256"],"changed registered scene")
    if (folder/"input.png").exists():
        from .media.make_media import load_trial
        load_trial(folder)
    groups=s["decision"].split("|")
    must(len(groups)==3 and sorted("".join(groups))==list("1234"),"not a permutation")
    for g,k in zip(groups,("car","watch","camera")):
        must(sorted(g)==sorted(pre["expected"][k]),"wrong semantic group")
    rows=[json.loads(r) for r in (folder/"executed.jsonl").read_text().splitlines()]
    must(rows[-1]["stage"]=="complete" and rows[-1]["tick"]==s["ticks"],"nonterminal trace")
    must(s["verified_input"] and s["attempts"]==1 and s["hardware_commands"]==0,"invalid experiment")
    from embodive.table import inside
    from embodive.motion import HOME
    final,arms,grasp=rows[-1]["snapshot"]
    must(grasp is None and len(final)==4,"missing object or unreleased gripper")
    expected={k:b for g,b in zip(groups,"LMR") for k in g}
    must({o["id"]:inside((o["x"],o["y"],o["z"])) for o in final}==expected,"incorrect terminal bins")
    must(all(math.dist(arms[a],(*q,1.))<.001 for a,q in HOME.items()),"failed return")
    return pre["seed"]


def verify_physics(s):
    must(s["home_max_link_error_m"]<=.015 and s["complete"] and s["home"] and s["physical_robot_commands"]==0,"not complete")
    must(abs(s["steps"]/s["hz"]-s["simulation_s"])<1e-6,"clock mismatch")
    must(set(s["items"])==set("1234"),"item mismatch")
    slots={k:b for b,g in zip(("car","watch","camera"),s["decision"].split("|")) for k in g}
    transports=0
    for k,obj in s["items"].items():
        must(slots[k]==obj["requested_bin"],"wrong motion target")
        picked=obj["longest_bilateral_lift_s"]>=.3 and obj["max_lift_mm"]>50
        landed=(obj["landed_bin"]==slots[k] and obj["released"] and obj["stable"] and obj["on_floor"])
        carried=bool(picked and obj["held_to_bin"] and obj["over_bin_bilateral_fraction"]>=.6 and landed)
        must(carried==obj["transported"] and picked==obj["measured_pick"],"inconsistent mechanics")
        transports+=int(carried)
    must(transports==s["transported"],"count mismatch")
    must((transports==4)==s["physical_completed"],"physical flag mismatch")
    return transports


def controls():
    audit=read(E/"bins_audit.json")
    results=audit["trials"]
    plans=read(E/"bins_plans.json")
    frozen=read(E/"bins_frozen.json")
    exits=read(E/"bins_exits.json")
    must(frozen["time"]<=plans["time"]<=exits["time"],"freeze order")
    must(exits["returncodes"]==audit["process_returncodes"],"outer status")
    series=("bins_primary","bins_swapped","bins_open")
    for tag,n in zip(series,(4,4,0)):
        s=read(E/tag/"summary.json")
        must(verify_physics(s)==n,"control result changed")
        must(read(E/tag/"started.json")["plan_sha256"]==plans["plan_sha256"][tag]==s["plan_sha256"],"control start")
        must(s["open_control"]==(tag=="bins_open") and s["counterfactual"]==(tag=="bins_swapped"),"control flags")
        if tag=="bins_open":
            must(s["measured_picks"]==s["placed"]==0 and all(o["max_lift_mm"]<5 and not o["placed"] and not o["measured_pick"] for o in s["items"].values()),"open grippers must fail to lift")
        must(s["plan_sha256"]==results[tag]["sha256"]["plan.json"],"plan mismatch")
        must(s["semantic_match"]==(tag!="bins_swapped"),"semantic control")
    a,b,c=(results[k] for k in series)
    must(a["arm_hashes"]==c["arm_hashes"],"open arm control mismatch")
    for key in ("arm_hashes","landed"):
        must({k for k,v in a[key].items() if v!=b[key][k]}==set("23"),"swap mismatch")
    must(audit["passed"] and audit["evaluator_status"]["bins_swapped"]==1,"unexpected status")
    cup=read(E/"cup.json")
    must(len({m["cmd_sha256"] for m in cup.values()})==1,"cup commands differ")
    must(all(m["measured_pick"] for m in cup.values()) and not read(E/"open_control.json")["prefetch8"]["measured_pick"],"cup control")


def live(name):
    folder=E/("live_"+name)
    report=read(folder/"summary.json")
    pre=read(folder/"precommit.json")
    campaign=read(E/"campaign_00.json")
    index=("g1_color_a","g1_color_b").index(name)
    key=digest(folder/"precommit.json")
    launch=read(folder/"started.json")
    must(index==launch["sequence"] and key==launch["precommit_sha256"],"sequence")
    must(report["task"]==pre["task"]==name and report["precommit_sha256"]==key,"cloud binding")
    must(len(campaign["trials"])==2 and campaign["trials"][index]=={"name":name,"precommit_sha256":key},"campaign order")
    from experiments.cloud import contract
    _,protocol=contract(name)
    must(pre["prompt"]==protocol["prompt"] and pre["expected"]==protocol["expected"],"wrong task prompt")
    image=ROOT/"media"/"g1_input.jpg"
    must(digest(image)==pre["image_sha256"],"source view")
    raw=Image.open(image).convert("RGB").resize((1280,720),Image.Resampling.LANCZOS).tobytes()
    # Different libjpeg or Pillow versions may decode/resample slightly differently.
    match=hashlib.sha256(raw).hexdigest()==pre["rgb_sha256"]
    must(match,"resampled image changed, check Pillow and libjpeg versions")
    must(report["attempts"]==1 and report["valid"] and report["hardware_commands"]==0,"cloud attempts")
    decision=parse_partition(report["raw_action"])
    must(decision and decision==report["decision"],"command mapping")
    correct=all(sorted(g)==pre["expected"][k] for g,k in zip(decision.split("|"),pre["slots"]))
    must(correct==report["semantically_correct"],"semantic mismatch")
    score=read(folder/"physics.json")
    execution=read(E/("exec_"+name)/"summary.json")
    must(score["task"]==name and score["semantic"]==correct and correct==execution["semantic_match"],"semantic flag")
    must(score["decision"]==decision==execution["decision"],"handoff")
    must(score["plan_sha256"]==execution["plan_sha256"],"plan link")
    must(score["plan_sha256"]==read(E/("exec_"+name)/"started.json")["plan_sha256"],"started plan")
    count=verify_physics(execution)
    must(score["transported"]==count and score["physical"]==execution["physical_completed"],"execution flags")
    must(score["max_reset_error_m"]==execution["initial_xyz_error_m"],"reset error mismatch")
    must(score["task_success"]==(correct and count==4 and score["max_reset_error_m"]<=.001),"invalid end result")
    must(score["task_success"] and execution["passed"],"claimed successful task failed")
    return dict(task=name,physical=count,semantic=correct,success=score["task_success"],resampled_pixels_match=match)


def offsets():
    from experiments.g1.g1_offset import IDS, DEVELOPMENT, EVALUATION, summarize
    for tag,expected in [("offset_dev01",DEVELOPMENT),("offset_eval01",EVALUATION)]:
        protocol=read(E/tag/"protocol.json")
        results=read(E/tag/"results.json")
        must(protocol["ids"]==list(IDS) and protocol["shifts_mm"]==list(map(list,expected)),"perturbation order")
        for name,h in protocol["hashes"].items():
            file={"summary.json":E/"live_g1_color_a"/"summary.json","g1_input.jpg":ROOT/"media"/name}.get(name,ROOT/"experiments"/"g1"/name)
            must(digest(file)==h,"offset series source changed "+name)
        records=results["records"]
        must(len(records)==len(expected) and summarize(records)==results["summary"],"pair summary")
        for pair,shifts in zip(records,expected):
            must(len(pair)==2 and [r["visual"] for r in pair]==[False,True],"unpaired comparison")
            for row in pair:
                items=row["items"]
                must(set(items)==set(IDS),"missing item")
                for id,requested in zip(IDS,shifts):
                    item=items[id]
                    must(abs(row["actual_m"][id]*1000-requested)<=1,"offset reset drift")
                    must(math.isclose(row["residual_mm"][id],1000*(row["estimates_m"][id]-row["actual_m"][id]),abs_tol=1e-8),"offset residual")
                    if not row["visual"]:must(row["estimates_m"][id]==0,"changed baseline")
                    must(item["transported"]==(item["measured_pick"] and item["held_to_bin"] and item["placed"]),"object score")
                must(row["transported"]==sum(obj["transported"] for obj in items.values()),"bad object count")
                must(row["success"]==(row["transported"]==4 and row["first_failure"] is None),"episode score")
        if tag=="offset_eval01":
            c=results["summary"]
            must(c["fixed"]["full"]==2 and c["rgb"]["full"]==8 and c["contingency"]["rescued"]==6,"unseen outcomes")
            must([c[k]["transported"] for k in ("fixed","rgb")]==[26,32],"transport count")
            print("Verified 8 held-out pairs and 2 separate development pairs.")


def main():
    seeds=[verify_sort(p) for p in sorted(E.glob("sort_20*"))]
    must(seeds==[1239146168,*range(18421,18426)],"missing sort trial")
    from embodive.agent_api import replay
    must(replay()==dict(g1_color_a="24|3|1",g1_color_b="34|2|1",x5_d7=[267,187]),"intent handoff")
    controls()
    offsets()
    from .verify_transfer import verify_transfer
    from .verify_reference import verify_reference, verify_probe, verify_resident
    dev = verify_transfer()
    print("X5 development point and transfer verified:", dev["first_answer"])
    statuses=verify_reference()
    must(statuses==["success","success","execution_failed","success","success","execution_failed"],"changed suite")
    must(verify_probe()==[3,2,None,3], "changed prompt probe")
    print("Four of six local X5 trials and both prompt pairs verified.")
    for tag in ("resident_cpu01","resident_cuda01"):
        print("Warm median, seconds:",tag,round(verify_resident(tag),6))
    cpu=read(E/"resident_cpu01"/"results.json")
    gpu=read(E/"resident_cuda01"/"results.json")
    must(cpu["inputs"]==gpu["inputs"] and cpu["dtype"]==gpu["dtype"], "incomparable inputs")
    for record in (cpu,gpu):
        for row in record["rows"]:
            diag=row["planning"]
            must(diag["same_branch"] and diag["same_feasibility"] and diag["same_arm"] and diag["same_prior"],
                 "branch, arm or thickness comparison changed")
            must(diag["delta_mm"]<.0011 and row["planner_center_px"]<.00043,"drift claim")
    from .verify_reference import verify_validation, verify_revision
    gpu_summary=verify_validation()
    must(gpu_summary==dict(within_20s=2, successful=0, registered=3), "GPU validation changed")
    print("Resident GPU with simulation:",gpu_summary)
    must(verify_revision()==(1,2), "post-hoc development count changed")
    print("Post-hoc development results: 1 of 2.")
    from .visual_check import check
    end=read(E/"visual_check.json")
    for label in ("a","b","open"):
        photo=ROOT/"media"/("end_"+label+".jpg")
        output=check(photo)
        must(output["image_sha256"]==end[label]["image_sha256"] and output["rules"]==end[label]["rules"],"RGB diagnostic changed")
        must(output["rules"]=={k:"accept" if k==label else "reject" for k in ("a","b")},"RGB diagnostic unexpected")
    print("Six synthetic decisions and three physical controls verified.")
    for name in ("g1_color_a","g1_color_b"):
        print(json.dumps(live(name)))
    from .verify_native import verify_native
    print("G1 native head frame, decisions and physical scores verified:", verify_native())


if __name__=="__main__":main()
