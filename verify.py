"""Independently check portable records. Does not rerun Isaac or contact a cloud service."""
from pathlib import Path
import hashlib
import json
import math
from PIL import Image
from real_batch import parse_partition

ROOT=Path(__file__).resolve().parent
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
    if (folder/"input.png").exists():
        from make_media import load_trial
        load_trial(folder)
    groups=s["decision"].split("|")
    must(len(groups)==3 and sorted("".join(groups))==list("1234"),"not a permutation")
    for g,k in zip(groups,("car","watch","camera")):
        must(sorted(g)==sorted(pre["expected"][k]),"wrong semantic group")
    rows=[json.loads(r) for r in (folder/"executed.jsonl").read_text().splitlines()]
    must(rows[-1]["stage"]=="complete" and rows[-1]["tick"]==s["ticks"],"nonterminal trace")
    must(s["verified_input"] and s["attempts"]==1 and s["hardware_commands"]==0,"invalid experiment")
    from table import inside
    from motion import HOME
    final,arms,grasp=rows[-1]["snapshot"]
    must(grasp is None and len(final)==4,"missing object or unreleased gripper")
    expected={k:b for g,b in zip(groups,"LMR") for k in g}
    must({o["id"]:inside((o["x"],o["y"],o["z"])) for o in final}==expected,"incorrect terminal bins")
    must(all(math.dist(arms[a],(*q,1.))<.001 for a,q in HOME.items()),"failed return")
    return pre["seed"]


def verify_physics(s):
    must(s["complete"] and s["home"] and s["physical_robot_commands"]==0,"not complete")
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
    return transports


def controls():
    audit=read(E/"bins_audit.json")
    results=audit["trials"]
    series=("bins_primary","bins_swapped","bins_open")
    for tag,n in zip(series,(4,4,0)):
        s=read(E/tag/"summary.json")
        must(verify_physics(s)==n,"control result changed")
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
    must(report["precommit_sha256"]==digest(folder/"precommit.json"),"cloud binding")
    image=ROOT/"media"/"g1_input.jpg"
    must(digest(image)==pre["image_sha256"],"source view")
    raw=Image.open(image).convert("RGB").resize((1280,720),Image.Resampling.LANCZOS).tobytes()
    # Different libjpeg or Pillow versions may decode/resample slightly differently.
    match=hashlib.sha256(raw).hexdigest()==pre["rgb_sha256"]
    must(report["attempts"]==1 and report["valid"] and report["hardware_commands"]==0,"cloud attempts")
    decision=parse_partition(report["raw_action"])
    must(decision and decision==report["decision"],"command mapping")
    correct=all(sorted(g)==pre["expected"][k] for g,k in zip(decision.split("|"),pre["slots"]))
    must(correct==report["semantically_correct"],"semantic mismatch")
    score=read(folder/"physics.json")
    execution=read(E/("exec_"+name)/"summary.json")
    must(score["decision"]==decision==execution["decision"],"handoff")
    must(score["plan_sha256"]==execution["plan_sha256"],"plan link")
    count=verify_physics(execution)
    must(score["task_success"]==(correct and count==4 and score["max_reset_error_m"]<=.001),"invalid end result")
    return dict(task=name,physical=count,semantic=correct,success=score["task_success"],resampled_pixels_match=match)


def main():
    seeds=[verify_sort(p) for p in sorted(E.glob("sort_20*"))]
    must(seeds==[1239146168,*range(18421,18426)],"missing sort trial")
    controls()
    print("Six synthetic decisions and three physical controls verified.")
    for name in ("g1_color_a","g1_color_b"):
        if (E/("live_"+name)).exists():print(json.dumps(live(name)))


if __name__=="__main__":main()
