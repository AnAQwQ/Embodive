"""Run six isolated RoboDojo layouts with a frozen offline visual policy on Linux.

Start in the RoboDojo checkout using its Isaac Sim 5.1 Python environment.
The process group deadline includes Kit launch, detection, motion and exit.
"""
from pathlib import Path
from importlib import metadata
import argparse
import hashlib
import json
import math
import os
import platform
import re
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent
RESULTS = ROOT/"results"
IDS = tuple(range(6))
LIMIT = 520
FLAGS = ["--mode", "dino", "--detector-device", "cpu", "--anchor", "--slender",
         "--warm-camera", "--capture-end"]
LAYOUT = "Assets/Eval_Layout/RoboDojo/arx_x5/0/general_pickup_{}.json"


def read(p):
    return json.loads(p.read_bytes())


def write(p, data):
    with p.open("x", encoding="utf8") as fp:
        json.dump(data, fp, ensure_ascii=False, indent=2, allow_nan=False)


def sha(p):
    with p.open("rb") as fp:
        return hashlib.file_digest(fp, "sha256").hexdigest()


def freeze(tag):
    checkout = Path.cwd()
    detector = ROOT.parent/"Embodive-Lab"/"gdino"
    rev = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    assets = [LAYOUT.format(i) for i in IDS] + [
        "Assets/Robots/x5/X5A.urdf", "env_cfg/arx_x5.yml",
        "task/RoboDojo/config/general_pickup.yml", "third_party/IsaacLab/apps/isaaclab.python.kit"]
    return dict(tag=tag, ids=list(IDS), config_seed=0, reset_seeds=list(IDS), flags=FLAGS,
                cap=200, deadline_s=LIMIT, paused=True, independent_processes=True,
                on_failure="count as zero, no retry", policy="top valid box only",
                versions={n:metadata.version(n) for n in ("isaacsim","torch","transformers")},
                python=platform.python_version(), revision=rev,
                assets={name:sha(checkout/name) for name in assets},
                detector={p.name:sha(p) for p in sorted(detector.iterdir())
                          if p.is_file() and p.suffix in (".safetensors",".json",".txt")},
                hashes={p.name:sha(p) for p in sorted(ROOT.glob("x5_*.py"))})


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def classify(folder, manifest, i):
    """Audit a cold run, including failures where Kit still exited normally."""
    protocol = read(folder/"protocol.json")
    opts = dict(tag=folder.name, layouts=[i], mode="dino", detector_device="cpu",
                close=None, height=None, plane=None, tcp=.145, capture_end=True,
                warm_camera=True, anchor=True, slender=True, diagnostics=False)
    require(protocol["options"]==opts and protocol["hashes"]==manifest["hashes"]
            and protocol["config_seed"]==0 and protocol["reset_seeds"]==[i], "protocol drift")
    result = read(folder/"results.json")
    require(len(result["attempts"])==1 and not result["not_started"], "incomplete trial")
    a = result["attempts"][0]
    require(a["layout"]==i and a["mode"]=="dino", "wrong layout or policy")
    if a.get("abort"):
        return dict(status="abort", error=a["abort"])
    d = folder/f"x5_d{i}"
    require(a == read(d/"summary.json") and a["native_limit"]==200 and a["paused"], "bad summary")
    plan = read(d/"plan.json")
    require(sha(d/"plan.json")==a["plan_sha256"] and a["planned"]==len(plan["actions"])
            and 0<=a["steps"]<=a["planned"]<=200, "bad plan")
    require(sha(d/"head.png")==a["head_sha256"] and (d/"end.jpg").stat().st_size>0, "image")
    pred = read(d/"dino.json")
    require(pred==a["detection"] and pred["device"]=="cpu" and
            pred["weights_sha256"]==manifest["detector"]["model.safetensors"], "detector")
    warm=read(d/"warmup.json")
    first=warm["boot"]["before"]
    require([r["n"] for r in warm["rows"]]==[12,24] and warm["boot"]["renders"]==10, "renders")
    for state in [warm["boot"]["after"], warm["boot"]["first"], *[r["clock"] for r in warm["rows"]]]:
        require(first["commands"]==state["commands"]==0 and first["frame"]==state["frame"]
                and first["substep"]==state["substep"] and abs(first["sim_time"]-state["sim_time"])<=1e-6
                and len(first["joints"])==len(state["joints"])==14
                and all(abs(x-y)<=1e-6 for x,y in zip(first["joints"],state["joints"])), "physics drift")
    ok = a["reward"]>.999 and a["steps"]>0
    require(isinstance(a["success"],bool) and ok==a["success"] and result["successes"]==int(ok)
            and (not ok or a["score"]==100) and math.isfinite(a["target_lift_m"]), "reward mismatch")
    proposal = plan["proposal"]
    status = "success" if ok else "execution_failed"
    if not a["planned"]:
        status = "no_detection" if a.get("failure")=="no_detection" else "no_plan"
    return dict(status=status, reward=a["reward"], score=a["score"], steps=a["steps"],
                lift_m=a["target_lift_m"], first_box=next(iter(pred["candidates"]), None),
                branch=a.get("branch"), thin_prior=proposal.get("thin_prior",False),
                close=proposal.get("grip_close"), reason=a.get("failure"),
                first_action_s=a["first_action_s"], motion_s=a["motion_wall_s"])


def run(cmd, log):
    with log.open("xb") as out:
        child = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            return child.wait(timeout=LIMIT)
        except BaseException:
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            child.wait()
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tag")
    tag = parser.parse_args().tag
    if not re.fullmatch("x5_[a-zA-Z0-9_]+", tag):
        parser.error("Use a fresh x5_ tag")
    require(Path(os.environ.get("ROBODOJO_ROOT", ".")).resolve()==Path.cwd(), "mismatched checkout")
    os.environ["ROBODOJO_ROOT"]=str(Path.cwd())
    out = RESULTS/tag
    out.mkdir(parents=True, exist_ok=False)
    require(all(not (RESULTS/f"{tag}_{i}").exists() for i in IDS), "old case")
    os.environ["X5_POLICY_PY"] = sys.executable
    manifest = freeze(tag)
    require("model.safetensors" in manifest["detector"], "missing weights")
    write(out/"manifest.json", manifest)
    rows=[]
    for i in IDS:
        folder = RESULTS/f"{tag}_{i}"
        t = time.monotonic()
        row = dict(layout=i, status="abort", returncode=None)
        try:
            require(freeze(tag)==manifest and read(out/"manifest.json")==manifest, "frozen inputs changed")
        except Exception as exc:
            print("FREEZE FAILED", i, repr(exc), flush=True)
            row.update(error="freeze_failed")
            write(out/f"case_{i}.json", row)
            rows.append(row)
            break
        try:
            cmd = [sys.executable, "-u", "-B", str(ROOT/"x5_eval.py"), folder.name, str(i), *FLAGS]
            row["returncode"]=run(cmd, out/f"{i}.log")
            require(row["returncode"]==0,"nonzero exit")
            row.update(classify(folder, manifest, i))
        except subprocess.TimeoutExpired:
            row.update(status="timeout")
        except Exception as exc:
            row.update(error=type(exc).__name__)
            print("error",i,repr(exc),flush=True)
        row["total_s"]=time.monotonic()-t
        rows.append(row)
        write(out/f"case_{i}.json", row)
        print("CASE", i, row["status"], round(row["total_s"],2),flush=True)
    rows.extend(dict(layout=i,status="not_started") for i in IDS[len(rows):])
    success = sum(r["status"]=="success" for r in rows)
    write(out/"results.json", dict(manifest_sha256=sha(out/"manifest.json"),rows=rows,
                                  successes=success,registered=len(IDS)))
    print("COMPLETE",success,len(IDS),flush=True)


if __name__=="__main__":
    main()
