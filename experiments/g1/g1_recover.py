"""One optional local retry after a failed bilateral grasp in the AgiBot G1 simulator."""
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent


def read(file):
    return json.loads(file.read_bytes())


def dump(file, data):
    with file.open("x") as stream:
        json.dump(data, stream, allow_nan=False, sort_keys=True)


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def render(folder):
    from g1_movie import Scene
    info = read(folder/"capture.json")
    row = info["frame"]
    view = Scene(folder, info["geometry"], [row], 1.)
    view.render(0, row, clean=True).save(folder/"frame.jpg", quality=96, subsampling=0)


def adapt(folder):
    """This process gets the RGB image and old task, never a pose array."""
    from PIL import Image
    from g1_relocate import locate
    import batch_cups
    from g1_bins import plan_one
    job = read(folder/"job.json")
    with Image.open(folder/"frame.jpg") as photo:
        t = time.perf_counter()
        xy = locate(photo.convert("RGB"), job["id"])
        vision = time.perf_counter()-t
    if len(xy)!=2 or not all(map(math.isfinite,xy)) or xy[1]*job["source"][1] <= 0:
        raise ValueError("outside assigned arm workspace")
    if math.dist(xy,job["source"]) > .128:
        raise ValueError("displacement outside registered range")
    job["source"] = xy
    t = time.perf_counter()
    dump(folder/"estimate.json",dict(xy=xy,frame=sha(folder/"frame.jpg"),vision_s=vision))
    failures = []
    try:
        path = plan_one(job, batch_cups, False)
    except ValueError:
        failures.append(dict(reason="fixed_orientation_exhausted"))
        from pitch_route import side_grasp
        try:
            path = side_grasp(job,batch_cups,failures)
        finally:
            dump(folder/"search.json",failures)
    dump(folder/"new.json", dict(xy=xy, path=path["path"], jaw=path["jaw"],
         yaw=path["yaw_deg"],pitch=[path["tilt_deg"],path.get("end_tilt",path["tilt_deg"])],
         dense=path.get("dense"),residual=path["max_weighted_fk_error"],vision_s=vision, ik_s=time.perf_counter()-t, frame=sha(folder/"frame.jpg")))


def snapshot(sim, row, plan, folder):
    """Copy measured robot transforms into a disposable USD stage, never the live stage."""
    from pxr import Usd
    from measured_replay import Replay
    stage = Usd.Stage.CreateInMemory()
    stage.GetRootLayer().TransferContent(sim.stage.GetRootLayer())
    replay = Replay(stage)
    replay.capture(sim.iface)
    replay.save(folder/"measured.usdc")
    dump(folder/"capture.json", dict(frame={k:row[k] for k in ("tips","scene")},
                                    geometry={k:plan[k] for k in ("ids","labels","size_m")}))


def worker(mode, folder):
    root = Path.cwd()
    if not (root/"batch_cups.py").is_file():
        raise RuntimeError("not in simulator root")
    env = dict(HOME=os.environ["HOME"], PATH="/usr/bin:/bin", PYTHONNOUSERSITE="1",
               PYTHONDONTWRITEBYTECODE="1", OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
               GENIESIM_ASSETS_PATH=str(root/"GenieSimAssets"),
               PYTHONPATH=os.pathsep.join(map(str,(HERE,root,root/"genie_sim/source/geniesim_benchmark/src"))))
    with (folder/(mode+".log")).open("xb") as log:
        subprocess.run([str(root/".probe/bin/python"),"-B",str(Path(__file__).resolve()),mode,str(folder)],
                       cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=100)


def changed_path(sim, dest, plan, job, last, event):
    key = job["id"]
    folder = dest/("retry_"+key)
    folder.mkdir()
    start = time.perf_counter()
    snapshot(sim, last, plan, folder)
    worker("render",folder)
    event["render_wall_s"] = time.perf_counter()-start
    event["frame_sha256"] = sha(folder/"frame.jpg")
    # Keep the command input in its own directory. No snapshot or scene info.
    policy = folder/"policy"
    policy.mkdir()
    (policy/"frame.jpg").write_bytes((folder/"frame.jpg").read_bytes())
    dump(policy/"job.json",{k:job[k] for k in ("id","arm","source","destination","bin")})
    try:
        worker("adapt",policy)
    finally:
        for filename in ("estimate.json","search.json"):
            if (policy/filename).exists():
                event[filename.split(".")[0]+"_record"]=read(policy/filename)
    update = read(policy/"new.json")
    if update["frame"]!=event["frame_sha256"] or update["jaw"]!=job["jaw"]:
        raise RuntimeError("bad observation binding")
    event.update(dense=update["dense"],pitch=update["pitch"],yaw=update["yaw"],fk_error=update["residual"],estimate=update["xy"],vision_s=update["vision_s"],ik_s=update["ik_s"],
                 update_sha256=sha(policy/"new.json"),adapt_wall_s=time.perf_counter()-start)
    return update["path"]


def run_item(job, sim, dest, plan, execute, track, initial_home, settled, hz, rest):
    from g1_bins_sim import _probe
    from g1_bins import OPEN
    mode = read(HERE/"mode.json")
    key = job["id"]
    events = []
    path = job["path"]
    for attempt in range(2):
        split = next(i for i, part in enumerate(path) if part[0]=="transfer")
        start = sim.i
        t = time.perf_counter()
        rows = execute(job,path[:split])
        recent = rows[-round(.20*hz):]
        bilateral = sum(r["both"] for r in recent)/len(recent)
        dispatch = bilateral >= .50
        event = dict(attempt=attempt, start=start, check=sim.i, bilateral=bilateral,
                     commands=hashlib.sha256(json.dumps([r["cmd"] for r in rows],sort_keys=True).encode()).hexdigest(),
                     transfer=dispatch)
        if dispatch:
            rows.extend(execute(job,path[split:]))
        else:
            rows.extend(execute(job,[("failed_open",.40,{job["jaw"]:OPEN}),*path[-2:]]))
        events.append(event)
        event.update(stop=sim.i, execution_wall_s=time.perf_counter()-t, **_probe(rows,rest[key],hz))
        if dispatch:
            held=[row for row in rows if row["phase"] in ("transfer","lower","over_bin")]
            missed=worst=0
            for row in held:
                missed=0 if row["both"] else missed+1
                worst=max(missed,worst)
            gaps=[math.dist(r["obj"][:3],r["tip"]) for r in held]
            event.update(longest_contact_loss_s=worst/hz,tip_range_mm=(max(gaps)-min(gaps))*1000,
                peak_tilt_deg=max(math.degrees(math.acos(max(-1.,min(1.,1.-2*(r["scene"][key][3]**2+
                    r["scene"][key][4]**2))))) for r in held),
                min_transfer_lift_mm=1000*min(r["obj"][2]-rest[key] for r in held if r["phase"]=="transfer"))
        if dispatch or attempt:
            break
        now = track()
        drift = max(math.dist(v,now[k]) for k,v in initial_home.items())
        last = rows[-1]
        event.update(home_error_m=drift, gap_m=last["gap"], touch=bool(last["touching_robot"]))
        if drift>.015 or last["gap"]<.9*settled[-1]["gap"] or event["touch"]:
            event["reject"]="not_clear"
            break
        if mode=="rgb":
            try:
                path = changed_path(sim,dest,plan,job,last,event)
            except (subprocess.SubprocessError,OSError,ValueError,RuntimeError) as exc:
                event["reject"]=type(exc).__name__
                print("RETRY_REJECTED",key,repr(exc),flush=True)
                break
        elif mode!="repeat":
            raise ValueError("invalid retry mode")
        if sim.i!=event["stop"]:
            raise RuntimeError("simulation advanced while preparing retry")
    return rows, bilateral, dispatch, events


if __name__=="__main__":
    {"adapt":adapt,"render":render}[sys.argv[1]](Path(sys.argv[2]))
