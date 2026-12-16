"""Isaac-only four-block surrogate sorting experiment. No hardware or cloud calls."""
import json
import math
import os
from pathlib import Path
import time

import numpy as np
if __package__:
    from .g1_bins import LABELS, OPEN, bind, digest
else:
    from g1_bins import LABELS, OPEN, bind, digest


WALL = .006
RIM = .038
FLOOR = .005
BALLAST = ((.89, .39, .17), (.18, .65, .77), (.55, .36, .82), (.94, .76, .12))


def object_path(k):
    return "/Sort/Block_" + k


def build(stage, *args):
    """Author the one initial scene. No pose writes are performed after attach."""
    import stage_g1 as sg
    from pxr import Usd, UsdGeom, UsdPhysics, Gf, PhysxSchema
    plan = json.loads((Path(os.environ["G1_BINS_DEST"])/"plan.json").read_text())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    stage.SetTimeCodesPerSecond(sg.HZ)
    sc = UsdPhysics.Scene.Define(stage, "/physicsScene")
    sc.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    sc.CreateGravityMagnitudeAttr(9.81)
    stage.DefinePrim("/Sort", "Xform")
    deck = plan["deck_z"]
    sg.block(stage, "/Sort/Table", (-.15, 0., deck-.024), (.64, .89, .048), (.48, .51, .56))
    hx, hy = plan["bin_half_inner"]
    for i, (bx, by) in enumerate(plan["bin_centers"]):
        base = "/Sort/Bin_" + LABELS[i]
        stage.DefinePrim(base, "Xform")
        color = ((.21, .48, .7), (.4, .73, .48), (.76, .45, .29))[i]
        sg.block(stage, base+"/Floor", (bx, by, deck+FLOOR/2), (2*hx, 2*hy, FLOOR), color)
        for j, sign in enumerate((-1, 1)):
            sg.block(stage, base+"/Side"+str(j), (bx+sign*(hx+WALL/2), by, deck+RIM/2),
                     (WALL, 2*hy+2*WALL, RIM), color)
            sg.block(stage, base+"/End"+str(j), (bx, by+sign*(hy+WALL/2), deck+RIM/2),
                     (2*hx, WALL, RIM), color)
    for job in plan["jobs"]:
        center = [*job["source"], deck + plan["size_m"][2]/2 + .004]
        obj = sg.block(stage, object_path(job["id"]), center, plan["size_m"],
                       BALLAST[int(job["id"])-1], True, plan["mass_kg"])
        if UsdPhysics.RigidBodyAPI(obj).GetKinematicEnabledAttr().Get():
            raise RuntimeError("kinematic surrogate")
        PhysxSchema.PhysxContactReportAPI.Apply(obj).CreateThresholdAttr(0.)
        PhysxSchema.PhysxRigidBodyAPI.Apply(obj).CreateSleepThresholdAttr(0.)
    ro = stage.DefinePrim("/G1", "Xform")
    if not ro.GetReferences().AddReference(str(sg.MODEL)):
        raise RuntimeError("G1 reference failed")
    initial = plan["initial"]
    ro.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*initial["position"]))
    ro.GetAttribute("xformOp:orient").Set(Gf.Quatd(*initial["quaternion"]))
    prims = list(Usd.PrimRange(ro))
    joints = {p.GetName(): p for p in prims if p.IsA(UsdPhysics.Joint)}
    bodies = [str(p.GetPath()) for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if len(bodies) != 42 or sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in prims) != 40:
        raise RuntimeError("incomplete G1 physics asset")
    for name, v in initial["joints"].items():
        sg.set_drive(joints, name, v, True)
    return dict(target=object_path(plan["ids"][0]), hand="l", joints=initial["joints"],
                links=[p for p in bodies if "/arm_" in p],
                model=str(sg.MODEL), body_count=len(bodies)), joints


def _extent(xyzw, size):
    """Axis-aligned half lengths of the measured oriented block."""
    x, y, z, w = xyzw
    n = x*x + y*y + z*z + w*w
    if not .99 < n < 1.01:
        raise ValueError("invalid PhysX orientation")
    r = np.eye(3) + 2/n*np.array([
        [-y*y-z*z, x*y-z*w, x*z+y*w],
        [x*y+z*w, -x*x-z*z, y*z-x*w],
        [x*z-y*w, y*z+x*w, -x*x-y*y]])
    return np.abs(r) @ np.asarray(size) / 2


def landing(plan, job, history):
    """Require the footprint inside all four walls, on its floor, at rest."""
    k = job["id"]
    center = np.array([r["scene"][k][:3] for r in history])
    ext = np.array([_extent(r["scene"][k][3:], plan["size_m"]) for r in history])
    hx, hy = plan["bin_half_inner"]
    floor = plan["deck_z"] + FLOOR
    bottom = center[:, 2] - ext[:, 2]
    on_floor = bool(np.all(abs(bottom-floor) <= .004))
    stable = float(np.max(np.ptp(center, axis=0))) < .004
    found = None
    for i, (bx, by) in enumerate(plan["bin_centers"]):
        if (np.all(abs(center[:, 0]-bx)+ext[:, 0] <= hx+.001) and
                np.all(abs(center[:, 1]-by)+ext[:, 1] <= hy+.001)):
            found = LABELS[i]
    released = all(k not in r["touching_robot"] for r in history)
    return dict(landed_bin=found, requested_bin=job["bin"], stable=stable, on_floor=on_floor,
                released=released, final_xyz=center[-1].tolist(),
                placed=bool(found == job["bin"] and stable and on_floor and released))


def _select(sim, job):
    side = job["arm"][0]
    sim.obj = object_path(job["id"])
    prefix = "/G1/gripper_"+side+"_"
    sim.tcp = prefix+"center_link"
    sim.fingers = [prefix+k+"_link4" for k in ("inner", "outer")]


def _read_pose(sim, path):
    state = sim.iface.get_rigidbody_transformation(path)
    if not state.get("ret_val"):
        raise RuntimeError("missing rigid body "+path)
    vals = list(map(float, state["position"])) + list(map(float, state["rotation"]))
    if not all(math.isfinite(v) for v in vals):
        raise RuntimeError("non-finite pose "+path)
    return vals


def _probe(rows, rest_z, hz):
    streak = longest = 0
    for r in rows:
        streak = streak + 1 if r["both"] and r["obj"][2] > rest_z+.05 else 0
        longest = max(streak, longest)
    held = [r for r in rows if r["phase"] == "over_bin"]
    frac = sum(r["both"] for r in held)/max(1, len(held))
    return dict(max_lift_mm=1000*(max(r["obj"][2] for r in rows)-rest_z),
                longest_bilateral_lift_s=longest/hz, bilateral_steps=sum(r["both"] for r in rows),
                over_bin_bilateral_fraction=frac,
                held_to_bin=bool(frac >= .6 and held[-1]["obj"][2] > rest_z+.025),
                measured_pick=longest >= .30*hz)


def run(sim, dest, cold):
    from stage_g1 import HZ, samples
    from pxr import PhysicsSchemaTools
    start = time.perf_counter()
    plan = json.loads((dest/"plan.json").read_text())
    source = Path(plan["source_dir"])
    bound = bind(source, plan["decision"], plan["open_control"])
    for k in ("precommit_sha256", "source_summary_sha256", "recorded_decision", "ids", "counterfactual"):
        if bound[k] != plan[k]:
            raise ValueError("decision source changed")
    if len(plan["jobs"]) != 4 or any(
            any(job[k] != value for k, value in ref.items()) for ref, job in zip(bound["jobs"], plan["jobs"])):
        raise ValueError("plan ID, pickup or bin binding changed")
    paths = {object_path(k): k for k in plan["ids"]}
    touching = set()
    def on_report(headers, data):
        for h in headers:
            if not h.num_contact_data:
                continue
            a, b = [str(PhysicsSchemaTools.intToSdfPath(n)) for n in (h.actor0, h.actor1)]
            for block, other in ((a, b), (b, a)):
                if block == sim.obj:
                    sim.contacts.add(other)
                if block in paths and other.startswith("/G1/"):
                    touching.add(paths[block])
    sim.on_report = on_report
    meta = sim.reset("grasp", 0, False, 0., 0., 0.)
    setup_duration = time.perf_counter() - start
    tips = {h: "/G1/gripper_"+h+"_center_link" for h in "lr"}
    state = dict(meta["joints"])
    def track():
        return {p: sim.pos(p) for p in meta["links"] + list(tips.values())}
    report = dict(mode="surrogate_bins", decision=plan["decision"], source=plan["recorded_decision"],
                  counterfactual=plan["counterfactual"], open_control=plan["open_control"],
                  ids=plan["ids"], backend=sim.backend, hz=HZ, model=meta["model"],
                  task="Four free surrogate blocks in a custom scene. No benchmark score.",
                  policy="Recorded assignment, fixture IK, bilateral contact guard, simulator scoring.",
                  visual_closed_loop=False, cloud_calls=0, physical_robot_commands=0,
                  cold_start_s=cold, setup_s=setup_duration, plan_sha256=digest(dest/"plan.json"),
                  executor_sha256=digest(__file__),
                  items={}, complete=False, passed=False)
    def save():
        report.update(steps=sim.i, simulation_s=sim.i/HZ, elapsed_s=time.perf_counter()-start)
        temp = dest/"summary.tmp"
        temp.write_text(json.dumps(report, indent=2, allow_nan=False))
        temp.replace(dest/"summary.json")
    try:
        save()
        with (dest/"steps.jsonl").open("x") as stream:
            def execute(job, path):
                side = job["arm"][0]
                out = []
                for phase, cmd in samples(path, state):
                    touching.clear()
                    obs = sim.step(cmd)
                    state.update(cmd)
                    both = all(any(a.startswith("/G1/gripper_"+side+"_"+pad) for a in obs["contacts"])
                               for pad in ("inner", "outer"))
                    row = dict(t=sim.i/HZ, phase=phase, item=job["id"], hand=side, cmd=cmd, both=both,
                               scene={k: _read_pose(sim, p) for p,k in paths.items()},
                               tips={h: sim.pos(p) for h,p in tips.items()},
                               touching_robot=sorted(touching), **obs)
                    if sim.i == 1 or sim.i % (HZ//30) == 0:
                        row["links"] = track()
                    stream.write(json.dumps(row, allow_nan=False, separators=(",", ":"))+"\n")
                    out.append(row)
                stream.flush()
                return out
            settled = execute(plan["jobs"][0], [("initial_settle", 1., {})])
            rest = {k: settled[-1]["scene"][k][2] for k in plan["ids"]}
            initial_home = track()
            for job in plan["jobs"]:
                _select(sim, job)
                k = job["id"]
                path = job["path"]
                split = next(i for i, part in enumerate(path) if part[0] == "transfer")
                rows = execute(job, path[:split])
                # A failed grasp cannot be carried. The only live branch uses
                # contact reports. No measured object poses enter the IK policy.
                recent = rows[-round(.20*HZ):]
                bilateral = sum(r["both"] for r in recent)/len(recent)
                dispatch = bilateral >= .50 or plan["open_control"]
                if dispatch:
                    rows.extend(execute(job, path[split:]))
                else:
                    rows.extend(execute(job, [("failed_open", .40, {job["jaw"]: OPEN}), *path[-2:]]))
                item = dict(arm=job["arm"], requested_bin=job["bin"],
                            verify_bilateral_fraction=bilateral, transfer_dispatched=dispatch,
                            **_probe(rows, rest[k], HZ))
                item.update(landing(plan, job, rows[-round(.40*HZ):]))
                report["items"][k] = item
                print("BIN_RESULT", k, json.dumps(item), flush=True)
                save()
            final = execute(plan["jobs"][-1], [("final_settle", 1., {})])
            final_home = track()
            home_error = max(float(np.linalg.norm(np.subtract(final_home[k], v))) for k,v in initial_home.items())
            targets_home = all(abs(v-state[k]) < 1e-7 for k,v in meta["joints"].items())
            for job in plan["jobs"]:
                item = report["items"][job["id"]]
                item.update(landing(plan, job, final[-HZ//2:]))
                item["transported"] = item["measured_pick"] and item["held_to_bin"] and item["placed"]
            items = list(report["items"].values())
            # Only score the original semantic key after all motion has stopped.
            gold = json.loads((source/"precommit.json").read_text())["expected"]
            semantic = all(sorted(v) == sorted(plan["decision"].split("|")[i])
                           for i,v in enumerate(gold[n] for n in LABELS))
            n_pick = sum(i["measured_pick"] for i in items)
            n_transport = sum(i["transported"] for i in items)
            n_placed = sum(i["placed"] for i in items)
            home = targets_home and home_error <= .015
            physical = n_transport == 4 and home
            negative = n_pick == 0 and n_placed == 0 and home and all(i["max_lift_mm"] < 5 for i in items)
            passed = negative if plan["open_control"] else physical and semantic
            report.update(complete=True, home_max_link_error_m=home_error, home=home,
                          semantic_match=semantic, measured_picks=n_pick, transported=n_transport,
                          placed=n_placed, physical_completed=physical, passed=passed)
            save()
            print("BINS_FINISHED", dest, n_pick, n_transport, n_placed, home, semantic, passed, flush=True)
    finally:
        sim.close(dest)
    return 0 if passed else 1
