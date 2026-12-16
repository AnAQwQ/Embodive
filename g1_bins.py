"""Offline G1-omnipicker sorting experiment. No network, camera or hardware API.

    python3 -B g1_bins.py NAME [--source results/sort_20261217_014402]
    python3 -B g1_bins.py CHECK --decision '3|24|1' --plan-only
    python3 -B g1_bins.py CHECK --from-plan
    python3 -B g1_bins.py NEGATIVE --open-control

The immutable source order binds four surrogate blocks to the IDs of an
earlier decision. Only the decision determines each destination. The planner
never uses the answer key. Targets are scripted from known fixture geometry.
Isaac Sim executes one continuous scene. The policy is not called again.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent
DEFAULT_SOURCE = "results/sort_20261217_014402"
LABELS = ("car", "watch", "camera")
DECK = .734
SIZE = (.046, .046, .066)
MASS = .065
SOURCES = ((.005, .294), (-.025, .379), (-.025, -.379), (.005, -.294))
BIN_CENTERS = ((.012, 0.), (.025, .162), (.025, -.162))
BIN_HALF = (.085, .074)
PICK_Z = DECK + .041
CARRY_Z = PICK_Z + .121
RELEASE_Z = PICK_Z + .066
OPEN, PINCH = .785, .238
OFFSET = .134


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def mapping(decision):
    if (not isinstance(decision, str) or not re.fullmatch(r"[1-4]{1,2}\|[1-4]{1,2}\|[1-4]{1,2}", decision)
            or sorted(decision.replace("|", "")) != list("1234")):
        raise ValueError("expected a partition of IDs 1..4 into three nonempty bins")
    return {k: i for i, group in enumerate(decision.split("|")) for k in group}


def bind(source, override=None, open_control=False):
    pre, summary = source/"precommit.json", source/"summary.json"
    recorded = json.loads(summary.read_text())
    sha = digest(pre)
    if sha != recorded["precommit_sha256"]:
        raise ValueError("source decision is not bound to this precommit")
    ids = json.loads(pre.read_text())["ids"]
    if type(ids) is not list or sorted(ids) != list("1234"):
        raise ValueError("invalid precommitted order")
    original = recorded["decision"]
    mapping(original)
    decision = original if override is None else override
    targets = mapping(decision)
    jobs = []
    for i, k in enumerate(ids):
        b = targets[k]
        bx, by = BIN_CENTERS[b]
        group = [candidate for candidate in ids if targets[candidate] == b]
        if len(group) > 1:
            by += (.035 if group.index(k) == 0 else -.035)
        jobs.append(dict(id=k, arm="left" if SOURCES[i][1] > 0 else "right",
                         source=list(SOURCES[i]), destination=[bx, by],
                         bin=LABELS[b], slot=i))
    return dict(ids=ids, decision=decision, recorded_decision=original, counterfactual=decision != original,
                open_control=open_control, precommit_sha256=sha, source_summary_sha256=digest(summary),
                jobs=jobs, labels=list(LABELS), deck_z=DECK, size_m=list(SIZE), mass_kg=MASS,
                bin_centers=[list(p) for p in BIN_CENTERS], bin_half_inner=list(BIN_HALF), offset_m=OFFSET)


def plan_one(job, robot, control):
    """Whole-path IK in the existing .probe environment. No scene or object state."""
    import numpy as np
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation

    left = job["arm"] == "left"
    section = slice(0, 7) if left else slice(7, 14)
    names = robot.solver.joint_names[section]
    lo = robot.solver.lower[section] + .018
    hi = robot.solver.upper[section] - .018
    jaw = "idx41_gripper_l_outer_joint1" if left else "idx81_gripper_r_outer_joint1"
    home = np.array([robot.j[n] for n in names])
    start = np.array([*job["source"], PICK_Z])
    top = np.array([*job["source"], CARRY_Z])
    far = np.array([*job["destination"], CARRY_Z])
    release = np.array([*job["destination"], RELEASE_Z])

    def trial(yaw, tilt, seed):
        a, b = np.deg2rad([yaw, tilt])
        x = np.array([-np.cos(a), -np.sin(a), 0.])
        z = np.array([np.sin(a)*np.cos(b), -np.cos(a)*np.cos(b), -np.sin(b)])
        if not left:
            x *= [-1, 1, -1]
            z *= [1, -1, 1]
        rotation = np.column_stack([x, np.cross(z, x), z])
        errors = []

        def solve(p, prev):
            target = p - OFFSET*z
            def residual(q):
                f = robot.root @ robot.solver._fk(job["arm"], q)
                angle = Rotation.from_matrix(rotation.T @ f[:3, :3]).as_rotvec()
                return np.r_[f[:3, 3]-target, .17*angle, .00015*(q-prev)]
            r = least_squares(residual, prev, bounds=(lo, hi), max_nfev=45,
                              ftol=1e-9, gtol=1e-10)
            err = float(np.linalg.norm(r.fun[:6]))
            if not np.isfinite(r.x).all() or err > .00015:
                raise ArithmeticError("infeasible waypoint")
            errors.append(err)
            return r.x

        def route(q0, p0, p1):
            n = math.ceil(np.linalg.norm(p1-p0)/.022)
            out = [q0]
            for p in np.linspace(p0, p1, n+1)[1:]:
                q = solve(p, out[-1])
                if np.max(abs(q-out[-1])) > .30:
                    raise ArithmeticError("joint discontinuity")
                out.append(q)
            return out

        # Solve sparse end points first. Reject incompatible orientations early.
        qtop = solve(top, seed)
        solve(start, qtop)
        qfar = solve(far, qtop)
        solve(release, qfar)
        down = route(qtop, top, start)
        carry = route(qtop, top, far)
        lower = route(carry[-1], far, release)
        path = []
        last = home

        def add(phase, seconds, q, opening=OPEN):
            nonlocal last
            duration = max(seconds, float(np.max(abs(q-last))) * math.pi / (2*1.55))
            cmd = {**dict(zip(names, q.tolist())), jaw: OPEN if control else opening}
            path.append([phase, duration, cmd])
            last = q

        def walk(name, route, dt, gap=OPEN):
            for q in route[1:]:
                add(name, dt, q, gap)

        add("approach", 1.7, qtop)
        walk("descend", down, .19)
        add("settle", .24, down[-1])
        add("preclose", .27, down[-1], .51)
        add("close", .38, down[-1], PINCH)
        add("secure", .30, down[-1], PINCH)
        walk("lift", down[::-1], .24, PINCH)
        add("verify", .41, qtop, PINCH)
        walk("transfer", carry, .18, PINCH)
        walk("lower", lower, .20, PINCH)
        add("over_bin", .22, lower[-1], PINCH)
        add("release", .40, lower[-1], OPEN)
        add("settle_in_bin", .33, lower[-1])
        walk("retreat", lower[::-1], .18)
        walk("clear", carry[::-1], .15)
        add("home", 1.7, home)
        add("home_settle", .36, home)
        return dict(yaw_deg=yaw, tilt_deg=tilt, max_weighted_fk_error=max(errors), path=path,
                    jaw=jaw, approach_axis=z.tolist(), closing_axis=x.tolist())

    # Square cross sections give the same two aligned side faces at 0 and 90 deg.
    candidates = [(0, 78), (0, 73), (0, 82), (0, 68), (0, 85), (0, 65),
                  (90, 78), (90, 65), (90, 54), (0, 83), (90, 43),
                  (0, 53), (180, 78), (-90, 83), (90, 32), (0, 36)]
    for offset in (0, 1):
        seed = home if not offset else np.array(robot.cp._HANDLE_ROUTE[0])
        if offset and not left:
            seed *= [-1, 1, -1, 1, -1, 1, -1]
        seed = np.clip(seed, lo, hi)
        for yaw, tilt in candidates:
            try:
                return trial(yaw, tilt, seed)
            except ArithmeticError:
                continue
    raise ValueError(f"no aligned pick and transfer IK for {job['id']} to {job['bin']}")


def make_plan(directory):
    import batch_cups as robot
    path = directory/"request.json"
    plan = json.loads(path.read_text())
    plan["initial"] = robot.initial
    plan["request_sha256"] = digest(path)
    for job in plan["jobs"]:
        job.update(plan_one(job, robot, plan["open_control"]))
        print("BIN_IK", job["id"], job["arm"], job["bin"], job["yaw_deg"], job["tilt_deg"],
              round(sum(s[1] for s in job["path"]), 2), flush=True)
    (directory/"plan.json").write_text(json.dumps(plan, indent=2, allow_nan=False))


def launch(root, dest, env):
    entry = (root/"run_isaac.py").read_text()
    header, delim, _ = entry.partition("\ndef main():")
    if not delim or header.count("from trial import run") != 1 or "class Isaac:" not in header:
        raise ValueError("review changed Isaac launcher")
    header = header.replace("from trial import run", "from g1_bins_sim import build, run")
    tail = """
status=2
try:
    status=run(Isaac(), Path(os.environ['G1_BINS_DEST']), cold)
except Exception:
    traceback.print_exc()
finally:
    print('STATUS',status,flush=True)
    app.close()
sys.exit(status)
"""
    with tempfile.TemporaryDirectory(dir=dest) as tmp:
        runner = Path(tmp)/"run_bins.py"
        runner.write_text(header + tail)
        launcher = (root/"launch.sh").read_text()
        if launcher.count("run_isaac.py") != 1:
            raise ValueError("review changed launch.sh")
        launcher = launcher.replace("run_isaac.py", '"$G1_BINS_ENTRY"')
        launcher = launcher.replace('PYTHONPATH="$PWD:', 'PYTHONPATH="$G1_BINS_LIB:$PWD:')
        wrapper = Path(tmp)/"launch_bins.sh"
        wrapper.write_text(launcher)
        env.update(G1_BINS_DEST=str(dest), G1_BINS_LIB=str(HERE), G1_BINS_ENTRY=str(runner))
        return subprocess.run(["bash", str(wrapper), "--tag", dest.name, "--replay"], cwd=root, env=env).returncode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tag")
    parser.add_argument("--source", type=Path, default=Path(DEFAULT_SOURCE))
    parser.add_argument("--decision", help="explicit counterfactual, e.g. '3|24|1'")
    parser.add_argument("--open-control", action="store_true")
    parser.add_argument("--root", type=Path, default=HERE.parent/"G1-GenieSim")
    how = parser.add_mutually_exclusive_group()
    how.add_argument("--plan-only", action="store_true")
    how.add_argument("--from-plan", action="store_true")
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.tag):
        parser.error("invalid tag")
    dest = HERE/"results"/args.tag
    root = args.root.resolve()
    source = (HERE/args.source).resolve()
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", PYTHONNOUSERSITE="1",
               OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    env["PYTHONPATH"] = os.pathsep.join(map(str, (HERE, root, root/"genie_sim/source/geniesim_benchmark/src")))
    for k in list(env):
        if k.lower() in ("http_proxy", "https_proxy", "all_proxy", "openai_api_key", "rua_access_token", "rua_account_id"):
            env.pop(k)
    if not args.from_plan:
        request = bind(source, args.decision, args.open_control)
        request.update(source_dir=str(source), planner_sha256=digest(__file__),
                       executor_sha256=digest(HERE/"g1_bins_sim.py"))
        dest.mkdir(exist_ok=False, parents=True)
        (dest/"request.json").write_text(json.dumps(request, indent=2))
        subprocess.run([str(root/".probe/bin/python"), "-B", str(Path(__file__).resolve()),
                        "--internal-ik", str(dest)], cwd=root, env=env, check=True)
    elif args.decision is not None or args.open_control:
        parser.error("--from-plan reuses the recorded decision and control mode")
    plan = json.loads((dest/"plan.json").read_text())
    if plan["request_sha256"] != digest(dest/"request.json"):
        raise ValueError("plan request changed")
    print("BIN_PLAN", dest, digest(dest/"plan.json"), flush=True)
    if args.plan_only:
        return 0
    # Prevent trials with a partially used plan from being overwritten.
    with (dest/"started.json").open("x") as f:
        json.dump(dict(plan_sha256=digest(dest/"plan.json")), f)
    return launch(root, dest, env)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--internal-ik"]:
        make_plan(Path(sys.argv[2]))
    else:
        sys.exit(main())
