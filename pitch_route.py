"""Simulation-only side grasp with continuous wrist pitch along the transfer."""
import math
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from g1_bins import CARRY_Z, OFFSET, OPEN, PICK_Z, PINCH, RELEASE_Z


def side_grasp(job, robot, failures):
    """Re-use the aligned closing axis. Interpolate pitch only above the table."""
    left = job["arm"]=="left"
    section = slice(0,7) if left else slice(7,14)
    names = robot.solver.joint_names[section]
    home = np.array([robot.j[n] for n in names])
    lo, hi = robot.solver.lower[section]+.018, robot.solver.upper[section]-.018
    jaw = "idx41_gripper_l_outer_joint1" if left else "idx81_gripper_r_outer_joint1"
    start = np.array([*job["source"],PICK_Z])
    top = np.array([*job["source"],CARRY_Z])
    far = np.array([*job["destination"],CARRY_Z])
    release = np.array([*job["destination"],RELEASE_Z])
    travel = far-top
    if np.linalg.norm(travel)<.075:
        raise ValueError("short transfer")
    x = np.array([0.,-1.,0.])

    def trial(begin, end):
        errors = []
        def solve(p,prev):
            u = float(np.clip(np.dot(p-top,travel)/np.dot(travel,travel),0,1))
            pitch = np.deg2rad(begin*(1-u)+end*u)
            z = np.array([np.cos(pitch),0.,-np.sin(pitch)])
            rotation = np.column_stack([x,np.cross(z,x),z])
            target = p-OFFSET*z

            def residual(q):
                frame = robot.root @ robot.solver._fk(job["arm"],q)
                angle = Rotation.from_matrix(rotation.T @ frame[:3,:3]).as_rotvec()
                return np.r_[frame[:3,3]-target,.17*angle,.00015*(q-prev)]

            r = least_squares(residual,prev,bounds=(lo,hi),max_nfev=45,ftol=1e-9,gtol=1e-10)
            err = float(np.linalg.norm(r.fun[:6]))
            if not np.isfinite(r.x).all() or not math.isfinite(err) or err>.00015:
                failures.append(dict(reason="ik_residual",target=p.tolist(),weighted_error_m=err,
                                     pitch=[begin,end]))
                raise ArithmeticError
            errors.append(err)
            return r.x

        def route(q,a,b):
            out = [q]
            for point in np.linspace(a,b,math.ceil(np.linalg.norm(a-b)/.016)+1)[1:]:
                q = solve(point,out[-1])
                if np.max(abs(q-out[-1]))>.30:
                    failures.append(dict(reason="joint_jump",target=point.tolist(),pitch=[begin,end]))
                    raise ArithmeticError
                out.append(q)
            return out

        qtop = solve(top, np.clip(home,lo,hi))
        down = route(qtop,top,start)
        carry = route(qtop,top,far)
        lower = route(carry[-1],far,release)
        path = []
        last = home

        def add(phase, seconds, q, gap=OPEN):
            nonlocal last
            dt = max(seconds,float(np.max(abs(q-last)))*math.pi/(2*1.55))
            path.append([phase,dt,{**dict(zip(names,q.tolist())),jaw:gap}])
            last=q

        def walk(phase,qs,dt,gap=OPEN):
            for q in qs[1:]:
                add(phase,dt,q,gap)

        add("approach",1.7,qtop)
        walk("descend",down,.19)
        add("settle",.24,down[-1])
        add("preclose",.27,down[-1],.51)
        add("close",.38,down[-1],PINCH)
        add("secure",.30,down[-1],PINCH)
        walk("lift",down[::-1],.24,PINCH)
        add("verify",.41,qtop,PINCH)
        walk("transfer",carry,.18,PINCH)
        walk("lower",lower,.20,PINCH)
        add("over_bin",.22,lower[-1],PINCH)
        add("release",.40,lower[-1])
        add("settle_in_bin",.33,lower[-1])
        walk("retreat",lower[::-1],.18)
        walk("clear",carry[::-1],.15)
        add("home",1.7,home)
        add("home_settle",.36,home)
        # Follow the fixture's 240 Hz half-cosine interpolation including rounded
        # durations. Inspect the TCP and joint commands, not a full collision test.
        peak_speed=peak_error=0.
        low=float("inf")
        q0=home.copy()
        def tcp(q):
            h = robot.root @ robot.solver._fk(job["arm"],q)
            return h[:3,3]+OFFSET*h[:3,2]
        for phase,duration,targets in path:
            q1=np.array([targets[n] for n in names])
            n=round(240*duration)
            p0,p1=tcp(q0),tcp(q1)
            moving=phase in ("descend","lift","transfer","lower","retreat","clear")
            prev=q0
            for step in range(1,n+1):
                u=.5-.5*math.cos(step*math.pi/n)
                q=q0+(q1-q0)*u
                peak_speed=max(peak_speed,float(np.max(abs(q-prev)))*240)
                prev=q
                if moving:
                    p=tcp(q)
                    peak_error=max(peak_error,float(np.linalg.norm(p-(p0+(p1-p0)*u))))
                    if phase=="transfer":
                        low=min(low,float(p[2]-PICK_Z))
            q0=q1
        if peak_speed>1.58 or peak_error>.002 or low<.118:
            failures.append(dict(reason="interpolated_motion",peak_speed=peak_speed,
                                 tcp_deviation_m=peak_error,min_carry_m=low))
            raise ArithmeticError
        dense=dict(peak_speed=peak_speed,tcp_deviation_m=peak_error,min_carry_m=low)
        return dict(dense=dense,jaw=jaw,path=path,yaw_deg=90,tilt_deg=begin,end_tilt=end,
                    max_weighted_fk_error=max(errors))

    for begin,end in [(78,84),(78,87),(76,84),(75,85)]:
        try:
            return trial(begin,end)
        except ArithmeticError:
            continue
    raise ValueError("no continuous side grasp in the registered candidates")
