'''Compute simulation-only open-loop pickup motions using official G1 cup scene meshes.'''
import json
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from pxr import Usd,UsdGeom,UsdPhysics
from geniesim_benchmark.utils.usd_ik import UsdIKFKSolver
import task_assets as a
import cup_path as cp

initial=a.initial_state()
j=initial['joints']
solver=UsdIKFKSolver("G1_omnipicker",a.ASSETS/'robot/G1_omnipicker/robot.usda')
base=np.eye(4)
base[:3,:3]=Rotation.from_quat(np.roll(initial['quaternion'],-1)).as_matrix()
base[:3,3]=initial['position']
root=base@solver.base_transform(j)

def geometry(index):
    s=Usd.Stage.CreateInMemory()
    cfg=a.load_scene(s,index,background=False)
    cup=s.GetPrimAtPath(cfg['cup'])
    mesh,=(p for p in Usd.PrimRange(cup) if p.HasAPI(UsdPhysics.CollisionAPI))
    tf=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(mesh)).T
    v=np.array(mesh.GetAttribute("points").Get())@tf[:3,:3].T+tf[:3,3]
    ring=v[v[:,2]>v[:,2].max()-.001,:2]
    center=(ring.max(axis=0)+ring.min(axis=0))/2
    return center,v,ring,cfg

def make(index):
    center,v,ring,cfg=geometry(index)
    if index==0:
        return cp.plan('body')
    left=bool(center[1]>0)
    side='left' if left else 'right'
    sl=slice(0,7) if left else slice(7,14)
    names=solver.joint_names[sl]
    jaw=cp._JAW if left else 'idx81_gripper_r_outer_joint1'
    home=np.array([j[n] for n in names])
    lo=solver.lower[sl]+.018
    hi=solver.upper[sl]-.018
    height=(v[:,2].min()+v[:,2].max())/2+.005
    radius=np.ptp(ring,axis=0).mean()/2
    preload=float(np.clip(cp._PRELOAD+10*(radius-.03628),.29,.44))
    def trial(yaw,tilt,offset):
        az,t=np.deg2rad([yaw,tilt])
        x=np.array([-np.cos(az),-np.sin(az),0.])
        z=np.array([np.sin(az)*np.cos(t),-np.cos(az)*np.cos(t),-np.sin(t)])
        if not left:
            x*=[-1,1,-1]
            z*=[1,-1,1]
        rot=np.column_stack([x,np.cross(z,x),z])
        prev=home
        route=[]
        for level in cp._LEVELS:
            target=np.r_[center,height+level]-offset*z
            def residual(q):
                f=root@solver._fk(side,q)
                angle=Rotation.from_matrix(rot.T@f[:3,:3]).as_rotvec()
                return np.r_[f[:3,3]-target,.17*angle,.00012*(q-prev)]
            r=least_squares(residual,prev,bounds=(lo,hi),max_nfev=45,ftol=1e-9,gtol=1e-10)
            if not np.isfinite(r.x).all() or np.linalg.norm(r.fun[:6])>5e-5:
                return None
            if route and np.max(abs(prev-r.x))>.27:
                return None
            prev=r.x
            route.append(prev.tolist())
        return route
    for yaw,tilt,offset in [(42,7,.135),(50,7,.135),(56,7,.135),(62,7,.135),(68,9,.135),(72,13,.135),(76,15,.14),(80,20,.14)]:
        route=trial(yaw,tilt,offset)
        if route is None:
            continue
        mapped={tuple(x):q for x,q in zip(cp._ROUTE,route)}
        path=[]
        prev=home
        for phase,dt,tgt in cp.plan('body'):
            cmd={jaw:{cp._PRELOAD:preload,.51:max(.51,preload+.12),cp._OPEN:cp._OPEN}[tgt[cp._JAW]]}
            if phase!='open':
                q=np.asarray(mapped[tuple(tgt[n] for n in cp._ARM)])
                assert np.all(lo<=q) and np.all(q<=hi)
                dt=max(dt,float(np.max(abs(q-prev))*np.pi/(2*1.3)))
                cmd.update(zip(names,q.tolist()))
                prev=q
            assert 0<=cmd[jaw]<=np.pi/4
            path.append((phase,dt,cmd))
        print('SOLVED',index,side,yaw,tilt,round(height,4),round(preload,4),flush=True)
        return path
    raise ValueError(side+' no converged bounded continuous approach in candidate set')

if __name__=='__main__':
    paths={}
    for i in range(10):
        try:
            paths[str(i)]=make(i)
        except Exception as e:
            paths[str(i)]=None
            print('UNSOLVED',i,type(e).__name__,str(e),flush=True)
    (a.BASE/'batch_paths.json').write_text(json.dumps(paths,allow_nan=False))
    print('TOTAL',sum(bool(p) for p in paths.values()))

