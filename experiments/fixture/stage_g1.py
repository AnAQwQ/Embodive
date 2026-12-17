'''Build in memory. No edits to upstream USD.'''
import math,json
from pxr import Usd, UsdGeom, UsdPhysics, Gf
import task_assets as task
CONFIG=json.loads((task.LIB/'app/robot_cfg/G1_omnipicker.json').read_text())
MODEL=task.ASSETS/CONFIG['robot']['robot_usd']
TCP='/G1/gripper_r_center_link'
OPEN=CONFIG['gripper']['finger_names']['right'][0]
LEFT=CONFIG['gripper']['finger_names']['left'][0]
SHOULDER='idx62_arm_r_joint2'
HZ=240

def set_drive(joints,name,value,init=False):
    p=joints[name]
    linear=p.IsA(UsdPhysics.PrismaticJoint)
    v=float(value) if linear else math.degrees(value)
    lo=p.GetAttribute('physics:lowerLimit').Get()
    hi=p.GetAttribute('physics:upperLimit').Get()
    if not math.isfinite(v) or v<lo-1e-4 or v>hi+1e-4:
        raise ValueError((name,value,v,lo,hi))
    axis='linear' if linear else 'angular'
    drive=UsdPhysics.DriveAPI.Get(p,axis)
    if not drive: raise ValueError(('no drive',name))
    drive.CreateTargetPositionAttr().Set(v)
    if init and 'gripper' not in name:
        attr=p.GetAttribute('state:'+axis+':physics:position')
        if attr: attr.Set(v)

def block(s,path,center,size,color,dynamic=False,mass=.045):
    b=UsdGeom.Cube.Define(s,path)
    b.CreateSizeAttr(1.)
    b.AddTranslateOp().Set(Gf.Vec3d(*center))
    b.AddScaleOp().Set(Gf.Vec3f(*size))
    b.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    p=b.GetPrim()
    UsdPhysics.CollisionAPI.Apply(p)
    if dynamic:
        UsdPhysics.RigidBodyAPI.Apply(p)
        UsdPhysics.MassAPI.Apply(p).CreateMassAttr(float(mass))
    return p

def build(s,mode='grasp',index=0,background=True,width=.034,mass=.045,dx=0):
    assert not s.GetPrimAtPath('/G1')
    UsdGeom.SetStageUpAxis(s,UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(s,1.)
    s.SetTimeCodesPerSecond(HZ)
    sc=UsdPhysics.Scene.Define(s,'/physicsScene')
    sc.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1))
    sc.CreateGravityMagnitudeAttr(9.81)
    if mode.startswith('cup'):
        meta=task.load_scene(s,index=index,background=background)
        meta['target']=meta['cup']+'/entity'
        meta['hand']='l'
        if mode in ('cup_batch','cup_batch_control'):
            cmds=trajectory(mode,index)
            meta['hand']='r' if any(OPEN in d for _,_,d in cmds) else 'l' 
        if not background:block(s,'/Floor',(0.,0.,-.025),(6.,6.,.05),(.43,.44,.45))
    else:
        # A separate calibration fixture, free block 12 mm over a support
        # and initially below the unloaded fingers.
        meta=dict(position=[0.,0.,0.],joints={LEFT:0.,OPEN:0.,SHOULDER:0.},
                  target='/Test/Block',hand='r')
        s.DefinePrim('/Test','Xform')
        block(s,'/Test/Support',(.131,-1.024,.787),(.26,.21,.032),(.24,.37,.46))
        block(s,meta['target'],(.131+dx,-1.024,.855),(width,.032,.08),(.95,.31,.05),True,mass)
    obj=s.GetPrimAtPath(meta['target'])
    assert obj.HasAPI(UsdPhysics.RigidBodyAPI) and not UsdPhysics.RigidBodyAPI(obj).GetKinematicEnabledAttr().Get()
    assert not obj.GetAttribute('physxRigidBody:disableGravity').Get()
    ro=s.DefinePrim('/G1','Xform')
    if not ro.GetReferences().AddReference(str(MODEL)):raise RuntimeError('robot reference')
    ro.GetAttribute('xformOp:translate').Set(Gf.Vec3d(*meta['position']))
    prims=list(Usd.PrimRange(ro))
    joints={p.GetName():p for p in prims if p.IsA(UsdPhysics.Joint)}
    meta['model']=dict(rigid_bodies=sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in prims),
            collisions=sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in prims),
            cameras=sum(p.IsA(UsdGeom.Camera) for p in prims),joints=len(joints),
            gravity_off=sum(p.GetAttribute('physxRigidBody:disableGravity').Get() is True for p in prims))
    assert meta['model']['rigid_bodies']==42 and meta['model']['collisions']==40
    assert s.GetPrimAtPath(TCP) and s.GetPrimAtPath('/G1/gripper_l_center_link')
    for name,v in meta['joints'].items(): set_drive(joints,name,v,True)
    return meta,joints

def trajectory(mode,index=0):
    if mode=='cup_refined':
        import refined_path
        return refined_path.plan()
    if mode=='cup_hang':
        import hang_path
        return hang_path.plan()
    if mode in ('cup_batch','cup_batch_control'):
        row=json.loads((task.BASE/'batch_paths.json').read_text())[str(index)]
        if not row: raise ValueError('No IK for this layout')
        if mode=='cup_batch_control':
            return [(k,t,{n:(.785 if n in (LEFT,OPEN) else val) for n,val in q.items()}) for k,t,q in row]
        return row
    if mode in ('cup','cup_control','cup_handle'):
        import cup_path
        if mode=='cup_handle':return cup_path.plan('handle')
        path=cup_path.plan()
        if mode=='cup_control':
            return [(phase,dt,dict(targets,**{LEFT:.785})) for phase,dt,targets in path]
        return path
    if mode=='cup_hold':return [('steady',2.,{})]
    a=-.136
    return [('open',.7,{OPEN:.765}),('approach',1.0,{SHOULDER:a}),
            ('settle',.3,{}),('close',.65,{OPEN:.765 if mode=='control' else .0}),
            ('lift',1.15,{SHOULDER:.04}),('hold',.80,{}),
            ('lower',1.2,{SHOULDER:a+.003}),('place',.2,{}),
            ('release',.65,{OPEN:.765}),('retreat',.9,{SHOULDER:.0}),('rest',.6,{})]

def samples(plan,initial):
    from math import cos,pi
    vals=dict(initial)
    for name,seconds,targets in plan:
        n=round(HZ*seconds)
        assert n>0
        for k in range(1,n+1):
            u=.5-.5*cos(pi*k/n)
            yield name,{key:vals[key]+(v-vals[key])*u for key,v in targets.items()}
        vals.update(targets)

if __name__=='__main__':
    for mode in ('grasp','cup_hold'):
        s=Usd.Stage.CreateInMemory()
        meta,joints=build(s,mode,background=False)
        print(mode,meta)
        print('steps',sum(1 for _ in samples(trajectory(mode),meta['joints'])))

