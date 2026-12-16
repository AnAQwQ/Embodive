'''Run only virtual physics. No hardware client, GDK, ROS, LLM, or credentials.'''
import argparse,time,sys,os,traceback,json
from pathlib import Path
t0=time.monotonic()
parser=argparse.ArgumentParser()
parser.add_argument('--modes',nargs='+',choices=['grasp','control','cup_hold','cup','cup_control','cup_handle','cup_batch','cup_batch_control','cup_hang','cup_refined'],default=['grasp','control','cup_hold'])
parser.add_argument('--tag',required=True)
parser.add_argument('--index',type=int,default=0)
parser.add_argument('--background',action='store_true')
parser.add_argument('--all-layouts',action='store_true')
parser.add_argument('--gpu',action='store_true')
parser.add_argument('--sweep',action='store_true')
parser.add_argument('--replay',action='store_true')
args=parser.parse_args()
if not args.tag.replace('-','').replace('_','').isalnum(): raise ValueError('invalid tag')
if args.index!=0 and set(args.modes).intersection(('cup','cup_control','cup_handle','cup_hang','cup_refined')):raise ValueError('designed for layout zero only')
sys.argv=sys.argv[:1]
import isaacsim
from isaacsim.simulation_app import AppFramework
# NVIDIA's minimal Kit launcher: use the PhysX plugins delivered in Isaac Sim.
sdk=Path(os.environ['CARB_APP_PATH']).parent
app=AppFramework('g1physics',[
    '--ext-folder',str(sdk/'extscache'),'--ext-folder',str(sdk/'exts'),
    '--enable','omni.physx','--no-window','--/app/extensions/registryEnabled=false',
    '--/app/enableTelemetry=false','--/app/settings/persistent=false',
    '--/plugins/carb.tasking.plugin/threadCount=8','--/app/fastShutdown=true'])
app.update()
cold=time.monotonic()-t0
print('APP_READY',cold,flush=True)
import omni.physx
from pxr import Usd,UsdUtils,PhysxSchema,PhysicsSchemaTools
import numpy as np
from stage_g1 import HZ,build,set_drive
from trial import run
class Isaac:
    backend='Isaac Sim 6.2 PhysX TGS '+('GPU' if args.gpu else 'CPU')+' requested'
    def reset(self,mode,index,background,width,mass,dx):
        self.iface=omni.physx.get_physx_interface()
        self.sim=omni.physx.get_physx_simulation_interface()
        self.cache=UsdUtils.StageCache.Get()
        self.stage=Usd.Stage.CreateInMemory()
        stage=self.stage
        self.meta,self.joints=build(stage,mode,index,background,width,mass,dx)
        sc=PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath('/physicsScene'))
        sc.CreateTimeStepsPerSecondAttr(HZ)
        sc.CreateEnableGPUDynamicsAttr(args.gpu)
        sc.CreateBroadphaseTypeAttr('GPU' if args.gpu else 'MBP')
        sc.CreateSolverTypeAttr('TGS')
        sc.CreateEnableStabilizationAttr(True)
        target=self.meta['target']
        p=stage.GetPrimAtPath(target)
        PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.)
        rb=PhysxSchema.PhysxRigidBodyAPI.Apply(p)
        rb.CreateSleepThresholdAttr(0.)
        self.obj=target
        base='/G1/gripper_'+self.meta['hand']+'_'
        self.tcp=base+'center_link'
        self.fingers=[base+x+'_link4' for x in ('inner','outer')]
        self.stage_id=self.cache.Insert(stage)
        self.contacts=set()
        self.callback=self.sim.subscribe_contact_report_events(self.on_report)
        if not self.sim.attach_stage(self.stage_id.ToLongInt()):raise RuntimeError('stage attach failed')
        self.i=0
        if args.replay:
            from measured_replay import Replay
            self.replay=Replay(stage)
        return self.meta
    def on_report(self,headers,data):
        for hdr in headers:
            if not hdr.num_contact_data:continue
            paths=[str(PhysicsSchemaTools.intToSdfPath(n)) for n in (hdr.actor0,hdr.actor1)]
            if self.obj in paths:
                self.contacts.update(a for a in paths if a!=self.obj)
    def pos(self,path):
        val=self.iface.get_rigidbody_transformation(path)
        if not val.get('ret_val'):raise ValueError(('missing PhysX rigid body',path))
        return [float(x) for x in val['position']]
    def step(self,cmd):
        for name,v in cmd.items():set_drive(self.joints,name,v)
        self.contacts.clear()
        self.sim.simulate(1/HZ,self.i/HZ)
        self.sim.fetch_results()
        if args.replay and self.i%(HZ//30)==0:self.replay.capture(self.iface)
        self.i+=1
        f=[self.pos(p) for p in self.fingers]
        out={'obj':self.pos(self.obj),'tip':self.pos(self.tcp),
            'gap':float(np.linalg.norm(np.subtract(*f))),'contacts':sorted(self.contacts)}
        if 'rack' in self.meta:
            out.update(rack=self.pos(self.meta['rack']+'/entity'),base=self.pos('/G1/base_link'),
                       obj_xyzw=[float(x) for x in self.iface.get_rigidbody_transformation(self.obj)['rotation']],
                       pad_centers=f)
        return out
    def close(self,dest):
        self.callback=None
        self.sim.detach_stage()
        if args.replay:self.replay.save(dest/"measured.usdc")
        self.cache.Erase(self.stage_id)

def main():
    d=Path('results')/args.tag
    d.mkdir(parents=True,exist_ok=False)
    jobs=[(name,{},name) for name in args.modes]
    if args.all_layouts:
        assert args.modes in (['cup_hold'],['cup_batch'],['cup_batch_control'])
        plans=json.loads(Path('batch_paths.json').read_text()) if args.modes!=['cup_hold'] else None
        jobs=[(args.modes[0],{},'layout%d'%idx) for idx in range(10) if plans is None or plans.get(str(idx))]
        if plans is not None:
            (d/'planned.json').write_text(json.dumps({k:bool(v) for k,v in plans.items()}))
    if args.sweep:
        jobs+=[('grasp',dict(width=w,mass=m,dx=dx),'variant%d'%i) for i,(w,m,dx) in
            enumerate([(.025,.03,.0),(.044,.075,.002),(.034,.045,-.003),(.034,.045,0.)])]
    report={'args':vars(args),'cold_start_s':cold,'results':{},'skydive_sessions':0,'real_robot_commands':0}
    for mode,kw,name in jobs:
        summary=run(Isaac(),mode,d/name,index=int(name[6:]) if name.startswith("layout") else args.index,background=args.background,**kw)
        report['results'][name]=summary
        (d/'run.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    print('FINISHED',d,flush=True)
    def passed(x):
        if x['passed'] is not None:return x['passed']
        if 'measured_hang' in x:return x['measured_hang']
        if x['mode'] in ('cup_control','cup_batch_control'):return not x['measured_pick']
        return x['measured_pick']
    return int(not jobs or not all(passed(x) for x in report['results'].values()) or (args.all_layouts and len(jobs)!=10))
status=2
try:
    status=main()
except Exception:
    traceback.print_exc()
finally:
    print('STATUS',status,flush=True)
    app.close()
sys.exit(status)

