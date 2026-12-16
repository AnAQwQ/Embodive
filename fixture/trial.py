'''Evaluate from object trajectory and simultaneous contacts. Never move the object.'''
import math,json,time,statistics as stats
from pathlib import Path
import numpy as np
from stage_g1 import HZ,OPEN,LEFT,SHOULDER,samples,trajectory

def summarize(rows,meta,mode):
    mat=np.array([x['obj']+x['tip']+[x['gap']] for x in rows])
    assert np.isfinite(mat).all() and np.max(abs(mat)) < 50
    phases={}
    keys=list(dict.fromkeys(x['phase'] for x in rows))
    for phase in keys:
        g=[x for x in rows if x['phase']==phase]
        z=[r['obj'][2] for r in g]
        last=g[-1]
        phases[phase]={'obj_end':last['obj'],'tcp_end':last['tip'],'gap_end':last['gap'],
                       'min_z':min(z),'max_z':max(z),'bilateral_steps':sum(x['both'] for x in g),
                       'contact_steps':sum(bool(x['contacts']) for x in g)}
    base=stats.median(x['obj'][2] for x in rows[round(.4*HZ):round(.6*HZ)])
    n=sum(x['both'] for x in rows)
    info=dict(steps=len(rows),simulation_s=len(rows)/HZ,rest_z=base,
              max_lift_mm=(max(x['obj'][2] for x in rows[round(.6*HZ):])-base)*1000,
              bilateral_steps=n,peak_finger_distance_mm=max(x['gap'] for x in rows)*1000,
              phases=phases,final_obj=rows[-1]['obj'],task_score=None,
              reported_contacts=sorted({a for row in rows for a in row['contacts']}))
    if mode in ('grasp','control'):
        hold=[r for r in rows if r['phase']=='hold']
        hold_min=(min(x['obj'][2] for x in hold)-base)*1000
        ratio=sum(x['both'] for x in hold)/len(hold)
        drop=(.855-base)*1000
        support=any('/Test/Support' in a for r in rows[-60:] for a in r['contacts'])
        lift=hold_min>=100 and ratio>=.80
        landing=abs(rows[-1]['obj'][2]-base)<.01 and support
        negative=info['max_lift_mm']<5 and n==0
        checks={'gravity_drop':8<drop<15,'grip_lift' if mode=='grasp' else 'no_grip_no_lift':lift if mode=='grasp' else negative,'resting_on_support':landing}
        info.update(drop_mm=drop,minimum_held_lift_mm=hold_min,bilateral_fraction_held=ratio,checks=checks,
                    passed=all(checks.values()))
    elif mode=='cup_hold':
        dz=np.ptp([r['obj'][2] for r in rows[-120:]])
        info.update(hold_z_range_mm=1000*float(dz),passed=bool(.74<base<.82 and dz<.003 and
            any(meta['table'] in a for r in rows for a in r['contacts'])))
    else:
        # A proxy for a pick, independent of the official hang evaluator.
        streak=best=0
        for x in rows:
            streak=streak+1 if x['both'] and x['obj'][2]>base+.05 else 0
            best=max(best,streak)
        info.update(longest_bilateral_lift_s=best/HZ,measured_pick=best>=.3*HZ,passed=None)
    if mode in ('cup_hang','cup_refined'):
        # An additional independent physical check, not the official scorer.
        final=rows[-HZ:]
        z=[x['obj'][2] for x in final]
        rack_frac=sum(any(meta['rack'] in a for a in x['contacts']) for x in final)/HZ
        clear=all(not any('/G1/' in a for a in x['contacts']) for x in final)
        supported=min(z)>.82 and max(z)-min(z)<.01 and clear and rack_frac>.8
        info.update(rack_fraction=rack_frac,hand_clear=clear,final_z_spread_mm=(max(z)-min(z))*1e3,
                    measured_hang=bool(supported and info['measured_pick']))
    return info

def run(sim,mode,dest,*,index=0,background=False,width=.034,mass=.045,dx=0.):
    start=time.monotonic()
    meta=sim.reset(mode,index,background,width,mass,dx)
    ready=time.monotonic()
    path=trajectory(mode,index)
    log=[]
    print('RUN',mode,index,meta['model'],flush=True)
    step_time=0
    for phase,cmd in samples(path,meta['joints']):
        t=time.monotonic()
        data=sim.step(cmd)
        step_time+=time.monotonic()-t
        h=meta['hand']
        both=all(any('/G1/gripper_'+h+'_'+which in a for a in data['contacts'])
                 for which in ('inner','outer'))
        log.append(dict(phase=phase,t=(len(log)+1)/HZ,cmd=cmd,both=both,**data))
        if len(log)%240==0:
            print('STEP',len(log),phase,np.round(data['obj'],4),np.round(data['tip'],4),round(data['gap'],4),data['contacts'][:3],flush=True)
    result=summarize(log,meta,mode)
    result.update(mode=mode,index=index,background=background,backend=sim.backend,policy='scripted',
                  official_skydive=False,physical_robot_commands=0,scene_setup_s=ready-start,
                  step_wall_s=step_time,elapsed_s=time.monotonic()-start,dt=1/HZ,meta=meta,
                  width=width if 'cup' not in mode else None,mass=mass if 'cup' not in mode else None,
                  dx=dx if 'cup' not in mode else None,plan=path)
    dest.mkdir(parents=True,exist_ok=True)
    (dest/'steps.jsonl').write_text(''.join(json.dumps(row,allow_nan=False)+'\n' for row in log))
    (dest/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    print('RESULT',mode,{k:v for k,v in result.items() if k in ('passed','max_lift_mm','minimum_held_lift_mm','bilateral_steps','measured_pick','checks','elapsed_s')},flush=True)
    sim.close(dest)
    return result

