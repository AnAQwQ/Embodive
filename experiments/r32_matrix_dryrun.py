"""Dry-run the R32 episode-level matrix without Isaac or a provider.

The purpose is to exercise reporting and paired accounting. The success rule is
an explicit toy geometric gate, so this file must never be cited as robot
performance.
"""
from __future__ import annotations
import json
from pathlib import Path

def main():
    rows=[]
    for i in range(10):
        split='dev' if i < 6 else 'holdout'
        dy=.008 if i%2==0 else -.008
        stale=(i%4==0)
        fixed=abs(dy) <= .004
        local=(not stale) and abs(dy) <= .04
        rows.append({'episode':f'R32-{i:02d}','split':split,'dy_m':dy,'stale_fault':stale,
                     'fixed_direct':fixed,'local_observer_replan':local,
                     'cloud_semantic_local_replan':local,'cloud_old_replay':fixed,
                     'candidate_hold':stale})
    arms=['fixed_direct','local_observer_replan','cloud_semantic_local_replan','cloud_old_replay']
    summary={a:{'success':sum(r[a] for r in rows),'episodes':len(rows)} for a in arms}
    summary['harm_to_fixed']=sum(r['fixed_direct'] and not r['cloud_semantic_local_replan'] for r in rows)
    summary['paired_rescue']=sum((not r['fixed_direct']) and r['cloud_semantic_local_replan'] for r in rows)
    summary['stale_faults']=sum(r['stale_fault'] for r in rows)
    out={'protocol':'R32-matrix-dryrun','warning':'toy geometric dry-run, not Isaac evidence',
         'rows':rows,'summary':summary,'pass':summary['harm_to_fixed']==0}
    p=Path('/home/xy/Skydive/Embodive-Lab/g1_v24/next/results/r32_matrix_dryrun.json')
    p.write_text(json.dumps(out,indent=2)); print(json.dumps(out,indent=2))
if __name__=='__main__': main()
