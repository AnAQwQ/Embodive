"""Hash the official 10-layout G1 path set without launching Isaac."""
from __future__ import annotations
import hashlib, json
from pathlib import Path
from embodive.scene_manifest import make_manifest

ROOT=Path('/home/xy/Skydive/G1-GenieSim')
def main():
    path=ROOT/'batch_paths.json'
    raw=path.read_bytes()
    paths=json.loads(raw)
    asset_hash=hashlib.sha256(raw).hexdigest()
    rows=[]
    for i in range(10):
        key=str(i)
        if key not in paths: raise RuntimeError(f'missing official layout {key}')
        m=make_manifest(f'official-{i:02d}',f'layout-{i}',
                        'dev' if i < 6 else 'holdout',
                        {'layout_index':i,'path_segments':len(paths[key])},
                        seed=i,asset_sha256=asset_hash,
                        camera_calibration_id='official-render-required',
                        target_track='trk_target',truth_sha256='scorer-only')
        rows.append({'manifest_id':m.manifest_id,'layout_id':m.layout_id,
                     'split':m.split,'digest':m.digest(),
                     'path_segments':len(paths[key])})
    out={'source':str(path),'asset_sha256':asset_hash,'rows':rows,
         'unique_digests':len({r['digest'] for r in rows}),
         'pass':len(rows)==10 and len({r['digest'] for r in rows})==10}
    outp=Path('/home/xy/Skydive/Embodive-Lab/g1_v24/next/results/r32_official_manifest_audit.json')
    outp.write_text(json.dumps(out,indent=2))
    print(json.dumps(out,indent=2))
if __name__=='__main__': main()
