"""Two development frames. Compare noun descriptions without changing detector settings."""
import argparse
from pathlib import Path
import json
import hashlib
import time
from PIL import Image

from x5_detect import WEIGHTS, load

ROOT=Path(__file__).resolve().parent
# Human 2D windows fixed on the original images before rerunning the detector.
# Include both the roller and the handle. Do not read physics labels.
CONFIG={
    "x5_d7": ("black power bank.", "power bank.", [241,158,294,219],
        "73e81ca3c513072ff0d6a068a5714a23c722faaa6b36aec60dbe63f1ec295221"),
    "x5_warm8c/x5_d8": ("paint roller with yellow stripes.", "paint roller.", [412,151,493,213],
        "bc0ac30e6eaf44705f6b97618adfcc5fa62ba11a33169c770e7f5d4fba5100d5"),
}


def overlap(a,b):
    x,y,r,d=a
    l,t,u,v=b
    inside=max(0,min(r,u)-max(x,l))*max(0,min(d,v)-max(y,t))
    return inside/((r-x)*(d-y)+(u-l)*(v-t)-inside)


def assess(box,reference):
    x,y,r,d=box
    l,t,u,v=reference
    return dict(center_inside=l<=(x+r)/2<=u and t<=(y+d)/2<=v, iou=overlap(box,reference))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--source",type=Path,default=ROOT/"results")
    ap.add_argument("--output",type=Path,default=ROOT/"results"/"probe01")
    args=ap.parse_args()
    out=args.output
    out.mkdir(exist_ok=False,parents=True)
    protocol=dict(inputs=CONFIG,weights=WEIGHTS,hit="box center inside reference",t=time.time(),
                  detector=hashlib.sha256((ROOT/"x5_detect.py").read_bytes()).hexdigest(),
                  code=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    (out/"protocol.json").write_text(json.dumps(protocol,indent=2))
    detect=load(ROOT.parent/"Embodive-Lab"/"gdino","cpu")
    rows=[]
    for key,(full,short,reference,expected) in CONFIG.items():
        path=args.source/key/"head.png"
        if hashlib.sha256(path.read_bytes()).hexdigest()!=expected:
            raise ValueError("changed image")
        img=Image.open(path).convert("RGB")
        for query in (full,short):
            t=time.monotonic()
            pred=detect(img,query)
            if pred["query"]!=query:raise ValueError("query altered")
            hits=[assess(p["box"],reference) for p in pred["candidates"]]
            rank=next((i for i,b in enumerate(hits,1) if b["center_inside"]),None)
            rows.append(dict(frame=key,pred=pred,measurements=hits,rank=rank,seconds=time.monotonic()-t))
            print(key,query,rank,flush=True)
    (out/"results.json").write_text(json.dumps(rows,indent=2,allow_nan=False))


if __name__=="__main__":main()
