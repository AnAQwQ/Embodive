"""Frozen external-view RGB diagnostic. No task logs or object poses as input."""
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
from PIL import Image

# Swatches sampled on the unannotated initial image. 960 by 540, camera fixed.
SWATCHES = {"teal":(48,173,205), "purple":(146,96,219),
            "yellow":(255,207,37), "orange":(242,109,52)}
BOXES = {"left":(276,161,400,318), "center":(416,166,540,325),
         "right":(559,161,683,318)}
RULES = {
    "a":dict(teal="center",yellow="center",purple="left",orange="right"),
    "b":dict(purple="center",yellow="center",teal="left",orange="right"),
}

def evaluate(img):
    if img.shape != (540,960,3) or img.dtype!=np.uint8:
        raise ValueError("expected a calibrated 960x540 external RGB view")
    objects={}
    pixels=img.astype(np.float32)
    for name,rgb in SWATCHES.items():
        mask=(np.sum((pixels-np.array(rgb,np.float32))**2,axis=2)<28**2).astype(np.uint8)
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
        _,_,stats,centers=cv2.connectedComponentsWithStats(mask)
        candidates=[i for i,(_,_,w,h,a) in enumerate(stats) if i and 300<=a<=2700 and 14<=w<=61 and 14<=h<=61]
        obj=objects[name]=dict(candidates=len(candidates),location=None)
        if len(candidates)!=1:continue
        i=candidates[0]
        x,y,w,h,a=map(int,stats[i])
        obj.update(centroid=centers[i].round(2).tolist(),pixels=a)
        inside=[k for k,(l,t,r,b) in BOXES.items() if x>=l+2 and y>=t+2 and x+w<=r-2 and y+h<=b-2]
        overlap=any(x+w>l-2 and x<r+2 and y+h>t-2 and y<b+2 for l,t,r,b in BOXES.values())
        obj["location"]=inside[0] if len(inside)==1 else None if overlap else "outside"
    labels={k:v["location"] for k,v in objects.items()}
    responses={k:"uncertain" if None in labels.values() else "accept" if labels==rule else "reject"
               for k,rule in RULES.items()}
    return dict(objects=objects,rules=responses)

def check(path):
    img=np.asarray(Image.open(path).convert("RGB"))
    return dict(image_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),**evaluate(img))

if __name__=="__main__":
    import sys
    print(json.dumps({Path(f).name:check(Path(f)) for f in sys.argv[1:]},indent=2))
