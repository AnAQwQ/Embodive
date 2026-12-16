"""Point-preserving grasps for elongated high-contrast objects on a flat table."""
from __future__ import annotations
import cv2
import numpy as np


def anchored(rgb, uv, project, table, plane, height, max_open):
    """Require multi-threshold agreement before using the target's short axis."""
    from x5_policy import _point_instance
    measurements=[]
    log=[]
    p=np.asarray(project(*uv, table+plane))
    one_pixel=float(np.linalg.norm(project(uv[0]+1,uv[1],table+plane)-p))
    for level in (.55,.60,.65,.70):
        result=_point_instance(rgb,uv,project,table,None,level=level)
        row=dict(threshold=level,reason="not_found")
        log.append(row)
        if result is None:continue
        (x0,y0,_,_),obj,_,_=result
        y,x=np.nonzero(obj)
        world=np.asarray([project(col+x0,r+y0,table+plane) for col,r in zip(x,y)])
        _,(w,h),angle=cv2.minAreaRect(world.astype(np.float32))
        if min(w,h)<.01 or max(w,h)<1.50*min(w,h):
            row["reason"]="not_elongated"
            continue
        angle=np.deg2rad((angle+(90 if w>h else 0))%180)
        normal=np.array([np.cos(angle),np.sin(angle)])
        tangent=np.array([-normal[1],normal[0]])
        a=(world-p)@normal
        b=(world-p)@tangent
        band=a[np.abs(b)<=.008]
        if len(band)<14:
            row["reason"]="insufficient_span"
            continue
        lo,hi=np.percentile(band,[1,99])
        width=float(hi-lo+one_pixel)
        mid=(lo+hi)/2
        row.update(angle_deg=float(np.rad2deg(angle)),width_m=width,shift_m=float(mid))
        if lo>=0 or hi<=0 or not .012<width<max_open or abs(mid)>.015:
            row["reason"]="width_or_shift"
            continue
        sides=[np.count_nonzero(abs(band-d)<.004) for d in (lo,hi)]
        if min(sides)<3:
            row["reason"]="one_sided"
            continue
        row.update(reason="supported",pad_pixels=[int(t) for t in sides])
        measurements.append((normal*mid,angle,width))
    if len(measurements)<3:return [],log
    mean=np.mean([np.exp(2j*m[1]) for m in measurements])
    if abs(mean)<.975 or np.ptp([m[2] for m in measurements])>.016:return [],log
    angle=(np.angle(mean)/2)%np.pi
    delta=np.median([m[0] for m in measurements],axis=0)
    width=float(np.median([m[2] for m in measurements]))
    if np.linalg.norm(delta)>.015:return [],log
    xy=p+delta
    # Invert the local plane numerically to preserve the actual grasp pixel.
    pixel=np.asarray(uv,float).copy()
    for _ in range(3):
        here=project(*pixel,table+plane)
        jac=np.column_stack([project(*(pixel+b),table+plane)-here for b in np.eye(2)])
        pixel+=np.linalg.solve(jac,xy-here)
    g=dict(x=float(xy[0]),y=float(xy[1]),z=float(table+height),yaw=float(angle),
           width=width,u=float(pixel[0]),v=float(pixel[1]),score=.95,support=len(measurements)/4,
           source="point_short_axis",shift_m=float(np.linalg.norm(delta)))
    return [g],log
