'''Write a measured USD replay after physics has detached. No state write-back.'''
from pxr import Usd, UsdPhysics, UsdGeom, Gf
from stage_g1 import HZ
from pathlib import Path

class Replay:
    def __init__(self,stage):
        self.stage=stage
        self.tracks={}
        cache=UsdGeom.XformCache()
        for prim in stage.Traverse():
            path=str(prim.GetPath())
            if not path.startswith(('/G1/','/Workspace/Objects/','/Test/')):continue
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):continue
            parent=cache.GetParentToWorldTransform(prim)
            self.tracks[path]=(parent.GetInverse(),[])
        self.n=0
    def capture(self,iface):
        for path,(_,track) in self.tracks.items():
            val=iface.get_rigidbody_transformation(path)
            if not val.get('ret_val'):raise RuntimeError('missing replay body '+path)
            x,y,z,w=map(float,val['rotation'])
            mat=Gf.Matrix4d().SetRotate(Gf.Quatd(w,x,y,z).GetNormalized())
            mat.SetTranslateOnly(Gf.Vec3d(*map(float,val['position'])))
            track.append(mat)
        self.n+=1
    def save(self,path):
        if not self.n:return
        stage=self.stage
        stage.SetTimeCodesPerSecond(30.)
        stage.SetFramesPerSecond(30.)
        stage.SetStartTimeCode(0.)
        stage.SetEndTimeCode(self.n-1.)
        for key,(parent_inv,track) in self.tracks.items():
            prim=stage.GetPrimAtPath(key)
            xf=UsdGeom.Xformable(prim)
            xf.ClearXformOpOrder()
            op=xf.AddTransformOp(opSuffix='measured')
            for i,mat in enumerate(track):op.Set(mat*parent_inv,i)
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
        stage.GetRootLayer().Export(str(Path(path).absolute()))

