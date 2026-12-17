import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image
from x5_eval import transfer,first_box
from x5_anchor import anchored
from x5_policy import head_projector

class Transfer(unittest.TestCase):
    def test_gate(self):
        img=np.random.default_rng(6).integers(40,200,(120,150,3),np.uint8)
        cal={"K":np.eye(3).tolist(),"T_world_cv":np.eye(4).tolist()}
        q=np.zeros(14)
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)
            Image.fromarray(img).save(path/"head.png")
            (path/"camera.json").write_text(json.dumps({"head":cal}))
            (path/"obs.json").write_text(json.dumps({"q":q.tolist(),"instruction":"pick"}))
            def check(image,state=q,camera=cal,target="pick",point=(80,60)):
                return transfer(path,image,target,state,camera,point)["eligible"]
            self.assertTrue(check(img))
            self.assertTrue(check(img+1))
            self.assertFalse(check(np.roll(img,8,axis=1)))
            self.assertFalse(check(img,state=q+.021))
            self.assertFalse(check(img,camera={**cal,"K":(np.eye(3)*2).tolist()}))
            self.assertFalse(check(img,target="other"))
            self.assertFalse(check(img,point=(5,5)))

    def test_detector_decision(self):
        detections={"candidates":[{"box":[12,30,74,60]},{"box":[200,80,285,150]}]}
        self.assertEqual(first_box(detections,640,480),([12.,30.,74.,60.],[43.,45.]))
        detections["candidates"][0]["box"]=[1,1,2,2]
        self.assertEqual(first_box(detections,640,480),(None,None))
        self.assertEqual(first_box({"candidates":[]},640,480),(None,None))

    def test_no_far_fallback(self):
        obs=Path(__file__).resolve().parents[1]/"evidence"/"x5_d7"
        rgb=np.asarray(Image.open(obs/"preview.jpg"))
        k=json.loads((obs/"camera.json").read_text())["head"]["K"]
        uv=np.array([267.,187.])
        hits,_=anchored(rgb,uv,head_projector(k),.765,.03288,.02852,.082)
        self.assertTrue(hits)
        self.assertTrue(all(h["shift_m"]<=.015 and h["support"]>=.75 for h in hits))
        empty,_=anchored(np.zeros_like(rgb),uv,head_projector(k),.765,.03288,.02852,.082)
        self.assertFalse(empty)
