from pathlib import Path
import tempfile
import unittest
import numpy as np
from PIL import Image

from experiments.g1 import g1_offset as offset

class Calibration(unittest.TestCase):
    def setUp(self):
        self.image=np.asarray(Image.open(Path(__file__).resolve().parents[1] / "media/g1_input.jpg").convert("RGB"))

    def test_reference_and_axis(self):
        estimates=offset.correct(self.image,self.image)
        self.assertTrue(all(v==0 for v in estimates.values()))
        for px in (-19,19):
            values=offset.correct(self.image,np.roll(self.image,px,axis=1))
            for value in values.values():
                self.assertAlmostEqual(value,-px/offset.PX_PER_M)

    def test_abstention(self):
        for im in [np.roll(self.image,30,axis=1),np.zeros_like(self.image),self.image[:300]]:
            with self.assertRaises(ValueError):offset.correct(self.image,im)

    def test_builder(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            offset.compose(d,{k:.0123 for k in offset.IDS},{k:.0127 for k in offset.IDS})
            for p in d.glob("g1_bins*.py"):
                src=p.read_text()
                compile(src,str(p),"exec")
                if p.name=="g1_bins.py":
                    self.assertIn(".0127",src)
                    self.assertNotIn(".0123",src)
                else:
                    self.assertNotIn(".0127",src)
                    self.assertIn(".0123",src)
