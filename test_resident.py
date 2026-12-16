"""Tests without torch or simulator dependencies."""
from unittest import TestCase
from unittest.mock import Mock
from PIL import Image
from resident import Resident, compare_candidates


class ResidentTest(TestCase):
    def stub(self):
        r=Resident.__new__(Resident)
        r.last=-1
        r.sync=Mock()
        r.detect=Mock(return_value={"candidates":[]})
        return r

    def test_frame_identity_and_monotone_sequence(self):
        r=self.stub()
        a=Image.new("RGB",(20,20))
        b=Image.new("RGB",(20,20),"red")
        one=r.predict(3,a,"item")
        two=r.predict(4,b,"item")
        self.assertNotEqual(one["rgb"],two["rgb"])
        for seq in (4,2,True):
            with self.assertRaises(ValueError):r.predict(seq,b,"item")
        with self.assertRaises(ValueError):r.predict(5,b," ")
        self.assertEqual(r.sync.call_count,4)
        self.assertEqual(r.detect.call_count,2)

    def test_failure_consumes_sequence(self):
        r=self.stub()
        r.detect.side_effect=RuntimeError()
        a=Image.new("RGB",(20,20))
        with self.assertRaises(RuntimeError):r.predict(0,a,"item")
        with self.assertRaises(ValueError):r.predict(0,a,"item")

    def test_empty_predictions_and_displacement(self):
        empty={"candidates":[]}
        a={"candidates":[{"box":[0,0,10,10]}]}
        b={"candidates":[{"box":[1,0,11,10]}]}
        for x,y,label in ((empty,empty,"both_empty"),(a,empty,"lost"),(empty,a,"gained")):
            self.assertEqual(compare_candidates(x,y),dict(presence=label))
        metrics=compare_candidates(a,b)
        self.assertEqual(metrics["delta_px"],1)
        self.assertAlmostEqual(metrics["iou"],9/11)
