import json
from pathlib import Path
import tempfile
import unittest
from experiments.cloud import batch,workspace,trial_list
from experiments.cloud import parse_partition,parse_point


class Batch(unittest.TestCase):
    def setUp(self):
        self.records=[{"name":"x5_d"+str(n)} for n in range(12)]

    def test_stop_on_error(self):
        for fault in (0,1,11,None):
            seen=[]
            def worker(home,work,request,seq):
                self.assertEqual(json.loads(request.read_text()),self.records[seq])
                self.assertFalse(any(Path(p).exists() for p in seen))
                self.assertNotIn(work,seen)
                seen.append(work)
                (Path(work)/"sent.log").write_text("old")
                return seq!=fault
            with tempfile.TemporaryDirectory() as root:
                with workspace(root) as home:
                    self.assertEqual(batch(home,self.records,runner=worker),12 if fault is None else fault)
                    self.assertFalse(list(Path(home).iterdir()))
                self.assertFalse(list(Path(root).iterdir()))
            self.assertEqual(len(seen),12 if fault is None else fault+1)

    def test_deadline_and_exception(self):
        with tempfile.TemporaryDirectory() as root:
            with self.assertRaises(TimeoutError):
                batch(root,self.records,runner=lambda *_:True,clock=iter([0,0,1741]).__next__)
            def interrupted(*args):
                raise ConnectionError()
            with self.assertRaises(ConnectionError):
                batch(root,self.records,runner=interrupted)
            self.assertFalse(list(Path(root).iterdir()))

    def test_allowlist(self):
        for names in ([],["x5_d1"]*2,["x5_d"+str(n) for n in range(13)],["../other"],["x5_d15"]):
            with self.assertRaises(ValueError):trial_list(names)

    def test_permutation(self):
        self.assertEqual(parse_partition("13|2|4"),"24|3|1")
        self.assertEqual(parse_partition("23|1|4"),"34|2|1")
        self.assertEqual(parse_partition("14|2|3"),"21|3|4")
        for bad in ("12|2|3","24|3|1 ","",1,None,"1|23|4"):
            self.assertIsNone(parse_partition(bad))

    def test_coordinates(self):
        self.assertEqual(parse_point("0,999"),[0,999])
        for bad in ("-1,200","999,1000","3.0,22","3,2\n","0;0","0,0,1",None):
            self.assertIsNone(parse_point(bad))
