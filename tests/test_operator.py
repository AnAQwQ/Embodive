import unittest
from embodive.operator import *
def p(n=1,e="e1"): return ObservationPacket(e,n,float(n),float(n)+.01,f"f{n}","c",valid_until=10)
class T(unittest.TestCase):
 def test_baseline(self):
  b=BaselineSnapshot(p(),("track:a","track:b")); self.assertEqual(len(b.digest),64)
  with self.assertRaises(OperatorBlocked): BaselineSnapshot(p(),("red",))
 def test_ambiguity(self):
  b=BeliefState("e1"); b.observe(p(),(("track:a","track:b"),("track:a","track:b")))
  with self.assertRaises(OperatorBlocked): b.shared_target()
  b.observe(p(2),(("track:a",),("track:a",))); self.assertEqual(b.shared_target(),"track:a")
 def test_stale(self):
  b=BeliefState("e1")
  with self.assertRaises(OperatorBlocked): b.observe(p(e="e2"),(("track:a",),))
  b.observe(p(),(("track:a",),))
  with self.assertRaises(OperatorBlocked): b.observe(p(),(("track:a",),))
 def test_action(self):
  a=ActionChunk("pick",(("target","track:a"),),"e1",1,2); self.assertTrue(a.active(1.9)); self.assertFalse(a.active(2))
  with self.assertRaises(OperatorBlocked): ActionChunk("raw_script",(),"e1",1,2)
 def test_ledger(self):
  l=ExperienceLedger(); e=FailureEvent("e1",1,"execution","contact","e","a","hold"); l.append(e); self.assertEqual(l.events,(e,))
  with self.assertRaises(OperatorBlocked): l.promote()
if __name__=="__main__": unittest.main()