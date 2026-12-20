"""Adversarial authorization tests."""
import unittest
from embodive.temporal import Blocked
from embodive.authorization import *
class A(unittest.TestCase):
 def c(self,**kw):
  d=dict(epoch='KEEP',side='LEFT',color='BLUE',source='q4',generation=3,revision=4,expires=10.)
  d.update(kw);return Candidate(**d)
 def f(self,**kw):
  d=dict(original_slots=(0,),retry_slots=(0,),same_identity=True,cancelled=False,geometry_ok=True,observed_at=8.,frame_age=.03)
  d.update(kw);return LocalFacts(**d)
 def test_one(self):self.assertEqual(authorize([self.c()],self.f(),generation=3,revision=4,now=8.).rank,0)
 def test_revoke(self):
  with self.assertRaises(Blocked):authorize([self.c()],self.f(cancelled=True),generation=3,revision=4,now=8.)
 def test_stale(self):
  with self.assertRaises(Blocked):authorize([self.c(expires=7.)],self.f(),generation=3,revision=4,now=8.)
 def test_exchange(self):
  with self.assertRaises(Blocked):authorize([self.c()],self.f(same_identity=False),generation=3,revision=4,now=8.)
 def test_ambiguity(self):
  with self.assertRaises(Blocked):authorize([self.c(),self.c(source='q8')],self.f(),generation=3,revision=4,now=8.)
 def test_geometry(self):
  with self.assertRaises(Blocked):authorize([self.c()],self.f(geometry_ok=False),generation=3,revision=4,now=8.)
