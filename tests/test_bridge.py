import json
import math
import threading
import time
import unittest
from urllib.request import urlopen, Request
from urllib.error import HTTPError

from embodive.bridge import Session, Invalid
from embodive.motion import Chunk, Controller, Delta, Goal, Interrupt, LinearPolicy, validated
from embodive.server import create_server
from embodive.table import Table


def intent(s, action, **args):
    return dict(run_id=s.run_id, revision=s.revision, action=action, **args)


class BridgeTests(unittest.TestCase):
    def test_plan_then_correct(self):
        s = Session(interval=0)
        s.submit(intent(s, 'plan', groups=[['1','2'],['3'],['4']]), True)
        self.assertEqual(s.phase,'ready')
        self.assertEqual(s.state(False)['placed'],4)
        s.submit(intent(s, 'plan', groups=[['2','3'],['1'],['4']]), True)
        self.assertEqual(s.phase,'complete')
        self.assertEqual(s.table.judge(), (3, True))

    def test_four_places_still_need_home(self):
        s = Session(interval=0)
        for uid,b in zip('1234','LMMR'):
            s.submit(intent(s, 'place', object_id=uid, bin=b), True)
        self.assertEqual(s.table.judge(), (3, False))
        s.submit(intent(s, 'home'), True)
        self.assertEqual(s.phase,'complete')

    def test_invalid_then_stale(self):
        s = Session(interval=0)
        for a, kwargs in [('home',{'joints':[1]}),('plan',{'groups':[['1'],['2'],['2','3']]}),
                          ('place',{'object_id':1,'bin':'R'}),('joint',{})]:
            with self.assertRaises(Invalid):
                s.submit(intent(s, a, **kwargs),True)
        old = intent(s, 'home')
        s.submit(intent(s, 'observe'))
        with self.assertRaises(Invalid):
            s.submit(old,True)
        s.submit(intent(s,'reset'))
        with self.assertRaises(Invalid):
            s.submit(dict(old,action='stop'))

    def test_stop_during_motion(self):
        s = Session(interval=.015)
        stop = intent(s,'stop')
        s.submit(intent(s,'place',object_id='1',bin='R'))
        s.submit(stop)
        n = s.table.sequence
        time.sleep(.06)
        self.assertEqual(s.table.sequence,n)
        self.assertEqual(s.phase,'stopped')
        s.submit(intent(s,'reset'))
        self.assertEqual(s.table.sequence,0)

    def test_block_limits_and_age(self):
        f = Table(0).observe()
        g = Goal('left','对准',(0.,0.,.15),1.,None,None)
        good = LinearPolicy().predict(f,g)
        self.assertEqual(len(validated(f,g,good,f.sequence,f.stamp)),3)
        with self.assertRaises(Interrupt):
            validated(f,g,good,f.sequence,f.stamp+.26)
        with self.assertRaises(Interrupt):
            validated(f,g,good,f.sequence+1,f.stamp)
        for val in [math.nan,.9,math.inf]:
            with self.assertRaises(Interrupt):
                validated(f,g,Chunk(f.sequence,(Delta((val,.0,.0),1.),)),f.sequence,f.stamp)

    def test_one_miss_relocalize(self):
        class Shift(Table):
            shifted = False
            def apply(self, arm, delta):
                if not self.shifted and delta.openness==0.:
                    x,y,z=self.items['1'].xyz
                    self.items['1'].xyz=(x+.045,y,z)
                    self.shifted=True
                super().apply(arm,delta)
        t=Shift(0)
        c=Controller(t)
        list(c.place('1','L'))
        self.assertEqual(c.retries,1)
        self.assertEqual(t.observe().find('1').basket,'L')

    def test_drop_aborts(self):
        class Drop(Table):
            def apply(self, arm, delta):
                super().apply(arm,delta)
                if self.holding and self.hands[arm][2]>.041:
                    self.holding=self.arm=None
        with self.assertRaises(Interrupt):
            list(Controller(Drop(0)).place('1','M'))

    def test_bounce_rejected(self):
        class Bounce(Table):
            def settle(self):
                super().settle()
                self.items['1'].xyz=(0.,-.11,0.)
        with self.assertRaises(Interrupt):
            list(Controller(Bounce(0)).place('1','M'))

    def test_images_and_protocol(self):
        with create_server(port=0,interval=0) as srv:
            u='http://127.0.0.1:'+str(srv.server_port)
            threading.Thread(target=srv.serve_forever,daemon=True).start()
            try:
                with urlopen(u+'/api/state') as r:
                    data=json.load(r)
                self.assertEqual(set(data['views']),{'head','left','right'})
                self.assertNotIn('kind',data['objects'][0])
                self.assertTrue(all(v.startswith('data:image/png;base64,iVBOR') for v in data['views'].values()))
                packet=json.dumps(intent(srv.session,'plan',groups=[['1'],['2','3'],['4']])).encode()
                for origin,token,status in [(u,'',403),('https://example.invalid',data['token'],403),
                                            (u,data['token'],200),(u,data['token'],409)]:
                    req=Request(u+'/api/command',data=packet,headers={'Content-Type':'application/json',
                                                   'Origin':origin,'X-Session':token})
                    try:
                        with urlopen(req) as response:
                            self.assertEqual(response.status,status)
                    except HTTPError as e:
                        self.assertEqual(e.code,status)
                        e.close()
            finally:
                srv.shutdown()
        self.assertEqual(srv.session.phase,'complete')


if __name__=='__main__':
    unittest.main()
