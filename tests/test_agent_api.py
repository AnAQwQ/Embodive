import unittest
from concurrent.futures import ThreadPoolExecutor
from PIL import Image

from embodive.agent_api import AgentPort, Rejected, describe, replay


class Contract(unittest.TestCase):
    def setUp(self):
        self.clock=0.
        self.port=AgentPort(lambda:self.clock)
        self.frame=Image.new("RGB",(960,540))
        self.req,self.rgb=self.port.begin("g1","first",self.frame)

    def answer(self,req,raw,frame=None):
        return self.port.submit(req.request_id,raw,sent_sha256=req.rgb_sha256,
                                current_view=frame if frame is not None else self.frame)

    def test_archive(self):
        self.assertEqual(replay(),dict(g1_color_a="24|3|1",g1_color_b="34|2|1",x5_d7=[267,187]))

    def test_no_answer_key(self):
        manifest=str(describe()).lower()
        self.assertFalse(any(s in manifest for s in ("expected","colors","answer_key","view_order")))
        self.assertEqual(self.req.payload(self.rgb),("first",self.rgb))
        with self.assertRaisesRegex(Rejected,"view_changed"):self.req.payload(b"")

    def test_same_image_different_instruction(self):
        with self.assertRaisesRegex(Rejected,"busy"):self.port.begin("g1","second",self.frame)
        self.port.reset()
        second,_=self.port.begin("g1","second",self.frame)
        self.assertEqual(self.req.rgb_sha256,second.rgb_sha256)
        self.assertNotEqual(self.req.request_id,second.request_id)
        with self.assertRaisesRegex(Rejected,"stale_request"):self.answer(self.req,"13|2|4")
        goal=self.answer(second,"23|1|4")
        self.assertEqual(dict(goal.destinations),{"1":2,"2":1,"3":0,"4":0})

    def test_late_and_invalid(self):
        self.clock=25.001
        with self.assertRaisesRegex(Rejected,"expired"):self.answer(self.req,"13|2|4")
        for text in ["11|3|4","13|2|4\n",None,True,{"run":"pick"}]:
            req,_=self.port.begin("g1","another task",self.frame)
            with self.assertRaisesRegex(Rejected,"invalid_first_answer"):self.answer(req,text)
            with self.assertRaisesRegex(Rejected,"stale_request"):self.answer(req,"13|2|4")

    def test_foreign_frame(self):
        self.frame.putpixel((1,2),(1,2,3))
        with self.assertRaisesRegex(Rejected,"view_changed"):self.answer(self.req,"13|2|4")
        with self.assertRaisesRegex(Rejected,"stale_request"):self.answer(self.req,"13|2|4")
        with self.assertRaisesRegex(Rejected,"invalid_observation"):self.port.begin("point","x",self.frame)

    def test_wrong_sent_digest(self):
        with self.assertRaisesRegex(Rejected,"view_changed"):
            self.port.submit(self.req.request_id,"13|2|4",sent_sha256="0"*64,current_view=self.frame)
        with self.assertRaisesRegex(Rejected,"stale_request"):self.answer(self.req,"13|2|4")

    def test_exact_deadline_after_reset(self):
        self.clock=30.
        self.port.reset()
        req,_=self.port.begin("g1","after timeout",self.frame)
        self.clock=55.
        self.assertEqual(self.answer(req,"13|2|4").decision,"24|3|1")

    def test_corners(self):
        frame=Image.new("RGB",(640,480))
        self.port.reset()
        for raw,point in [("0,0",(0,0)),("999,999",(639,479)),("0,999",(0,479))]:
            req,_=self.port.begin("point","where",frame)
            self.assertEqual(self.answer(req,raw,frame).point,point)

    def test_concurrent_first_answer(self):
        def attempt(raw):
            try:return self.answer(self.req,raw).decision
            except Rejected as exc:return str(exc)
        with ThreadPoolExecutor(max_workers=2) as pool:
            outcomes=list(pool.map(attempt,["13|2|4","23|1|4"]))
        self.assertEqual(outcomes.count("stale_request"),1)
        self.assertEqual(len(set(outcomes)&{"24|3|1","34|2|1"}),1)
