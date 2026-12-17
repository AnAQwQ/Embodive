import json
import tempfile
import unittest
from pathlib import Path
from experiments.cloud import FirstText


def event(text, op="ready", direction="in"):
    return dict(dir=direction,ts=10.5,event=dict(type="computer.commands",updates=[
        dict(op=op,command=dict(type="computer.text",text=text))]))


class Transport(unittest.TestCase):
    def setUp(self):
        self.kw = dict(sent=(10.0,"h"),expected="h")
        self.session = dict(dir="in",event=dict(type="session.created"))
        self.stream = FirstText()
        self.stream.feed(self.session,**self.kw)

    def test_latch_bad_first_text(self):
        self.assertEqual(self.stream.feed(event("invalid"),**self.kw), ("invalid",10.5))
        self.assertIsNone(self.stream.feed(event("13|2|4"),**self.kw))

    def test_direction_and_updates(self):
        self.assertIsNone(FirstText().feed(event("34|1|2"),**self.kw))
        for packet in (event("echo",direction="out"), event("fragment","pending"),
                       dict(dir="in",event=dict(type="foo",updates=event(1)["event"]["updates"]))):
            self.assertIsNone(self.stream.feed(packet,**self.kw))
        self.assertEqual(self.stream.feed(event("34|1|2"),**self.kw),("34|1|2",10.5))

    def test_timing_and_frame_mismatch(self):
        for sent in (None,(11.0,"h"),(0.0,"bad"),(-18.0,"h")):
            st = FirstText()
            st.feed(self.session,**self.kw)
            self.assertEqual(st.feed(event("14|2|3"),sent=sent,expected="h"),(None,None))
            self.assertTrue(st.sealed)

    def test_partial_line_not_replayed(self):
        with tempfile.TemporaryDirectory() as d:
            f=Path(d)/"stream"
            part=json.dumps(event("13|2|4"))
            f.write_text(part[:9])
            self.assertIsNone(self.stream.poll(f,**self.kw))
            with f.open("a") as w: w.write(part[9:]+"\n")
            self.assertEqual(self.stream.poll(f,**self.kw),("13|2|4",10.5))
            self.assertIsNone(self.stream.poll(f,**self.kw))


if __name__=="__main__":unittest.main()
