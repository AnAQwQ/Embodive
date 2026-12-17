"""Check the simulator/worker handoff without Kit, torch or a GPU."""
import json
import time
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock,patch
import subprocess
import gpu_validation
from PIL import Image

from gpu_launch import observation,publish,read,task_folder,validate
from gpu_validation import detect


class Exchange(unittest.TestCase):
    def setUp(self):
        t=TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.root=Path(t.name).resolve()
        self.tag="validation_test"
        self.case=task_folder(self.root,self.tag,12)
        self.case.mkdir(parents=True)
        self.nonce="f"*32
        publish(self.case/"obs.json",dict(instruction="Pick up the cup by 10 cm."))
        publish(self.case/"camera.json",{})
        Image.new("RGB",(640,480)).save(self.case/"head.png")
        self.request=observation(self.case,self.nonce,12,time.monotonic()+190)
        publish(self.case/"ready.json",self.request)
        self.engine=Mock()
        self.engine.predict.return_value=dict(pred=dict(query="cup.",candidates=[]),seconds=.01,rgb="test")
        self.prediction=self.case/"dino.json"

    def serve(self,alive=True):
        detect(self.engine,self.case,12,self.nonce,"fixed",lambda:alive)

    def test_strict_launcher(self):
        args=["-B",str(self.root/"x5_detect.py"),"12","--data",str(self.case.parent),"--device","cuda"]
        self.assertEqual(validate(args,self.tag,12,self.root),self.case)
        self.assertRegex(self.case.parent.name,r"^x5_[a-zA-Z0-9_]+$")
        for wrong in (args+["--test"],args[:-1]+["cpu"],args[:2]+["13"]+args[3:]):
            with self.assertRaises(ValueError):validate(wrong,self.tag,12,self.root)

    def test_no_overwrite(self):
        self.serve()
        self.assertEqual(read(self.prediction)["binding"],self.request)
        with self.assertRaises(FileExistsError):publish(self.prediction,{})
        self.assertEqual(read(self.prediction)["binding"],self.request)

    def test_expired_request(self):
        self.request["deadline"]=time.monotonic()-1
        (self.case/"ready.json").write_text(json.dumps(self.request))
        with self.assertRaises(TimeoutError):self.serve()
        self.engine.predict.assert_not_called()

    def test_late_response(self):
        with self.assertRaises(TimeoutError):self.serve(False)
        self.assertFalse(self.prediction.exists())

    def test_wrong_nonce(self):
        self.nonce="e"*32
        with self.assertRaises(ValueError):self.serve()
        self.engine.predict.assert_not_called()

    def test_truncated_request(self):
        (self.case/"ready.json").write_text("{")
        with self.assertRaises(json.JSONDecodeError):self.serve()
        self.engine.predict.assert_not_called()

    def test_bad_digest(self):
        (self.case/"head.png").write_bytes(b"changed")
        with self.assertRaises(ValueError):self.serve()
        self.engine.predict.assert_not_called()

    def test_changed_during_processing(self):
        def changed(*args):
            (self.case/"camera.json").write_bytes(b"changed")
            return self.engine.predict.return_value
        self.engine.predict.side_effect=changed
        with self.assertRaises(ValueError):self.serve()
        self.assertFalse(self.prediction.exists())


    def test_supervisor_stalled_gpu(self):
        with patch.object(gpu_validation,"ROOT",self.root), patch("sys.argv",["script",self.tag]), \
             patch.object(gpu_validation.subprocess,"run",side_effect=subprocess.TimeoutExpired("python",2000)):
            with self.assertRaises(SystemExit) as stopped:gpu_validation.supervise()
        self.assertEqual(stopped.exception.code,124)
        rows=read(self.root/"results"/self.tag/"results.json")["rows"]
        self.assertEqual([r["status"] for r in rows],["timeout","not_started","not_started"])
