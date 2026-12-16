"""Exercise the batch lifecycle without starting a simulator."""
import contextlib
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import x5_suite as suite


class Lifecycle(unittest.TestCase):
    def execute(self, drift=False):
        manifest = {"detector":{"model.safetensors":"a"}}
        versions = [manifest]*7
        if drift:
            versions[2]={"detector":{"model.safetensors":"b"}}
        with tempfile.TemporaryDirectory() as td, patch.object(suite,"RESULTS",Path(td)), \
             patch.object(suite,"freeze",side_effect=versions), patch.object(suite,"run",return_value=0) as runner, \
             patch.object(suite,"classify",side_effect=[dict(status="abort",error="RuntimeError")]+[dict(status="success")]*5), \
             patch.object(suite.sys,"argv",["suite","x5_test"]),patch.dict(suite.os.environ,{"ROBODOJO_ROOT":"."}), \
             contextlib.redirect_stdout(io.StringIO()):
            suite.main()
            results=suite.read(Path(td)/"x5_test/results.json")
            self.assertEqual(results["registered"],6)
            self.assertEqual([row["layout"] for row in results["rows"]],list(range(6)))
            return [call.args[0][5] for call in runner.call_args_list],results

    def test_local_failure_keeps_remaining_cases(self):
        launched,results=self.execute()
        self.assertEqual(launched,list("012345"))
        self.assertEqual(results["successes"],5)
        self.assertEqual(results["rows"][0]["status"],"abort")

    def test_input_change_halts(self):
        launched,results=self.execute(True)
        self.assertEqual(launched,["0"])
        self.assertEqual(results["successes"],0)
        self.assertEqual(results["rows"][1]["error"],"freeze_failed")
        self.assertTrue(all(row["status"]=="not_started" for row in results["rows"][2:]))
