"""Offline checks. Synthetic rows exercise CSV structure only."""
import contextlib
import copy
import io
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from tools import check_robodojo as gate


PROJECT = Path(__file__).resolve().parents[1]


class ArchiveTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.local = gate.current_archive(PROJECT)

    def test_frozen_x5(self):
        self.assertEqual([r["reset_seed"] for r in self.local["cases"]], list(range(6)))
        self.assertEqual(self.local["conditions"]["cap"], 200)
        self.assertFalse(self.local["conditions"]["advance_during_inference"])
        self.assertIsNone(self.local["conditions"]["native_task_sha256"])
        for digest in [gate.TASK_SHA, *gate.RUA_FILES.values()]:
            self.assertRegex(digest, "^[0-9a-f]{64}$")

    def test_labels_and_nominal_seed_do_not_prove_pairing(self):
        public = dict(conditions=dict(seed=0, cap=1500, advance_during_inference=True),
                      cases=[dict(layout=c["layout"], label=c["label"]) for c in self.local["cases"]])
        report = gate.gate(public, self.local)
        self.assertFalse(report["eligible"])
        self.assertEqual(report["protocol"]["different"], ["cap", "advance_during_inference"])
        for pair in report["layouts"]:
            self.assertEqual(pair["same"], ["label"])
            self.assertIn("reset_seed", pair["unknown"])
            self.assertIn("head_sha256", pair["unknown"])

    def test_no_substitute_or_duplicate_layout(self):
        duplicate = copy.deepcopy(self.local)
        self.assertFalse(gate.gate(duplicate, self.local)["eligible"])
        duplicate["cases"][2]["layout"] = 0
        with self.assertRaisesRegex(ValueError, "unmatched roster"):
            gate.gate(duplicate, self.local)

    def test_cli_status(self):
        args = ["--embodive", str(PROJECT), "--rua", "unavailable"]
        with patch.object(gate, "public_archive", return_value=self.local):
            for flag, status in [([], 3), (["--inspect"], 0)]:
                with contextlib.redirect_stdout(io.StringIO()) as out:
                    self.assertEqual(gate.main(args + flag), status)
                self.assertFalse(json.loads(out.getvalue())["comparison"]["eligible"])
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(gate.main(args + ["--inspect"]), 2)


class SchemaTest(unittest.TestCase):
    def setUp(self):
        self.episodes, self.timings = [], []
        for run in gate.RUNS:
            for i in gate.IDS:
                key = dict(run=run, layout=str(i))
                self.episodes.append(dict(**key, steps="2", hold="1", passed="0",
                                          invites="3", decisions="2", actions="1"))
                for ticket, frame in [("1", ""), ("3", "15")]:
                    self.timings.append(dict(**key, ticket=ticket, decision_ms="10",
                                             frame_to_execution_ms=frame))

    def test_blank_execution_not_zero_latency(self):
        _, counts = gate.check_csv(self.episodes, self.timings)
        self.assertEqual(counts["selected_decisions"], 12)
        self.assertEqual(counts["selected_executions"], 6)
        self.assertEqual(counts["median_executed_frame_ms"], 15)

    def test_invalid_tables(self):
        for episodes, timings in [
            (self.episodes[:-1], self.timings), (self.episodes * 2, self.timings),
            (self.episodes, self.timings[:-1]), (self.episodes, self.timings * 2),
        ]:
            with self.assertRaises(ValueError):
                gate.check_csv(episodes, timings)
        for defect in [dict(frame_to_execution_ms="0"), dict(run="other"),
                       dict(decision_ms="NaN"), dict(frame_to_execution_ms="inf")]:
            with self.assertRaises(ValueError):
                gate.check_csv(self.episodes, [self.timings[0] | defect, *self.timings[1:]])


if __name__ == "__main__":
    unittest.main()
