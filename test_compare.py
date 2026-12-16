"""Run with python -B Embodive/test_compare.py. All JSONL logs are in memory."""

import contextlib
import io
import json
from pathlib import Path
import unittest
from unittest.mock import patch

if __package__:
    from .compare import compare, load, main
else:
    from compare import compare, load, main


def trial(layout="A", seed=1, **changes):
    row = dict(protocol_id="sort-v1", method="reference", layout_id=layout,
               seed=seed, success=True, wall_s=10, first_action_s=1.5,
               status="ok", timeout_s=30)
    row.update(changes)
    return row


def proposal(rows):
    return [dict(r, method="candidate", wall_s=5) for r in rows]


def log(rows):
    return "".join(json.dumps(r) + "\n" for r in rows)


class PairedComparisonTests(unittest.TestCase):
    def setUp(self):
        self.logs = {}
        def open_log(path, **kwargs):
            return io.StringIO(self.logs[str(path)])
        files = patch.object(Path, "open", autospec=True, side_effect=open_log)
        files.start()
        self.addCleanup(files.stop)

    def run_pair(self, a, b, reps=1000, seed=16):
        self.logs.update(a=log(a), b=log(b))
        return compare("a", "b", reps=reps, seed=seed)

    def test_strict_schema(self):
        row = trial()
        for key in row:
            with self.subTest(missing=key), self.assertRaises(ValueError):
                self.logs["x"] = log([{k: v for k, v in row.items() if k != key}])
                load("x")
        for change in (
            {"unexpected": 1}, {"protocol_id": ""}, {"method": "  "}, {"layout_id": 1},
            {"seed": True}, {"seed": 1.0}, {"seed": "1"}, {"success": 1},
            {"success": False}, {"status": "abort"}, {"status": "error", "success": False},
            {"wall_s": True}, {"wall_s": "1.0"}, {"wall_s": 0}, {"wall_s": -1},
            {"wall_s": 30.0001}, {"timeout_s": 0}, {"timeout_s": False},
            {"first_action_s": 11}, {"first_action_s": -1}, {"first_action_s": False},
        ):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, "line 1"):
                self.logs["x"] = log([trial(**change)])
                load("x")
        for key in ("timeout_s", "first_action_s", "wall_s"):
            for bad in (float("nan"), float("inf"), -float("inf")):
                with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                    self.logs["x"] = log([trial(**{key: bad})])
                    load("x")

    def test_malformed_duplicate_json_keys_and_blank_records(self):
        for bad in ("", "\n", "null", "[]", "{bad", log([trial()]) + "\n",
                    '{"success":false,' + json.dumps(trial())[1:],
                    json.dumps(trial()).replace('"timeout_s": 30', '"timeout_s": 1e309')):
            with self.subTest(log=bad), self.assertRaises(ValueError):
                self.logs["x"] = bad
                load("x")

    def test_pairing_and_protocol(self):
        a = [trial(), trial(seed=2)]
        b = proposal(a)
        for left, right in (
            (a + [a[0]], b), (a, b + [b[1]]), (a, b[:-1]), (a[:-1], b),
            (a, [b[0], dict(b[1], seed=3)]), (a, [b[0], dict(b[1], layout_id="B")]),
            (a, [dict(r, timeout_s=31) for r in b]),
            (a, [dict(r, protocol_id="other") for r in b]), (a, a),
            (a, [b[0], dict(b[1], method="other")]),
            (a, [b[0], dict(b[1], protocol_id="other")]),
            (a, [b[0], dict(b[1], timeout_s=60)]),
        ):
            with self.subTest(left=left, right=right), self.assertRaises(ValueError):
                self.run_pair(left, right)

    def test_failed_trials_pay_full_budget_and_report_missing_latency(self):
        a = [trial(seed=i) for i in range(5)]
        b = proposal(a)
        for i, status in enumerate(("failed", "abort", "timeout")):
            b[i].update(status=status, success=False, wall_s=[1, 0, 30][i], first_action_s=None)
        b[3].update(first_action_s=0)
        b[4].update(first_action_s=4)
        result = self.run_pair(a, b)
        self.assertEqual(result["candidate"]["charged_s"], 100)
        self.assertEqual(result["point"]["candidate_tasks_per_hour"], 72)
        self.assertEqual(result["point"]["candidate_success_rate"], .4)
        self.assertEqual(result["point"]["success_rate_delta"], -.6)
        latency = result["candidate"]["first_action_s"]
        self.assertEqual(latency["missing"], 3)
        self.assertEqual(latency["missing_by_status"]["abort"], 1)
        self.assertEqual(latency["p50"], 2)
        self.assertAlmostEqual(latency["p95"], 3.8)
        self.assertFalse(result["meets_observed_target"])

    def test_zero_baseline_and_missing_actions_do_not_become_zero_latency(self):
        a = [trial(success=False, status="failed", first_action_s=None)]
        result = self.run_pair(a, proposal([trial()]))
        self.assertIsNone(result["point"]["throughput_ratio"])
        self.assertIsNone(result["ci95"]["throughput_ratio"])
        self.assertEqual(result["bootstrap"]["undefined_ratios"], 1000)
        self.assertIsNone(result["baseline"]["first_action_s"]["p50"])
        self.assertFalse(result["passes_bootstrap_gate"])
        self.assertFalse(result["meets_observed_target"])
        json.dumps(result, allow_nan=False)

    def test_undefined_resamples_are_not_silently_omitted(self):
        a = [trial(), trial("B", success=False, status="abort")]
        result = self.run_pair(a, proposal([trial(), trial("B")]))
        self.assertIsNotNone(result["point"]["throughput_ratio"])
        self.assertGreater(result["bootstrap"]["undefined_ratios"], 0)
        self.assertIsNone(result["ci95"]["throughput_ratio"])
        self.assertIn("undefined_bootstrap_ratio", result["gate_blockers"])

    def test_independent_layouts_not_repeats_drive_the_intervals(self):
        a = [trial(layout, i) for layout, n in (("A", 90), ("B", 30)) for i in range(n)]
        b = proposal(a)
        for r in b:
            if r["layout_id"] == "B":
                r.update(status="failed", success=False)
        result = self.run_pair(a, b)
        self.assertEqual(result["pairs"], 120)
        self.assertEqual(result["layouts"], 2)
        self.assertEqual(result["point"]["candidate_success_rate"], .75)
        self.assertEqual(result["ci95"]["success_rate_delta"], [-1., 0.])
        self.assertEqual(result, self.run_pair(a[::-1], b))
        matched = self.run_pair(a, proposal(a))
        self.assertTrue(matched["meets_observed_target"])
        self.assertIn("fewer_than_25_layouts", matched["gate_blockers"])

    def test_success_drop_is_blocking_even_with_very_fast_successes(self):
        a = [trial(str(i), wall_s=30) for i in range(25)]
        b = proposal(a)
        b[0].update(status="failed", success=False)
        result = self.run_pair(a, b)
        self.assertGreater(result["point"]["throughput_ratio"], 2)
        self.assertIn("success_rate_decline_not_excluded", result["gate_blockers"])
        self.assertFalse(result["passes_bootstrap_gate"])

    def test_tied_counts_with_different_failures_do_not_establish_no_drop(self):
        a = [trial(str(i), wall_s=30) for i in range(25)]
        b = proposal(a)
        a[0].update(status="failed", success=False)
        b[1].update(status="failed", success=False)
        result = self.run_pair(a, b)
        self.assertTrue(result["meets_observed_target"])
        self.assertEqual(result["point"]["success_rate_delta"], 0)
        self.assertLess(result["ci95"]["success_rate_delta"][0], 0)
        self.assertIn("success_rate_decline_not_excluded", result["gate_blockers"])

    def test_point_estimate_alone_is_insufficient(self):
        a = [trial(str(i)) for i in range(26)]
        b = proposal(a)
        for i, row in enumerate(b):
            row.update(wall_s=2 if i % 2 else 8)
        result = self.run_pair(a, b)
        self.assertEqual(result["point"]["throughput_ratio"], 2)
        self.assertTrue(result["meets_observed_target"])
        self.assertFalse(result["passes_bootstrap_gate"])
        self.assertLess(result["ci95"]["throughput_ratio"][0], 2)

    def test_paired_effect_and_eligibility(self):
        a = [trial(str(i), wall_s=10 + i % 5) for i in range(25)]
        b = [dict(row, method="candidate", wall_s=row["wall_s"] / 2) for row in a]
        result = self.run_pair(a, b)
        self.assertEqual(result["ci95"]["throughput_ratio"], [2., 2.])
        self.assertTrue(result["passes_bootstrap_gate"])
        self.assertIn("success_rate_delta", result["bootstrap"]["degenerate_intervals"])
        self.assertFalse(self.run_pair(a, b, reps=100)["passes_bootstrap_gate"])

    def test_cli_prints_json_and_rejects_bad_inputs(self):
        self.logs.update(a=log([trial()]), b=log(proposal([trial()])))
        with patch("sys.argv", ["compare.py", "a", "b", "--reps", "123", "--seed", "11"]):
            with contextlib.redirect_stdout(io.StringIO()) as out:
                main()
            result = json.loads(out.getvalue())
            self.assertEqual(result["bootstrap"]["seed"], 11)
            self.assertEqual(result["bootstrap"]["reps"], 123)
            self.logs["a"] = "[]"
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as err:
                main()
            self.assertEqual(err.exception.code, 2)


if __name__ == "__main__":
    unittest.main()
