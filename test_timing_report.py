"""Read-only regression and failure tests for the archived timing report."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

if __package__:
    from . import timing_report as timing
else:
    import timing_report as timing


class Timings(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = timing.report()
        cls.ref = cls.report["x5"][timing.REFERENCE]
        cls.val = cls.report["x5"][timing.VALIDATION]

    def test_g1_keeps_separate_clocks(self):
        first, second = self.report["g1"]
        self.assertAlmostEqual(first["first_rgb_to_response_s"], 2.3401529788970947)
        self.assertAlmostEqual(second["first_rgb_to_response_s"], 3.5963799953460693)
        self.assertAlmostEqual(first["executor_elapsed_s"], 29.056842874968424)
        self.assertAlmostEqual(second["executor_elapsed_s"], 27.97786620608531)
        for r in (first, second):
            self.assertEqual((r["steps"], r["hz"], r["simulation_s"]), (13758, 240, 57.325))
            self.assertLess(r["setup_s"], r["executor_elapsed_s"])
            self.assertIsNone(r["end_to_end_wall_s"])

    def test_reference_is_cold_per_case(self):
        self.assertEqual(self.ref["successes"], 4)
        self.assertIsNone(self.ref["shared_startup"])
        self.assertEqual(self.ref["stats"]["model_load_s"]["n"], 6)
        self.assertAlmostEqual(self.ref["stats"]["first_action_s"]["median"], 63.2173346739728)
        self.assertAlmostEqual(self.ref["stats"]["total_s"]["median"], 201.49775529192993)
        self.assertAlmostEqual(self.ref["sum_case_totals_s"], 1357.334771581809)

    def test_local_repeats(self):
        report = self.report["g1_repeats"]
        self.assertAlmostEqual(report["stats"]["total_wall_s"]["median"], 33.544100127)
        evidence = timing.EVIDENCE
        run = json.loads((evidence / "g1_timed01/results.json").read_bytes())
        for name in ("g1_timed.py", "g1_bins.py", "g1_bins_sim.py"):
            self.assertEqual(hashlib.sha256((evidence.parent / name).read_bytes()).hexdigest(),
                             run["code"][name])
        for row in report["rows"]:
            self.assertEqual(row["transported"], 4)
            self.assertEqual(row["phases"][0], ["3", "initial_settle", 240])
            self.assertEqual(row["phases"][-1], ["4", "final_settle", 240])
            self.assertEqual([k for k, phase, n in row["phases"] if phase == "release"], list("3214"))

    def test_local_repeats_reject_mismatched_clocks_or_trace(self):
        for key, new, message in (("trace_sha256", "0"*64, "not bound"),
                                  ("total_wall_s", 33, "timer boundaries"),
                                  ("steps", 100, "simulation clock"),
                                  ("home", False, "changed repeat outcome")):
            path = "g1_timed01/results.json"
            runs = timing.Archive(timing.EVIDENCE).read(path)["runs"]
            runs[1][key] = new
            with self.subTest(key=key):
                self.reject(path, "runs", runs, message)

    def test_validation_startup_is_separate(self):
        self.assertAlmostEqual(self.val["shared_startup"]["load_s"], 30.20892645395361)
        self.assertNotIn("model_load_s", self.val["stats"])
        self.assertAlmostEqual(self.val["stats"]["inference_s"]["median"], .4249439749401063)
        self.assertAlmostEqual(self.val["stats"]["total_s"]["median"], 78.19809219206218)
        self.assertAlmostEqual(self.val["sum_case_totals_s"], 333.7554197810823)

    def test_no_command_is_not_a_zero_second_action(self):
        self.assertEqual(self.val["successes"], 0)
        self.assertEqual(self.val["no_action_layouts"], [14])
        self.assertEqual(self.val["within_20_s"], 2)
        self.assertIsNone(self.val["rows"][-1]["first_action_s"])
        stats = self.val["stats"]
        self.assertEqual(stats["first_action_s"]["n"], 2)
        self.assertEqual(stats["motion_wall_s"]["n"], 2)
        self.assertEqual(stats["total_s"]["n"], 3)
        self.assertAlmostEqual(stats["first_action_s"]["median"], 1.9358485420234501)
        empty = timing.stats(self.val["rows"][-1:], "first_action_s")
        self.assertEqual(empty, dict(n=0, mean=None, median=None, min=None, max=None))

    def test_invalid_durations(self):
        for x in (-1, True, None, "1", float("inf"), float("nan")):
            with self.subTest(x=x), self.assertRaises(ValueError):
                timing.seconds({"elapsed": x}, "elapsed")

    def reject(self, file, key, value, reason):
        # Substitute one decoded field in memory. Never edit the archive.
        original = timing.Archive.read

        def changed(archive, name):
            data = original(archive, name)
            if name == file:
                data[key] = value
            return data

        with patch.object(timing.Archive, "read", changed), self.assertRaisesRegex(ValueError, reason):
            timing.report()

    def test_reject_drift(self):
        self.reject("exec_g1_color_a/summary.json", "steps", 13757, "simulation clock")
        self.reject("live_g1_color_b/physics.json", "plan_sha256", "0" * 64, "unbound")
        self.reject("x5_reference01/results.json", "registered", 5, "roster")
        self.reject("validation_a/case_14.json", "first_s", 0, "case changed")
        self.reject("x5_validation_a_12/x5_d12/receipt.json", "roundtrip_s", .1, "GPU request")

    def test_impossible_outer_timer(self):
        archive = timing.Archive(timing.EVIDENCE)
        case = archive.read("x5_reference01/case_0.json")
        case["total_s"] = case["first_action_s"]
        with self.assertRaisesRegex(ValueError, "timer nesting"):
            timing.x5_case(archive, timing.REFERENCE, case)

    def test_standalone_standard_library_cli(self):
        script = Path(timing.__file__).resolve()
        args = [sys.executable, "-B", "-S", str(script)]
        result = subprocess.check_output(args + ["--json", "--evidence", str(timing.EVIDENCE)],
                                         cwd=script.parent.parent)
        data = json.loads(result)
        self.assertEqual(data["x5"], self.report["x5"])
        self.assertIn("validation_a/startup.json", data["input_sha256"])
        text = subprocess.check_output(args, cwd=script.parent.parent, text=True)
        self.assertIn("First actions 2/3", text)
        self.assertIn("No end-to-end G1 wall time", text)


if __name__ == "__main__":
    unittest.main()
