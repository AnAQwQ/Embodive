"""Run with python -B Embodive/test_trace_chunks.py. Uses in-memory traces only."""

import contextlib
import io
import json
from pathlib import Path
import unittest
from unittest.mock import patch

if __package__:
    from . import trace_chunks as tc
else:
    import trace_chunks as tc


def make_windows(steps):
    return tuple(tc.Window(i // 12, tuple((("j", k),) for k in range(i, min(i + 12, steps))))
                 for i in range(0, steps, 12))


def line(i, **updates):
    row = {"t": round(i / 240, 3), "cmd": {"one": i, "two": -i}, "phase": "lift",
           "obj": [0, 0, .8 if i == 0 else .86], "both": True}
    return json.dumps({**row, **updates}) + "\n"


class QueueTests(unittest.TestCase):
    def test_frozen_overlap_keeps_draining_and_no_windows_repeat(self):
        windows = make_windows(12 * 11 + 2)
        q = tc.ActionChunkQueue(len(windows))
        r1 = q.request()
        self.assertEqual((r1.start, r1.count, r1.frozen), (0, 8, ()))
        self.assertIsNone(q.pop())
        self.assertIsNone(q.request())
        self.assertTrue(q.submit(r1, windows[:8]))
        emitted = []
        for _ in range(4):
            self.assertIsNone(q.request())
            emitted.append(q.pop())
        r2 = q.request()
        self.assertEqual((r2.start, r2.count, r2.frozen), (4, 8, windows[4:8]))
        emitted.extend(q.pop() for _ in range(3))
        self.assertEqual(q.ready, 1)
        self.assertIsNone(q.request())
        self.assertTrue(q.submit(r2, windows[4:]))
        self.assertEqual(q.ready, 5)
        self.assertFalse(q.submit(r2, windows[4:]))
        while not q.done:
            self.assertIsNone(q.request())
            emitted.append(q.pop())
        self.assertEqual(tuple(emitted), windows)
        self.assertIsNone(q.pop())
        self.assertIsNone(q.request())

    def test_reject_changes_even_to_consumed_prefix_and_accept_short_tail(self):
        windows = make_windows(97)
        q = tc.ActionChunkQueue(9)
        q.submit(q.request(), windows[:8])
        for _ in range(4):
            q.pop()
        req = q.request()
        self.assertEqual(req.count, 5)
        for _ in range(4):
            q.pop()
        self.assertIsNone(q.pop())
        bad = tc.Window(4, ((("j", -1),),) * 12)
        with self.assertRaisesRegex(ValueError, "frozen"):
            q.submit(req, (bad, *windows[5:]))
        self.assertEqual(q.ready, 0)
        self.assertTrue(q.submit(req, windows[4:]))
        self.assertEqual(q.pop(), windows[8])
        self.assertTrue(q.done)

    def test_reset_discards_stale_response_with_same_start_and_length(self):
        q = tc.ActionChunkQueue(8)
        a = q.request()
        q.reset(8)
        b = q.request()
        self.assertGreater(b.generation, a.generation)
        self.assertFalse(q.submit(a, None))
        self.assertEqual(q.ready, 0)
        self.assertTrue(q.submit(b, make_windows(96)))
        q.reset(0)
        self.assertTrue(q.done)
        self.assertEqual(q.ready, 0)
        self.assertFalse(q.submit(b, None))

    def test_reject_bad_lengths_order_and_premature_short_window_atomically(self):
        q = tc.ActionChunkQueue(2)
        req = q.request()
        w = make_windows(19)
        for bad in (w[:1], w[::-1], (make_windows(3)[0], w[1])):
            with self.assertRaises(ValueError):
                q.submit(req, bad)
            self.assertEqual(q.ready, 0)
        self.assertTrue(q.submit(req, w))

    def test_input_immutability_and_queue_parameters(self):
        for bad in ((), ((),) * 13, ([("joint", 0)],), ((["joint", 0],),),
                    ((("joint", True),),), ((("j", 1), ("j", 2)),), ((("j", float("nan")),),)):
            with self.assertRaises(ValueError):
                tc.Window(0, bad)
        for args in ((-1,), (1, 0, 0), (1, 8, 8), (1, 8, -1)):
            with self.assertRaises(ValueError):
                tc.ActionChunkQueue(*args)


class ClockTests(unittest.TestCase):
    def test_boundary_and_partial_windows(self):
        for count in (0, 1, 11, 12, 13, 47, 48, 95, 96, 97, 143, 144, 145, 192, 193, 2461):
            windows = make_windows(count)
            n = (count + 11) // 12
            expected = {"single": n, "sync8": (n + 7) // 8,
                        "prefetch8": 0 if n == 0 else 1 + (max(0, n - 8) + 3) // 4}
            for mode, calls in expected.items():
                with self.subTest(steps=count, mode=mode):
                    result = tc.replay(windows, mode)
                    stalls = int(n > 0) if mode == "prefetch8" else calls
                    self.assertEqual(result.requests, calls)
                    self.assertEqual(result.motion_ticks, count * tc.TICKS_PER_STEP)
                    self.assertEqual(result.idle_ticks, stalls * 150 * tc.CLOCK // 1000)

    def test_late_responses_charge_only_the_uncovered_delay(self):
        windows = make_windows(193)  # 17 windows, four requests with three overlaps
        for wait in (0, 1, 149, 150, 199, 200, 201, 250, 505):
            result = tc.replay(windows, "prefetch8", wait_ms=wait)
            self.assertEqual(result.requests, 4)
            self.assertEqual(result.idle_ticks, (wait + 3 * max(wait - 200, 0)) * tc.CLOCK // 1000)

    def test_invalid_command_order_is_detected(self):
        windows = make_windows(15)
        with self.assertRaises(ValueError):
            tc.replay(windows[::-1], "sync8")


class TraceTests(unittest.TestCase):
    def setUp(self):
        self.files = {}
        def open_trace(path, **kwargs):
            return io.StringIO(self.files[path.as_posix()])
        files = patch.object(Path, "open", autospec=True, side_effect=open_trace)
        files.start()
        self.addCleanup(files.stop)

    def test_every_joint_target_is_retained_exactly(self):
        self.files["trace"] = "".join(line(i) for i in range(25))
        windows, _ = tc.read_trace("trace")
        self.assertEqual([len(w.commands) for w in windows], [12, 12, 1])
        self.assertEqual([dict(cmd) for w in windows for cmd in w.commands],
                         [{"one": i, "two": -i} for i in range(25)])

    def test_history_is_contiguous_and_strictly_above_threshold(self):
        for brk in ({"both": False}, {"obj": [0, 0, .85]}):
            self.files["trace"] = "".join(line(i, **(brk if i == 72 else {})) for i in range(145))
            _, streak = tc.read_trace("trace")
            self.assertEqual(streak, 72)
            self.files["trace"] = self.files["trace"].rsplit("\n", 2)[0] + "\n"
            _, streak = tc.read_trace("trace")
            self.assertEqual(streak, 71)

    def test_malformed_and_missing_steps_are_rejected(self):
        for bad in ("", "[]", "{}", "\n", line(0) + line(2), line(0) + line(0),
                    line(0, both=1), line(0, obj=[1, 2]), line(0, t=float("inf")),
                    line(0, cmd={"j": float("nan")}), line(0, cmd={"j": False}),
                    line(0).replace('"one": 0', '"one": 0, "one": 1')):
            self.files["trace"] = bad
            with self.assertRaises(ValueError):
                tc.read_trace("trace")

    def test_twenty_independent_cold_starts_group_totals_and_cli(self):
        for group, steps in (("batch", 73), ("batch_open", 97)):
            trace = "".join(line(i) for i in range(steps))
            for i in range(10):
                self.files[f"results/{group}/layout{i}/steps.jsonl"] = trace
        report = tc.analyze("results")
        self.assertEqual(len(report["traces"]), 20)
        self.assertEqual(report["traces"][-1]["tail_steps"], 1)
        self.assertEqual(report["total"]["historical_contact_lift_count"], 20)
        self.assertEqual(report["total"]["physical_steps"], 1700)
        modes = report["total"]["modes"]
        self.assertEqual(modes["single"]["requests"], 160)
        self.assertEqual(modes["sync8"]["requests"], 30)
        self.assertEqual(modes["prefetch8"]["requests"], 30)
        self.assertEqual(modes["prefetch8"]["idle_s"], 3)
        self.assertEqual(modes["prefetch8"]["saved_vs_sync8_s"], 1.5)
        self.assertEqual(modes["prefetch8"]["saved_vs_single_s"], 21)
        self.assertAlmostEqual(modes["prefetch8"]["virtual_elapsed_s"], 1700 / 240 + 3)
        with patch("sys.argv", ["trace_chunks.py", "results", "--summary-only"]):
            with contextlib.redirect_stdout(io.StringIO()) as output:
                tc.main()
        summary = json.loads(output.getvalue())
        self.assertNotIn("traces", summary)
        self.assertEqual(summary["total"], report["total"])


if __name__ == "__main__":
    unittest.main()
