"""Portable tests. No external services, simulator, tokens or camera data."""
from dataclasses import replace
from itertools import permutations
import math
import unittest

from embodive.temporal import Blocked, Bounds, Frame, Goal, History, Session
from embodive.temporal.association import compose, matching, paths, common_slots, transition


POINTS = ((-.18, .06), (-.014, .06), (.20, .05))


class SimTime:
    def __init__(self):
        self.t = 100.

    def __call__(self):
        return self.t


def active(clock=None):
    runtime = Session(clock=clock or SimTime())
    runtime.observe(.0, POINTS)
    ticket = runtime.begin("same first object, then blue")
    runtime.observe(.05, POINTS, retry=True)
    runtime.observe(.10, POINTS)
    runtime.answer(ticket, "KEEP LEFT BLUE")
    return runtime, runtime.propose(.10, parked=True)


class BindingTests(unittest.TestCase):
    def test_masks(self):
        for graph in range(512):
            reference = {p for p in permutations(range(3))
                         if all((graph >> (i * 3 + j)) & 1 for i, j in enumerate(p))}
            bits = matching(graph)
            if reference:
                self.assertEqual(set(paths(bits)), reference)
            else:
                self.assertEqual(bits, 0)
                with self.assertRaises(Blocked):
                    paths(bits)

    def test_composition(self):
        for a in range(1, 64):
            for b in range(1, 64):
                expected = {tuple(p[j] for j in q) for p in paths(a) for q in paths(b)}
                self.assertEqual(set(paths(compose(a, b))), expected)
        for bad in (0, 64, True, -1, 1.0):
            with self.assertRaises(Blocked):
                compose(bad, 1)

    def test_twin_histories(self):
        h = History()
        h.observe(Frame(.0, POINTS))
        for i in range(1, 41):
            h.observe(Frame(i * .05, (POINTS[2],), .115))
        h.observe(Frame(2.05, POINTS))
        h.bind_retry(2.05)
        h.observe(Frame(2.10, POINTS))
        self.assertEqual(h.resolve(Goal("KEEP"), 2.10), ())
        self.assertEqual(h.resolve(Goal("RETRY"), 2.10), (0,))
        self.assertEqual(h.resolve(Goal("ANY"), 2.10), (0, 1, 2))
        self.assertEqual(h.resolve(Goal("OTHER"), 2.10), (2,))
        self.assertEqual(h.resolve(Goal("FIRST_OTHER"), 2.10), ())
        self.assertEqual(h.resolve(Goal("KEEP", "RIGHT"), 2.10), (2,))

    def test_same_overall_different_retry(self):
        f = Frame(.0, POINTS)
        both = 1 | (1 << 2)  # left/middle uncertain
        swap = 1 << 2
        self.assertEqual(compose(both, 1), compose(both, swap))
        self.assertEqual(common_slots(Goal("RETRY"), f, f, both, 1, .0032), (0,))
        self.assertEqual(common_slots(Goal("RETRY"), f, f, both, swap, .0032), (1,))
        self.assertEqual(common_slots(Goal("RETRY"), f, f, both, both, .0032), ())

    def test_three_noncommuting_swaps(self):
        h = History()
        centers = [(-.16, .0), (.0, .0), (.16, .0)]
        h.observe(Frame(.0, tuple(centers)))
        for leg, start in enumerate((0, 1, 0)):
            center = (centers[start][0] + centers[start + 1][0]) / 2
            for i in range(1, 41):
                theta = i * math.pi / 40
                dx, dy = .08 * math.cos(theta), .08 * math.sin(theta)
                pos = list(centers)
                pos[start:start + 2] = [(center-dx, -dy), (center+dx, dy)]
                h.observe(Frame(leg * 2. + .05 * i, tuple(sorted(pos))))
            if leg == 1:
                h.bind_retry(4.)
        self.assertEqual(h.resolve(Goal("KEEP"), 6.), (2,))
        self.assertEqual(h.resolve(Goal("RETRY"), 6.), (1,))
        # A B C -> B A C -> B C A (retry) -> C B A. At retry B was
        # leftmost after excluding A. Taking today's leftmost would choose C.
        self.assertEqual(h.resolve(Goal("OTHER"), 6.), (0, 1))
        self.assertEqual(h.resolve(Goal("FIRST_OTHER"), 6.), (1,))

    def test_invalid_and_stale_frames(self):
        h = History()
        h.observe(Frame(.0, POINTS))
        with self.assertRaises(Blocked):
            h.observe(Frame(.0, POINTS))
        with self.assertRaises(Blocked):
            h.observe(Frame(.10, POINTS))
        for points in (POINTS[1:], tuple(reversed(POINTS)), (POINTS[0],) * 3):
            with self.assertRaises(Blocked):
                Frame(.1, points)
        for at in (-1, float('nan'), float('inf'), True):
            with self.assertRaises(Blocked):
                Frame(at, POINTS)

    def test_velocity_limit(self):
        for dt in (.05, .10):
            f = Frame(.0, POINTS)
            def shifted(extra):
                z = .235 * dt + .0032 + extra
                return Frame(dt, ((-.18 + z, .06), *POINTS[1:]))
            self.assertEqual(transition(f, shifted(-1e-6), Bounds()), 1)
            with self.assertRaises(Blocked):
                transition(f, shifted(1e-6), Bounds())

    def test_anchor_tie(self):
        h = History()
        h.observe(Frame(.0, ((0., .0), (.001, .2), (.14, .0))))
        h.bind_retry(.0)
        with self.assertRaises(Blocked):
            h.resolve(Goal("RETRY"), .0)
        with self.assertRaises(Blocked):
            h.resolve(Goal("ANY"), .16)
        with self.assertRaises(Blocked):
            h.bind_retry(.0)


class SessionTests(unittest.TestCase):
    def test_late_answer_after_revision(self):
        r = Session(clock=SimTime())
        a = r.begin("A")
        b = r.begin("B")
        c = r.begin("A")
        for stale in (a, b, replace(c)):
            with self.assertRaises(Blocked):
                r.answer(stale, "KEEP LEFT RED")
        self.assertEqual(r.answer(c, "RETRY RIGHT BLUE"), Goal("RETRY", "RIGHT", "BLUE"))
        with self.assertRaises(Blocked):
            r.answer(c, "KEEP LEFT RED")

    def test_malformed_answer_consumed(self):
        for word in ("wait", "WAIT", "KEEP LEFT RED ", "KEEP LEFT RED\n", "KEEP LEFT", None):
            r = Session(clock=SimTime())
            t = r.begin("thing")
            with self.assertRaises(Blocked):
                r.answer(t, word)
            with self.assertRaises(Blocked):
                r.answer(t, "KEEP LEFT BLUE")

    def test_veto_constrains(self):
        r = Session(clock=SimTime())
        t = r.begin("cancel")
        with self.assertRaises(Blocked):
            r.answer(t, "KEEP LEFT BLUE", local_check=lambda text, answer: False)
        with self.assertRaises(Blocked):
            r.answer(t, "KEEP LEFT BLUE")

    def test_cancel_during_validation(self):
        import threading
        import concurrent.futures
        r = Session(clock=SimTime())
        a = r.begin("A")
        reached = threading.Event()
        resume = threading.Event()

        def slow(text, goal):
            reached.set()
            return resume.wait(2.)

        with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
            answer = pool.submit(r.answer, a, "KEEP LEFT BLUE", local_check=slow)
            try:
                self.assertTrue(reached.wait(1.))
                b = pool.submit(r.begin, "B").result(timeout=.75)
            finally:
                resume.set()
            with self.assertRaises(Blocked):
                answer.result(timeout=1.)
            self.assertEqual(r.answer(b, "RETRY LEFT RED").rule, "RETRY")

    def test_disconnected(self):
        clock = SimTime()
        r = Session(clock=clock)
        a = r.begin("A", ttl=.5)
        clock.t += .5
        self.assertEqual(r.poll(), "expired_reply")
        with self.assertRaises(Blocked):
            r.answer(a, "KEEP LEFT BLUE")

    def test_depart_and_close_once(self):
        r, p = active()
        self.assertEqual(r.depart(p, .1), POINTS[0])
        with self.assertRaises(Blocked):
            r.depart(p, .1)
        self.assertEqual(r.close(p, 1.78, parked=True), "close")
        self.assertTrue(r.committed)
        for f in (lambda: r.close(p, 1.78, parked=True), r.reset, lambda: r.begin("B"),
                  lambda: r.confirm_release(supported_and_released=False)):
            with self.assertRaises(Blocked):
                f()
        self.assertEqual(r.cancel(), "local_recovery_required")
        r.confirm_release(supported_and_released=True)
        self.assertFalse(r.committed)

    def test_revocation_before_close(self):
        for event in (lambda r: r.begin("B"), lambda r: r.reset(), lambda r: r.fault(),
                      lambda r: r.cancel(), lambda r: r.observe(.15, POINTS)):
            r, p = active()
            r.depart(p, .1)
            event(r)
            with self.assertRaises(Blocked):
                r.close(p, 1.78, parked=True)

    def test_loss_retires_live_permission(self):
        r, p = active()
        with self.assertRaises(Blocked):
            r.observe(.15, POINTS[:2])
        with self.assertRaises(Blocked):
            r.depart(p, .15)

    def test_reject_unsettled_or_not_parked(self):
        r = Session(clock=SimTime())
        r.observe(0., POINTS)
        ticket = r.begin("A")
        r.answer(ticket, "KEEP LEFT RED")
        r.observe(.05, POINTS, retry=True)
        with self.assertRaises(Blocked):
            r.propose(.05, parked=True)
        slightly = ((-.17, .06), *POINTS[1:])
        r.observe(.10, slightly)
        with self.assertRaises(Blocked):
            r.propose(.10, parked=True)
        r.observe(.15, slightly)
        with self.assertRaises(Blocked):
            r.propose(.15, parked=False)
        self.assertEqual(r.propose(.15, parked=True).xy, slightly[0])

    def test_bad_replacement_revokes_old(self):
        r, p = active()
        with self.assertRaises(Blocked):
            r.begin("")
        with self.assertRaises(Blocked):
            r.depart(p, .12)

    def test_clock_deadline(self):
        for dt in (2., -1., float("nan")):
            clock = SimTime()
            r, p = active(clock)
            r.depart(p, .1)
            clock.t += dt
            with self.assertRaises(Blocked):
                r.close(p, 1.78, parked=True)

    def test_expired_camera(self):
        r, p = active()
        with self.assertRaises(Blocked):
            r.depart(p, .3)
        r, p = active()
        r.depart(p, .1)
        with self.assertRaises(Blocked):
            r.close(p, 2., parked=True)


if __name__ == "__main__":
    unittest.main()
