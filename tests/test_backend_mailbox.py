import unittest

from embodive.backend_mailbox import (
    BackendBlocked, BackendCapabilities, BackendMailbox, MemoryTrace, ProviderProposal,
    ProviderRequest, ProviderResponse, ReplayBackend, ReplayPlan, derive_trace_metrics,
)


def request(seq, epoch="e1", enqueue=100, deadline=500):
    return ProviderRequest(
        request_id=f"req:{seq}", epoch=epoch, revision=seq,
        observation_seq=seq, frame_digest=f"frame:{seq}",
        calibration_digest="cal:1", task="pick", enqueue_ns=enqueue,
        deadline_ns=deadline, provider_view={
            "task": "pick", "epoch": epoch, "seq": seq,
            "frame_digest": f"frame:{seq}", "tracks": [],
        }, capture_ns=enqueue - 10)


def proposal():
    return ProviderProposal("pick", "track:a", "hyp:a", confidence=.9)


class BackendMailboxTest(unittest.TestCase):
    def setUp(self):
        self.sent = []
        self.cancelled = []
        self.trace = MemoryTrace()
        self.box = BackendMailbox(
            lambda call_id, req: self.sent.append((call_id, req.request_id)),
            lambda call_id: self.cancelled.append(call_id), self.trace)

    def test_latest_wins_and_old_response_is_discarded(self):
        first = self.box.offer(request(1), 100)
        self.assertEqual(first, "call:1")
        self.assertIsNone(self.box.offer(request(2), 120))
        self.assertEqual(self.cancelled, ["call:1"])
        old = ProviderResponse("call:1", "req:1", proposal(), 130)
        self.assertIsNone(self.box.complete(old, 130))
        self.assertEqual(self.sent, [("call:1", "req:1"), ("call:2", "req:2")])
        new = ProviderResponse("call:2", "req:2", proposal(), 140)
        self.assertEqual(self.box.complete(new, 140), proposal())
        self.assertEqual(self.box.in_flight, 0)

    def test_timeout_dispatches_pending_without_parallelism(self):
        self.assertEqual(self.box.offer(request(1, deadline=200), 100), "call:1")
        self.box.offer(request(2, enqueue=110, deadline=400), 110)
        self.assertTrue(self.box.timeout(201))
        self.assertEqual(self.sent, [("call:1", "req:1"), ("call:2", "req:2")])
        self.assertEqual(self.box.in_flight, 1)

    def test_epoch_reset_rejects_late_response(self):
        self.box.offer(request(1), 100)
        self.box.reset_epoch("e2", 150)
        self.assertIsNone(self.box.complete(ProviderResponse("call:1", "req:1", proposal(), 160), 160))
        self.assertEqual(self.box.in_flight, 0)

    def test_duplicate_response_has_no_effect(self):
        self.box.offer(request(1), 100)
        response = ProviderResponse("call:1", "req:1", proposal(), 120)
        self.assertEqual(self.box.complete(response, 120), proposal())
        self.assertIsNone(self.box.complete(response, 121))
        self.assertEqual(sum(e.event == "accepted" for e in self.trace.events), 1)

    def test_duplicate_old_call_is_traced_against_old_request(self):
        self.box.offer(request(1), 100)
        response = ProviderResponse("call:1", "req:1", proposal(), 120)
        self.assertEqual(self.box.complete(response, 120), proposal())
        self.box.offer(request(2, enqueue=130), 130)
        self.assertIsNone(self.box.complete(response, 131))
        duplicate = self.trace.events[-1]
        self.assertEqual(duplicate.event, "duplicate")
        self.assertEqual(duplicate.request_id, "req:1")

    def test_expired_pending_is_not_dispatched(self):
        self.box.offer(request(1, deadline=120), 100)
        self.box.offer(request(2, enqueue=110, deadline=130), 110)
        self.assertTrue(self.box.timeout(121))
        self.assertEqual(self.sent, [("call:1", "req:1"), ("call:2", "req:2")])
        self.box.offer(request(3, enqueue=140, deadline=140), 140)
        self.assertEqual(self.box.sent if hasattr(self.box, "sent") else len(self.sent), 2)

    def test_provider_view_truth_and_low_level_proposal_are_rejected(self):
        with self.assertRaises(AssertionError):
            ProviderRequest("r", "e", 0, 0, "f", "c", "pick",
                            {"truth": {"pose": [0, 0, 0]}}, 0, 1)
        with self.assertRaises(BackendBlocked):
            ProviderProposal("joint_targets", "track:a", "h", confidence=.9)
        with self.assertRaises(BackendBlocked):
            ProviderProposal("pick", "track:a", "h", confidence=.9,
                             args=(("torque", 1.0),))

    def test_capabilities_cannot_expand_local_concurrency(self):
        with self.assertRaises(BackendBlocked):
            BackendCapabilities("stub", "test", max_in_flight=2)

    def test_trace_is_monotonic_and_does_not_store_payload(self):
        self.box.offer(request(1), 100)
        self.box.complete(ProviderResponse("call:1", "req:1", proposal(), 120, 15), 120)
        times = [e.monotonic_ns for e in self.trace.events]
        self.assertEqual(times, sorted(times))
        self.assertEqual([e.event_index for e in self.trace.events], list(range(len(times))))
        self.assertEqual(self.trace.events[0].capture_time_ns, 90)
        encoded = "\n".join(str(e.as_dict()) for e in self.trace.events)
        self.assertNotIn("track:a", encoded)
        self.assertIn("provider_view_digest", encoded)

    def test_trace_metrics_keep_queue_and_provider_time_separate(self):
        self.box.offer(request(1), 100)
        self.box.complete(ProviderResponse("call:1", "req:1", proposal(), 130), 130)
        metrics = derive_trace_metrics(self.trace.events)
        row = next(x for x in metrics if x["request_id"] == "req:1")
        self.assertEqual(row["queue_wait_ns"], 0)
        self.assertEqual(row["provider_time_ns"], 30)
        self.assertEqual(row["end_to_end_ns"], 30)
        self.assertEqual(row["terminal_status"], "accepted")

    def test_replay_backend_faults_are_adapter_replaceable(self):
        backend = ReplayBackend({1: ReplayPlan(delay_ns=20, duplicate=True)})
        trace = MemoryTrace()
        box = BackendMailbox(backend.dispatch, backend.cancel, trace)
        box.offer(request(1), 100)
        self.assertEqual(backend.poll(119), [])
        responses = backend.poll(120)
        self.assertEqual(len(responses), 2)
        self.assertEqual(box.complete(responses[0], 120), backend.proposal)
        self.assertIsNone(box.complete(responses[1], 121))

    def test_replay_cancel_can_be_non_acknowledging_without_parallelism(self):
        backend = ReplayBackend({1: ReplayPlan(delay_ns=20, cancel_ack=False)})
        box = BackendMailbox(backend.dispatch, backend.cancel, MemoryTrace())
        box.offer(request(1), 100)
        box.offer(request(2, enqueue=110), 110)
        self.assertEqual(box.in_flight, 1)
        old = backend.poll(120)
        self.assertEqual(len(old), 1)
        self.assertIsNone(box.complete(old[0], 120))
        self.assertEqual(len(backend.pending), 1)
        self.assertEqual(next(iter(backend.pending.values()))[0].request_id, "req:2")

    def test_deadline_boundary_accepts_once_and_late_answer_is_dropped(self):
        self.box.offer(request(1, deadline=200), 100)
        at_boundary = ProviderResponse("call:1", "req:1", proposal(), 200)
        self.assertEqual(self.box.complete(at_boundary, 200), proposal())
        self.assertFalse(self.box.timeout(200))
        self.assertIsNone(self.box.complete(at_boundary, 201))

    def test_non_monotonic_sequence_is_rejected(self):
        self.box.offer(request(3), 100)
        self.assertIsNone(self.box.offer(request(2, enqueue=120), 120))
        self.assertEqual(self.sent, [("call:1", "req:3")])

    def test_queue_is_bounded_under_one_hundred_frames(self):
        self.box.offer(request(0), 100)
        for seq in range(1, 100):
            self.box.offer(request(seq, enqueue=100 + seq), 100 + seq)
        self.assertEqual(self.box.in_flight, 1)
        self.assertEqual(self.box.queue_depth, 2)
        self.assertEqual(len(self.sent), 1)
        self.assertEqual(self.box.pending.request_id, "req:99")


if __name__ == "__main__":
    unittest.main()
