import unittest

from embodive.backend_mailbox import ProviderRequest
from embodive.current_input_backend import CurrentInputBackend


def request(seq, tracks):
    return ProviderRequest(
        request_id=f"req:{seq}", epoch="e1", revision=seq,
        observation_seq=seq, frame_digest=f"frame:{seq}",
        calibration_digest="cal:1", task="pick", provider_view={
            "schema": "g1-rgbd-provider-v1", "tracks": tracks,
        }, enqueue_ns=seq, deadline_ns=seq + 100,
    )


class CurrentInputBackendTests(unittest.TestCase):
    def test_current_frame_changes_proposal_without_history(self):
        backend = CurrentInputBackend()
        first = backend.dispatch("call:0", request(0, [{
            "track_id": "track:red", "state": "confirmed",
            "confidence": 0.8, "hypothesis_digest": "hyp:red",
        }]))
        second = backend.dispatch("call:1", request(1, [{
            "track_id": "track:blue", "state": "confirmed",
            "confidence": 0.9, "hypothesis_digest": "hyp:blue",
        }]))
        self.assertEqual(first.proposal.target_track, "track:red")
        self.assertEqual(second.proposal.target_track, "track:blue")
        self.assertEqual(second.proposal.target_hypothesis_digest, "hyp:blue")

    def test_unconfirmed_current_view_holds(self):
        backend = CurrentInputBackend()
        with self.assertRaisesRegex(ValueError, "no confirmed target"):
            backend.dispatch("call:0", request(0, [{
                "track_id": "track:red", "state": "tentative",
                "confidence": 0.99, "hypothesis_digest": "hyp:red",
            }]))


if __name__ == "__main__":
    unittest.main()
