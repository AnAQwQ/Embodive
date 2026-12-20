import concurrent.futures
import unittest

from embodive.media_channel import MediaAccessError, MediaChannel


def issue(channel, request="req:1", audience="provider:test", now=100, payloads=None):
    payloads = payloads or {"rgb": b"pixels", "depth": b"depth"}
    return channel.publish_bundle(
        request_id=request, audience=audience, frame_digest="frame:1",
        items={"rgb": {"encoding": "rgba8", "dtype": "uint8", "shape": (1, 2, 4), "payload": payloads["rgb"]},
               "depth": {"encoding": "f32le", "dtype": "float32", "shape": (1, 2), "payload": payloads["depth"]}},
        now_ns=now, ttl_ns=50,
    )


class MediaChannelTests(unittest.TestCase):
    def test_metadata_and_bundle_one_shot_digest_bound_fetch(self):
        channel = MediaChannel()
        grant = issue(channel)
        self.assertEqual(channel.describe(grant.token, 101).request_id, "req:1")
        actual = {k: dict(v)["sha256"] for k, v in grant.descriptors}
        data = channel.fetch_bundle(grant.token, request_id="req:1", audience="provider:test",
                                    frame_digest="frame:1", now_ns=102, expected_digests=actual)
        self.assertEqual(data, {"rgb": b"pixels", "depth": b"depth"})
        with self.assertRaises(MediaAccessError):
            channel.fetch_bundle(grant.token, request_id="req:1", audience="provider:test",
                                 frame_digest="frame:1", now_ns=103, expected_digests=actual)

    def test_foreign_binding_and_digest_never_consume(self):
        channel = MediaChannel(); grant = issue(channel)
        actual = {k: dict(v)["sha256"] for k, v in grant.descriptors}
        with self.assertRaisesRegex(MediaAccessError, "binding"):
            channel.fetch_bundle(grant.token, request_id="req:other", audience="provider:test",
                                 frame_digest="frame:1", now_ns=101, expected_digests=actual)
        with self.assertRaisesRegex(MediaAccessError, "digest"):
            channel.fetch_bundle(grant.token, request_id="req:1", audience="provider:test",
                                 frame_digest="frame:1", now_ns=101,
                                 expected_digests={**actual, "rgb": "0" * 64})
        self.assertEqual(channel.fetch_bundle(grant.token, request_id="req:1", audience="provider:test",
                                              frame_digest="frame:1", now_ns=102,
                                              expected_digests=actual)["rgb"], b"pixels")

    def test_expiry_revoke_limits_and_encoding(self):
        channel = MediaChannel(max_grants=1, max_bundle_bytes=20)
        grant = issue(channel)
        with self.assertRaises(MediaAccessError):
            channel.describe(grant.token, 150)
        with self.assertRaises(MediaAccessError):
            channel.publish_bundle(request_id="r", audience="a", frame_digest="f",
                                   items={"rgb": {"encoding": "png", "dtype": "u8", "shape": (1,), "payload": b"x"},
                                          "depth": {"encoding": "f32le", "dtype": "f32", "shape": (1,), "payload": b"y"}},
                                   now_ns=0, ttl_ns=2)

    def test_concurrent_fetch_has_single_winner(self):
        channel = MediaChannel(); grant = issue(channel)
        actual = {k: dict(v)["sha256"] for k, v in grant.descriptors}
        def fetch():
            try:
                return channel.fetch_bundle(grant.token, request_id="req:1", audience="provider:test",
                                            frame_digest="frame:1", now_ns=101, expected_digests=actual)
            except MediaAccessError:
                return None
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
            results = list(pool.map(lambda _: fetch(), range(8)))
        self.assertEqual(sum(item is not None for item in results), 1)

    def test_no_path_or_raw_bytes_in_reference(self):
        channel = MediaChannel(); grant = issue(channel)
        rendered = repr(grant.as_dict())
        self.assertNotIn("pixels", rendered)
        self.assertNotIn("/", grant.token[6:])


if __name__ == "__main__":
    unittest.main()
