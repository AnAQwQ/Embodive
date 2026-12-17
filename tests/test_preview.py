"""Exercise the packaged report through an ephemeral, loopback-only HTTP server."""
from html.parser import HTMLParser
from http.client import HTTPConnection
import json
from pathlib import Path
from threading import Thread
import unittest
from urllib.parse import urljoin, urlsplit

from embodive.server import create_server


ROOT = Path(__file__).resolve().parents[1]
REPORTS = ("/docs/report_zh.html", "/docs/index.html", "/docs/general_pickup.html")
MOVIE = "/media/cloud_g1.mp4"


class Links(HTMLParser):
    def __init__(self, html):
        super().__init__()
        self.ids = set()
        self.targets = set()
        self.videos = set()
        self.feed(html.decode("utf-8"))
        self.close()

    def handle_starttag(self, tag, attrs):
        for key, value in attrs:
            if key == "id":
                self.ids.add(value)
            if key in ("src", "href", "poster") and value:
                self.targets.add(value)
            if tag in ("video", "source") and key == "src" and value:
                self.videos.add(value)


class PreviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = create_server(port=0, interval=0)
        cls.addClassCleanup(cls.server.server_close)
        thread = Thread(target=cls.server.serve_forever, args=(.02,), daemon=True)
        thread.start()
        cls.addClassCleanup(thread.join, 2)
        cls.addClassCleanup(cls.server.shutdown)

    def get(self, path, status=200, **headers):
        # No proxy discovery, DNS lookup for external links, or redirect following.
        conn = HTTPConnection("127.0.0.1", self.server.server_port, timeout=5)
        try:
            conn.request("GET", path, headers=headers)
            with conn.getresponse() as response:
                body = response.read()
                self.assertEqual(response.status, status, path)
                self.assertEqual(int(response.headers["Content-Length"]), len(body), path)
                return response.headers, body
        finally:
            conn.close()

    def test_loopback_and_host(self):
        self.assertEqual(self.server.server_address[0], "127.0.0.1")
        port = self.server.server_port
        self.get(REPORTS[0], Host=f"localhost:{port}")
        for host in (f"preview.invalid:{port}", "localhost", "127.0.0.1:bad"):
            with self.subTest(host=host):
                self.get(REPORTS[0], 403, Host=host)

    def test_entry_and_static_reports(self):
        _, home = self.get("/")
        self.assertIn(REPORTS[0], {urljoin("/", ref) for ref in Links(home).targets})
        for path in REPORTS:
            with self.subTest(path=path):
                headers, body = self.get(path)
                self.assertEqual(body, (ROOT / path[1:]).read_bytes())
                self.assertEqual(headers.get_content_type(), "text/html")
                self.assertEqual(headers.get_content_charset(), "utf-8")
                self.assertEqual(headers["X-Content-Type-Options"], "nosniff")
                policy = headers["Content-Security-Policy"]
                self.assertIn("media-src 'self'", policy)
                self.assertIn("img-src 'self'", policy)

    def test_report_links_and_fragments(self):
        pages = {path: Links(self.get(path)[1]) for path in REPORTS}
        videos = {urljoin(REPORTS[0], ref) for ref in pages[REPORTS[0]].videos}
        self.assertTrue({MOVIE, "/media/g1_sort.mp4", "/media/sort.mp4"} <= videos)
        for page in REPORTS[:2]:
            clips = {urljoin(page, ref) for ref in pages[page].videos}
            self.assertTrue({"/media/g1_head.mp4", "/media/g1_offset.mp4",
                             "/media/x5_pickup.mp4"} <= clips)
        checked = set()
        types = {".png": "image/png", ".jpg": "image/jpeg", ".svg": "image/svg+xml",
                 ".mp4": "video/mp4", ".json": "application/json", ".md": "text/plain"}
        for page, links in pages.items():
            for ref in sorted(links.targets):
                with self.subTest(page=page, ref=ref):
                    url = urlsplit(urljoin(page, ref))
                    if url.scheme or url.netloc:
                        continue  # Never follow external references.
                    path = url.path + ("?" + url.query if url.query else "")
                    if url.fragment:
                        self.assertIn(path, pages)
                        self.assertIn(url.fragment, pages[path].ids)
                    if path in pages or path in checked:
                        continue
                    ext = Path(url.path).suffix
                    if ext == ".mp4":
                        headers, body = self.get(path, 206, Range="bytes=0-15")
                        self.assertEqual(body[4:8], b"ftyp")
                    else:
                        headers, body = self.get(path)
                        self.assertTrue(body)
                        if ext == ".json":
                            json.loads(body)
                    self.assertEqual(headers.get_content_type(), types[ext])
                    checked.add(path)
        self.assertIn("/evidence/bins_audit.json", checked)
        self.assertTrue({"/README.md", "/docs/PROTOCOL.md"} <= checked)

    def test_movie_ranges(self):
        data = (ROOT / MOVIE[1:]).read_bytes()
        size = len(data)
        # Inclusive endpoints, a response spanning 64 KiB chunks, a seek to
        # the tail, and a range extending beyond EOF.
        for start, end in ((0, 0), (17, 65558), (size-19, None), (size-3, size+9)):
            with self.subTest(start=start, end=end):
                spec = f"bytes={start}-" + ("" if end is None else str(end))
                headers, body = self.get(MOVIE, 206, Range=spec)
                last = size-1 if end is None else min(size-1, end)
                self.assertEqual(headers["Accept-Ranges"], "bytes")
                self.assertEqual(headers["Content-Range"], f"bytes {start}-{last}/{size}")
                self.assertEqual(body, data[start:last+1])
        headers, body = self.get(MOVIE, 206, Range="bytes=-32")
        self.assertEqual(headers["Content-Range"], f"bytes {size-32}-{size-1}/{size}")
        self.assertEqual(body, data[-32:])

    def test_invalid_ranges(self):
        size = (ROOT / MOVIE[1:]).stat().st_size
        for value in (f"bytes={size}-", "bytes=-0", "bytes=20-10", "bytes=x-2", "bytes=0-1,4-5"):
            with self.subTest(value=value):
                headers, _ = self.get(MOVIE, 416, Range=value)
                self.assertEqual(headers["Content-Range"], f"bytes */{size}")

    def test_paths_outside_published_assets(self):
        for path in ("/server.py", "/verify.py", "/docs/", "/media/", "/evidence/",
                     "/evidence/sort_20261217_014402/executed.jsonl",
                     "/docs/../media/cover.png", "/media/%2e%2e/server.py",
                     "/media/missing.mp4", "/docs/index.html/extra"):
            with self.subTest(path=path):
                self.get(path, 404)


if __name__ == "__main__":
    unittest.main()
