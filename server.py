"""Loopback-only simulation UI. Run python -B server.py [--port 18775]."""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import secrets
from urllib.parse import urlsplit

from bridge import Session, Invalid


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, data):
        html = isinstance(data, bytes)
        content = data if html else json.dumps(data, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", ("text/html" if html else "application/json")+"; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'none'; frame-ancestors 'none'; "
                         "script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:; connect-src 'self'")
        self.end_headers()
        try:
            self.wfile.write(content)
        except (ConnectionError, OSError):
            pass

    def valid_host(self):
        name = self.headers.get('Host', '')
        try:
            u = urlsplit('http://' + name)
            return (u.hostname in ('127.0.0.1', 'localhost') and u.port is not None
                    and name == f"{u.hostname}:{u.port}")
        except ValueError:
            return False

    def do_GET(self):
        if not self.valid_host():
            return self.reply(403, {"message": "仅限回环地址"})
        if self.path == "/":
            return self.reply(200, self.server.html)
        if self.path == "/api/state":
            return self.reply(200, self.server.session.state())
        self.reply(404, {})

    def do_POST(self):
        session = self.server.session
        if (not self.valid_host() or self.path != "/api/command"
                or self.headers.get("Origin") != "http://" + self.headers.get("Host", "")
                or self.headers.get_content_type() != "application/json"
                or not secrets.compare_digest(self.headers.get("X-Session","").encode(), session.token.encode())):
            return self.reply(403, {"ok": False, "message": "来源或会话无效"})
        try:
            n = int(self.headers.get("Content-Length", "-1"))
            if not 0 < n <= 4096:
                raise ValueError
            session.submit(json.loads(self.rfile.read(n)))
        except Invalid as e:
            return self.reply(409, {"ok": False, "message": str(e)})
        except (ValueError, TypeError, RecursionError):
            return self.reply(400, {"ok": False, "message": "请求格式错误"})
        self.reply(200, {"ok": True, "message": "已接收"})

    def log_message(self, *args):
        pass


def create_server(port=18775, seed=0, interval=.028):
    srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    srv.session = Session(seed=seed, interval=interval)
    srv.html = Path(__file__).with_name("index.html").read_bytes()
    return srv


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", type=int, default=18775)
    p.add_argument("--seed", type=int, default=0)
    args = p.parse_args()
    with create_server(args.port, args.seed) as httpd:
        print(f"Simulation only · http://127.0.0.1:{httpd.server_port}/", flush=True)
        httpd.serve_forever()
