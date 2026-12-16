# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial==3.5", "numpy>=2.1,<3"]
# ///
"""Local WT931C workbench. Run with uv run --script server.py --open."""

import argparse
import csv
import http.client
import json
import mimetypes
import os
import shutil
import signal
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from bench import Bench
from fixture_tracking import ALIGN_DEGREES, CHECK, HOLD_SECONDS, NORMALS, TRAIN
from storage import ingest, lookup

WEB = Path(__file__).resolve().parent / "web"
HOME = (
    Path.home() / "Library/Application Support"
    if sys.platform == "darwin"
    else Path(os.getenv("XDG_DATA_HOME", Path.home() / ".local/share"))
) / "WT931C-Lab"


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _headers(self, size, mime, status=200, filename=None):
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(size))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'",
        )
        if filename:
            self.send_header(
                "Content-Disposition", f'attachment; filename="{filename}"'
            )
        self.end_headers()

    def send_json(self, value, status=200):
        data = json.dumps(
            value, ensure_ascii=False, allow_nan=False, separators=(",", ":")
        ).encode()
        self._headers(len(data), "application/json; charset=utf-8", status)
        self.wfile.write(data)

    def send_local(self, path, name=None):
        if not path.is_file() or path.is_symlink():
            raise FileNotFoundError
        with path.open("rb") as f:
            self._headers(
                os.fstat(f.fileno()).st_size,
                mimetypes.guess_type(path.name)[0] or "application/octet-stream",
                filename=name,
            )
            shutil.copyfileobj(f, self.wfile)

    def route(self, post):
        lab = self.server.lab
        url = urlsplit(self.path)
        path = url.path
        host = self.headers.get("Host")
        port = self.server.server_port
        if (
            host not in (f"127.0.0.1:{port}", f"localhost:{port}")
            or self.headers.get("Origin", "http://" + host) != "http://" + host
        ):
            self.send_json({"error": "仅允许本机页面"}, 403)
            return
        if post:
            if (
                self.headers.get("X-DevTool") != "1"
                or self.headers.get_content_type() != "application/json"
            ):
                self.send_json({"error": "需要同源请求"}, 403)
                return
            n = int(self.headers.get("Content-Length", "0"))
            if not 1 <= n <= 32 * 1024 * 1024:
                raise ValueError("请求超出 32 MiB 限制")
            p = json.loads(self.rfile.read(n))
            if not isinstance(p, dict):
                raise ValueError("请求应为对象")
            if path == "/api/source":
                lab.connect(p["source"])
                self.send_json({"ok": True})
            elif path == "/api/start":
                self.send_json(
                    lab.start(
                        p["role"],
                        p.get("limit", 0),
                        p.get("name", ""),
                        guided=p.get("guided", False),
                    )
                )
            elif path == "/api/stop":
                self.send_json(lab.finish())
            elif path == "/api/import":
                self.send_json(ingest(lab.data, p["csv"], p["role"], p["name"]))
            elif path == "/api/examples":
                self.send_json(lab.examples(nine_axis=p.get("nine_axis") is True))
            elif path == "/api/analyze":
                self.send_json(lab.analyze(p))
            else:
                raise FileNotFoundError
        elif path == "/api/identity":
            self.send_json({"app": "WT931C-Lab", "version": 2})
        elif path == "/api/state":
            q = parse_qs(url.query)
            self.send_json(
                lab.state(int(q.get("epoch", [-1])[0]), int(q.get("after", [0])[0]))
            )
        elif path == "/api/fixture":
            self.send_json(
                {
                    "normals": NORMALS,
                    "train": TRAIN,
                    "test": CHECK,
                    "seconds": HOLD_SECONDS,
                    "align": ALIGN_DEGREES,
                }
            )
        elif path == "/api/library":
            self.send_json(lab.library())
        elif path.startswith("/download/"):
            _, _, kind, uid, filename = path.split("/")
            if kind == "record" and filename in ("frames.csv", "samples.csv"):
                folder, _ = lookup(lab.data, uid)
            elif kind == "report" and filename in (
                "report.zip",
                "report.md",
                "accel_profile.csv",
                "gyro_profile.csv",
                "corrected.csv",
                "stats.csv",
                "allan.csv",
                "trend.csv",
                "comparison.csv",
                "six_profile.csv",
                "ellipsoid_profile.csv",
                "mag_profile.csv",
                "six_corrected.csv",
                "ellipsoid_corrected.csv",
                "gyro_corrected.csv",
                "mag_corrected.csv",
                "accel_validation.csv",
            ):
                folder, _ = lookup(lab.reports, uid)
            else:
                raise FileNotFoundError
            self.send_local(folder / filename, f"{uid}-{filename}")
        elif path in (
            "/",
            "/index.html",
            "/app.js",
            "/model.js",
            "/calibration.js",
            "/calibration.css",
            "/fixture.js",
            "/fixture.css",
            "/fixture-view.js",
            "/fixture-assembly.js",
            "/fixture-assembly.css",
            "/fixture-fit.png",
            "/fixture-route.png",
            "/fixture-exit.png",
            "/fixture-closed.png",
            "/style.css",
            "/mark.svg",
        ):
            self.send_local(WEB / (path[1:] or "index.html"))
        else:
            raise FileNotFoundError

    def handle_request(self, post):
        try:
            self.route(post)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except FileNotFoundError:
            self.send_json({"error": "找不到文件"}, 404)
        except (
            ValueError,
            KeyError,
            TypeError,
            AttributeError,
            RuntimeError,
            OSError,
            csv.Error,
            OverflowError,
        ) as exc:
            self.send_json({"error": str(exc)[:1400]}, 400)

    def do_GET(self):
        self.handle_request(False)

    def do_POST(self):
        self.handle_request(True)


def serve(port, root):
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.lab = Bench(root)
    return server


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port", type=int, default=9310)
    cli.add_argument("--data-dir", type=Path, default=HOME)
    cli.add_argument("--open", action="store_true")
    args = cli.parse_args()
    os.umask(0o077)
    try:
        server = serve(args.port, args.data_dir)
    except OSError as exc:
        if args.open:
            conn = http.client.HTTPConnection("127.0.0.1", args.port, timeout=1)
            try:
                conn.request("GET", "/api/identity")
                if json.loads(conn.getresponse().read(256)).get("app") == "WT931C-Lab":
                    webbrowser.open(f"http://127.0.0.1:{args.port}/")
                    return
            except (OSError, http.client.HTTPException, ValueError, AttributeError):
                pass
            finally:
                conn.close()
        raise SystemExit(f"无法启动，请检查端口 {args.port} 是否已被使用。{exc}")
    url = f"http://127.0.0.1:{server.server_port}/"
    print(
        f"WT931C 实验台  {url}\n数据目录  {server.lab.root}\n按 Ctrl+C 退出", flush=True
    )
    server.lab.connect("demo")
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    if args.open:
        threading.Timer(0.4, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.lab.close()
        server.server_close()


if __name__ == "__main__":
    main()
