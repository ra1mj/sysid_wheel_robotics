"""Lifecycle, recording integrity and loopback HTTP tests without a serial device."""

import csv
import http.client
import json
import math
import queue
import tempfile
import threading
import unittest
from unittest.mock import patch
from zipfile import ZipFile

import acquisition
import bench
import server
import storage


def samples(times):
    return "time,ax,ay,az,gx,gy,gz\n" + "".join(
        f"{t},0,0,9.80665,0,0,0\n" for t in times
    )


class BenchTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.lab = bench.Bench(tmp.name)
        self.messages = queue.Queue()
        fake = patch.object(acquisition, "stream", side_effect=self.source)
        self.reader = fake.start()
        self.addCleanup(fake.stop)
        self.addCleanup(self.lab.close)

    def source(self, mode, stop):
        # Signal consumption only once the reader has processed the yielded frame.
        while not stop.is_set():
            try:
                value, done = self.messages.get(timeout=0.02)
            except queue.Empty:
                continue
            try:
                if isinstance(value, Exception):
                    raise value
                yield acquisition.demo_frame(value)
            finally:
                done.set()

    def send(self, value):
        done = threading.Event()
        self.messages.put((value, done))
        self.assertTrue(done.wait(2), "reader did not consume the test frame")

    def test_exclusive_recording_and_epoch(self):
        lab = self.lab
        lab.connect("device")
        with self.assertRaises(ValueError):
            lab.start("live", 0)  # No frame received.
        self.send(100)
        old = lab.state()
        self.assertNotIn("raw", old["frames"][0])
        self.assertNotIn("host", old["frames"][0])
        rec = lab.start("live", 0)
        with self.assertRaises(ValueError):
            lab.start("train", 0)
        with self.assertRaises(ValueError):
            lab.connect("demo")
        self.assertEqual(self.reader.call_count, 1)
        self.send(101)
        self.send(102)
        self.assertFalse(lab.library()["sessions"])
        newer = lab.state(old["epoch"], old["frames"][-1]["id"])
        self.assertEqual(len(newer["frames"]), 2)
        self.assertEqual(lab.finish()["status"], "ready")
        lab.connect("off")
        self.assertNotEqual(lab.state()["epoch"], old["epoch"])
        self.assertEqual(lab.state()["frames"], [])
        path = lab.data / rec["id"]
        with (path / "samples.csv").open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([float(r["time"]) for r in rows], [0, 0.02])
        original = acquisition.demo_frame(101)
        self.assertAlmostEqual(float(rows[0]["az"]), original["a"][2] * 9.80665)
        self.assertAlmostEqual(float(rows[0]["gy"]), math.radians(original["w"][1]))
        self.assertEqual(len((path / "frames.csv").read_text().splitlines()), 3)

    def test_auto_stop_at_requested_duration(self):
        self.lab.connect("device")
        self.send(0)
        self.lab.start("static", 1)
        for index in range(1, 53):
            self.send(index)
        (record,) = self.lab.library()["sessions"]
        self.assertEqual((record["duration"], record["count"]), (1, 51))
        self.assertEqual(record["status"], "ready")
        self.assertIsNone(self.lab.state()["recording"])

    def test_preview_is_not_recorded_and_demo_roles_restart(self):
        lab = self.lab
        lab.connect("demo")
        self.send(0)
        preview = lab.state()
        self.assertLess(preview["frames"][0]["t"], 0)
        self.assertEqual(preview["frames"][-1]["id"], 1)
        for role, expected in (
            ("live", "demo_preview"),
            ("static", "demo_static"),
            ("train", "demo"),
            ("test", "demo_test"),
        ):
            lab.start(role, 0)
            self.send(1)
            self.send(2)
            saved = lab.finish()
            self.assertEqual((saved["source"], saved["count"]), ("demo", 2))
            self.assertEqual(self.reader.call_args.args[0], expected)

    def test_idle_device_release_exempts_active_recording(self):
        lab = self.lab
        lab.connect("device")
        self.send(0)
        lab.start("live", 0)
        with lab.guard:
            lab.heartbeat -= 31
        self.send(1)
        self.send(2)
        self.assertEqual(lab.finish()["status"], "ready")
        self.send(3)
        lab.thread.join(2)
        self.assertEqual(lab.state()["source"], "off")
        self.assertIn("自动释放", lab.state()["error"])

    def test_open_failure_and_interruption(self):
        lab = self.lab
        lab.connect("device")
        self.send(RuntimeError("未找到设备"))
        lab.thread.join(2)
        self.assertEqual(lab.state()["source"], "off")
        self.assertIn("未找到设备", lab.state()["error"])
        lab.connect("device")
        self.send(10)
        self.assertFalse(lab.state()["error"])
        rec = lab.start("static", 0)
        self.send(11)
        self.send(12)
        self.send(ValueError("CRC 校验失败"))
        lab.thread.join(2)
        (saved,) = lab.library()["sessions"]
        self.assertEqual(saved["id"], rec["id"])
        self.assertEqual((saved["status"], saved["count"]), ("partial", 2))
        self.assertIn("CRC", saved["error"])
        with patch("bench.engine.noise") as noise, self.assertRaises(ValueError):
            lab.analyze({"kind": "noise", "static": rec["id"]})
        noise.assert_not_called()

    def test_trend_saves_report_without_retiming(self):
        rec = storage.ingest(
            self.lab.data,
            samples([0] + [0.025 + i * 0.02 for i in range(500)]),
            "static",
            "test",
        )
        report = self.lab.analyze({"kind": "drift", "static": rec["id"]})
        self.assertFalse(report["inputs"][0]["regular"])
        self.assertIsNone(report["result"]["delta_temp"])
        with ZipFile(self.lab.reports / report["id"] / "report.zip") as z:
            self.assertIn("trend.csv", z.namelist())
            self.assertIn("温度与六轴", z.read("report.md").decode())
            self.assertTrue(
                z.read("trend.csv").startswith(
                    b"time,temperature,ax,ay,az,gx,gy,gz,stable"
                )
            )
        self.assertEqual(len(self.lab.library()["reports"]), 1)

    def test_examples_and_duplicate_inputs(self):
        lab = self.lab
        ids = lab.examples()
        self.assertEqual(set(ids), {"static", "train", "test"})
        self.assertEqual(lab.examples(), ids)
        self.assertEqual(len(lab.library()["sessions"]), 3)
        first = storage.ingest(lab.data, samples([1, 2]), "train", "first")
        shifted = storage.ingest(lab.data, samples([5, 6]), "test", "shifted")
        with patch("bench.engine.fit") as fit:
            for second in (ids["test"], shifted["id"]):
                with self.assertRaises(ValueError):
                    lab.analyze({"kind": "fit", "train": first["id"], "test": second})
            fit.assert_not_called()

    def test_crop_is_opt_in_and_preserves_original_rows(self):
        lab = self.lab
        meta = storage.ingest(
            lab.data,
            samples([0] + [0.025 + i * 0.02 for i in range(64)]),
            "static",
            "uneven start",
        )
        self.assertFalse(meta["regular"])
        self.assertEqual(meta["best"], [1, 65])
        raw = lab.data / meta["id"] / "samples.csv"
        lines = raw.read_text().splitlines()
        params = {"kind": "noise", "static": meta["id"]}
        with patch(
            "bench.engine.noise", side_effect=RuntimeError("irregular")
        ) as noise:
            with self.assertRaisesRegex(RuntimeError, "irregular"):
                lab.analyze(params)
            self.assertEqual(noise.call_args.args[1], raw)
            self.assertEqual(list(lab.reports.iterdir()), [])
        with patch(
            "bench.engine.noise",
            return_value={"stats": [], "warnings": [], "allan": []},
        ):
            answer = lab.analyze(dict(params, crop=True))
        report = lab.reports / answer["id"]
        selected = (report / "selected.csv").read_text().splitlines()
        self.assertEqual(selected, lines[:1] + lines[2:])
        self.assertEqual(raw.read_text().splitlines(), lines)
        self.assertIn("64", answer["result"]["warnings"][0])
        with ZipFile(report / "report.zip") as archive:
            self.assertTrue(
                {"selected.csv", "report.md", "result.json"} <= set(archive.namelist())
            )
        short = storage.ingest(lab.data, samples(range(63)), "static", "short")
        with patch("bench.engine.noise") as noise, self.assertRaises(ValueError):
            lab.analyze(dict(params, static=short["id"], crop=True))
        noise.assert_not_called()


class HTTPTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        instance = server.serve(0, tmp.name)
        self.port = instance.server_port
        self.addCleanup(instance.server_close)
        self.addCleanup(instance.lab.close)
        thread = threading.Thread(
            target=instance.serve_forever, args=(0.01,), daemon=True
        )
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(instance.shutdown)

    def request(self, path, payload=None, **headers):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=3)
        try:
            if payload is None:
                conn.request("GET", path, headers=headers)
            else:
                headers.setdefault("Content-Type", "application/json")
                headers.setdefault("X-DevTool", "1")
                conn.request("POST", path, json.dumps(payload), headers)
            response = conn.getresponse()
            body = response.read()
            if response.headers.get_content_type() == "application/json":
                body = json.loads(body)
            return response.status, body
        finally:
            conn.close()

    def test_local_origin_and_request_contract(self):
        for headers in (
            {"Host": "other.invalid"},
            {"Origin": "http://other.invalid"},
            {"Content-Type": "text/plain"},
            {"X-DevTool": ""},
        ):
            with self.subTest(headers=headers):
                self.assertEqual(self.request("/api/import", {}, **headers)[0], 403)
        self.assertEqual(
            self.request("/api/state", Origin=f"http://127.0.0.1:{self.port}")[0], 200
        )
        self.assertEqual(self.request("/api/start", [1, 2])[0], 400)
        self.assertEqual(
            self.request("/api/start", {}, **{"Content-Length": "33554433"})[0], 400
        )

    def test_fixture_http_contract(self):
        code, layout = self.request("/api/fixture")
        self.assertEqual(code, 200)
        self.assertEqual(len(layout["normals"]), 26)
        self.assertEqual(layout["train"][:3], ["+Z", "13", "22"])
        self.assertEqual(layout["test"][:3], ["+Z", "9", "20"])
        self.assertEqual((layout["align"], layout["seconds"]), (5, 3))
        for name in (
            "fixture.js",
            "fixture.css",
            "fixture-view.js",
            "fixture-assembly.js",
            "fixture-assembly.css",
            "fixture-fit.png",
            "fixture-route.png",
            "fixture-closed.png",
            "fixture-exit.png",
        ):
            status, data = self.request("/" + name)
            self.assertEqual(status, 200, name)
            self.assertTrue(data)
        self.assertEqual(self.request("/fixture_tracking.py")[0], 404)
        self.assertEqual(self.request("/fixture/../server.py")[0], 404)
        self.assertEqual(self.request("/api/source", {"source": "demo"})[0], 200)
        for role, guided in (("static", True), ("test", "no")):
            self.assertEqual(
                self.request("/api/start", {"role": role, "guided": guided})[0], 400
            )
        status, rec = self.request("/api/start", {"role": "test", "guided": True})
        self.assertEqual(status, 200)
        self.assertEqual(rec["source"], "demo")
        self.assertEqual(rec["guide"]["done"], 0)
        state = self.request("/api/state")[1]
        self.assertIn("face", state["orientation"])
        self.assertIn("guide", state["recording"])
        self.assertEqual(self.request("/api/stop", {})[1]["guide"]["done"], 0)

    def test_csv_import_and_download_boundaries(self):
        post = {"role": "static", "name": "测试"}
        for text in (
            "time,az\n1,0\n",
            samples([1]),
            samples([0, 0]),
            samples([1, 0]),
            samples([0, "NaN"]),
            samples([0, "inf"]),
        ):
            with self.subTest(text=text):
                self.assertEqual(
                    self.request("/api/import", dict(post, csv=text))[0], 400
                )
        self.assertEqual(self.request("/api/library")[1]["sessions"], [])
        status, meta = self.request(
            "/api/import", dict(post, csv="\ufeff" + samples([0, 0.02]))
        )
        self.assertEqual(status, 200)
        self.assertEqual(meta["count"], 2)
        uid = meta["id"]
        status, content = self.request(f"/download/record/{uid}/samples.csv")
        self.assertEqual(status, 200)
        self.assertTrue(content.startswith(b"time,ax,ay,az,gx,gy,gz\n"))
        for path in (
            f"/download/record/{uid}/meta.json",
            "/download/record/../samples.csv",
            f"/download/report/{uid}/report.zip",
            "/download/record/%2e%2e/samples.csv",
            "/server.py",
        ):
            with self.subTest(path=path):
                self.assertIn(self.request(path)[0], (400, 404))
