"""Fixture matching, guide progress and recording tests with no serial hardware."""

import ast
import csv
import math
import tempfile
import threading
import unittest
from itertools import pairwise
from pathlib import Path
from unittest.mock import patch

import acquisition
import bench
import storage
from fixture_tracking import CHECK, NORMALS, TRAIN, Orientation, Progress


def tilt(degrees):
    angle = math.radians(degrees)
    return math.sin(angle), 0, math.cos(angle)


class PoseTests(unittest.TestCase):
    def setUp(self):
        self.pose = Orientation()
        self.progress = Progress("train")
        self.clock = 0

    def feed(self, a=(0, 0, 1), w=(0, 0, 0), count=1):
        for _ in range(count):
            t = self.clock / 50
            self.pose.add({"t": t, "a": a, "w": w})
            self.progress.add(self.pose, t)
            self.clock += 1

    def test_physical_routes_and_upward_labels(self):
        # The lab must run even on machines without a CAD environment.
        build = Path(__file__).resolve().parents[1] / "fixture" / "build.py"
        constants = {
            stmt.targets[0].id: ast.literal_eval(stmt.value)
            for stmt in ast.parse(build.read_text()).body
            if isinstance(stmt, ast.Assign)
            and isinstance(stmt.targets[0], ast.Name)
            and stmt.targets[0].id in {"TRAIN", "CHECK"}
        }
        for name, order in [("TRAIN", TRAIN), ("CHECK", CHECK)]:
            self.assertEqual(list(order), constants[name])
            for f, g in pairwise(order):
                dot = sum(a * b for a, b in zip(NORMALS[f], NORMALS[g]))
                self.assertTrue(math.sqrt(0.5) - 1e-9 <= dot <= math.sqrt(2 / 3) + 1e-9)
        self.assertEqual(len(TRAIN), 24)
        self.assertEqual(len(set(CHECK)), 10)
        self.assertEqual(set(NORMALS) - {"A", "B"}, set(TRAIN))
        self.assertEqual(len(set(NORMALS.values())), 26)
        expected = {
            "+Z": (0, 0, 1),
            "7": (0, 1, 1),
            "13": (-1, 0, 1),
            "16": (1, -1, 0),
            "19": (1, 1, -1),
            "24": (-1, -1, 1),
            "A": (1, 1, 1),
            "B": (-1, -1, -1),
        }
        for label, vector in expected.items():
            self.assertEqual(
                NORMALS[label], tuple(v / math.hypot(*vector) for v in vector)
            )
        for label, normal in NORMALS.items():
            self.feed(normal, count=7)
            self.assertEqual(self.pose.info()["face"], label)
            self.assertLess(self.pose.info()["angle"], 0.001)

    def test_debounce_alignment_threshold_and_reset(self):
        self.feed(tilt(10), count=6)
        self.assertIsNone(self.pose.info()["face"])
        self.feed(tilt(10), count=155)
        self.assertEqual(self.pose.face, "+Z")
        self.assertAlmostEqual(self.pose.angle, 10)
        self.assertEqual(self.progress.hold, 0)
        self.feed(tilt(10.01), count=160)
        self.assertIsNone(self.pose.face)
        self.feed(tilt(5), count=145)
        self.assertAlmostEqual(self.progress.hold, 2.88)
        self.feed(tilt(5.01))
        self.assertEqual(self.progress.hold, 0)
        self.feed(tilt(5), count=150)
        self.assertEqual(self.progress.done, 0)
        self.feed(tilt(5))
        self.assertEqual(self.progress.info(), {"done": 1, "hold": 0})

    def test_stationary_time_cannot_cross_movement_or_gaps(self):
        for sample in [
            {"w": (0, 0, 2.6)},
            {"a": (0, 0, 1.08)},
            {"a": tilt(2)},
            {"a": (0, 0, 0)},
            {"a": (math.nan, 0, 0)},
        ]:
            self.feed(count=145)
            self.feed(**sample)
            self.assertIsNone(self.pose.face)
            self.assertEqual(self.progress.info(), {"done": 0, "hold": 0})
        self.feed(count=150)
        self.clock += 4  # 100 ms since the last frame
        self.feed()
        self.assertEqual(self.progress.info(), {"done": 0, "hold": 0})
        self.feed(count=150)
        self.assertEqual(self.progress.done, 1)

    def test_wrong_reserved_and_repeated_faces_do_not_advance(self):
        for label in ("A", "B", "13", "-Z"):
            self.feed(NORMALS[label], count=170)
            self.assertEqual(self.pose.face, label)
            self.assertEqual(self.progress.done, 0)
        self.feed(count=400)
        self.assertEqual(self.progress.done, 1)
        self.feed(NORMALS["22"], count=200)
        self.assertEqual(self.progress.done, 1)
        self.feed(NORMALS["13"], count=151)
        self.assertEqual(self.progress.done, 2)


class RecordingTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.lab = bench.Bench(tmp.name)
        self.addCleanup(self.lab.close)

    def test_completed_demo_routes_persist_and_keep_motion(self):
        for role, route in (("train", TRAIN), ("test", CHECK)):
            rec = storage.Recording(self.lab.data, role, "demo", 0, guided=True)
            completed = []
            for index in range(len(route) * 240):
                frame = acquisition.demo_frame(index, f"demo_guide_{role}")
                rec.add(frame)
                if rec.progress.done > len(completed):
                    completed.append(rec.orientation.face)
            result = rec.finish()
            self.assertEqual(completed, list(route))
            self.assertEqual(result["guide"], {"done": len(route), "hold": 0})
            self.assertEqual(storage.lookup(self.lab.data, result["id"])[1], result)
            with (rec.folder / "samples.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), len(route) * 240)
            self.assertTrue(any(abs(float(r["gx"])) > 0.02 for r in rows))

    def test_validation_and_mode_isolation(self):
        for role, value in [
            ("static", True),
            ("live", True),
            ("train", "false"),
            ("test", 1),
            ("train", None),
            ("test", []),
        ]:
            with self.assertRaisesRegex(ValueError, "夹具"):
                self.lab.start(role, 0, guided=value)
        for role in ("train", "test"):
            with self.assertRaises(ValueError):
                self.lab.connect(f"demo_guide_{role}")
        self.assertFalse(self.lab.library()["sessions"])

    def test_preview_polling_and_disconnect_do_not_credit_steps(self):
        ready = threading.Event()
        resume = threading.Event()
        observed = threading.Event()

        def stream(mode, stop):
            for i in range(200):
                yield acquisition.demo_frame(i, "demo_static")
            ready.set()
            if not resume.wait(2):
                return
            for i in range(200, 251):
                yield acquisition.demo_frame(i, "demo_static")
            observed.set()
            stop.wait(2)

        lab = self.lab
        with patch("acquisition.stream", side_effect=stream):
            lab.connect("device")
            self.assertTrue(ready.wait(2))
            self.assertEqual(lab.state()["orientation"]["face"], "+Z")
            rec = lab.start("train", 0, guided=True)
            self.assertEqual(rec["guide"], {"done": 0, "hold": 0})
            resume.set()
            self.assertTrue(observed.wait(2))
            for _ in range(4):
                status = lab.state()
                self.assertEqual(status["recording"]["guide"], {"done": 0, "hold": 1})
            self.assertEqual(lab.finish()["guide"], {"done": 0, "hold": 1})
            self.assertNotIn("guide", lab.start("train", 0))
            self.assertNotIn("guide", lab.finish())
            lab.connect("off")
            self.assertEqual(
                lab.state()["orientation"], {"face": None, "angle": None, "still": 0}
            )

    def test_guided_demo_starts_appropriate_role(self):
        def stream(mode, stop):
            stop.wait(2)
            yield from ()

        with patch("acquisition.stream", side_effect=stream) as reader:
            self.lab.connect("demo")
            for role in ("train", "test"):
                rec = self.lab.start(role, 0, guided=True)
                self.assertEqual(rec["source"], "demo")
                self.assertEqual(rec["guide"]["done"], 0)
                self.lab.finish()
                self.lab.connect("off")
                self.assertEqual(reader.call_args.args[0], f"demo_guide_{role}")
                self.lab.connect("demo")
