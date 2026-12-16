"""Exercise the real C++ tools and verify held-out data never determines profiles."""

import csv
import json
import math
import shutil
import statistics
import tempfile
import unittest
from pathlib import Path

import analysis_engine as engine


class EngineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        space = tempfile.TemporaryDirectory()
        cls.addClassCleanup(space.cleanup)
        cls.root = Path(space.name)
        cls.cache = cls.root / "cache"
        cls.train = cls.root / "train.csv"
        cls.test = cls.root / "test.csv"
        cls.static = cls.root / "static.csv"
        engine.examples(cls.root)
        engine.build(cls.cache)

    def setUp(self):
        self.out = self.root / self._testMethodName
        self.out.mkdir()

    def test_static_and_independent_allan(self):
        result = engine.noise(self.cache, self.static, self.out)
        json.dumps(result, allow_nan=False)
        self.assertEqual(
            [x["axis"] for x in result["stats"]], ["ax", "ay", "az", "gx", "gy", "gz"]
        )
        with self.static.open() as stream:
            ax = [float(row["ax"]) for row in csv.DictReader(stream)]
        self.assertAlmostEqual(result["stats"][0]["stddev"], statistics.stdev(ax))
        for level in result["allan"]:
            n = round(level["tau_s"] * 50)
            self.assertEqual(level["windows"], len(ax) - 2 * n + 1)
            # Direct overlapping means, independent of the C++ prefix sums.
            avg = [sum(ax[i : i + n]) / n for i in range(len(ax) - n + 1)]
            expected = math.sqrt(
                statistics.mean((x - y) ** 2 for x, y in zip(avg, avg[n:])) / 2
            )
            self.assertAlmostEqual(level["ax"], expected, places=10)

    def test_does_not_trim_or_retime(self):
        data = self.static.read_text().splitlines()
        data[1] = "-0.005," + data[1].split(",", 1)[1]
        path = self.out / "uneven.csv"
        path.write_text("\n".join(data))
        original = path.read_bytes()
        with self.assertRaisesRegex(engine.AnalysisError, "±1%.*regular sampling"):
            engine.noise(self.cache, path, self.out)
        self.assertEqual(path.read_bytes(), original)
        self.assertFalse((self.out / "allan.csv").exists())

    def test_constant_output_and_temperature_warning(self):
        path = self.out / "constant.csv"
        path.write_text(
            "time,ax,ay,az,gx,gy,gz,temperature\n"
            + "".join(f"{i / 50},0,0,9.81,0,0,0,{20 + i / 32}\n" for i in range(64))
        )
        result = engine.noise(self.cache, path, self.out)
        self.assertIn("温差", str(result["warnings"]))
        self.assertIn("输出恒定", str(result["warnings"]))
        for s in result["stats"]:
            self.assertIsNone(s["short_slope"])
            self.assertIsNone(s["white_walk"])

    def test_motion_rejected_as_static(self):
        with self.assertRaisesRegex(engine.AnalysisError, "检测到运动"):
            engine.noise(self.cache, self.test, self.out)

    def test_output_never_overwrites_source(self):
        source = self.out / "allan.csv"
        shutil.copyfile(self.static, source)
        with self.assertRaisesRegex(engine.AnalysisError, "已存在"):
            engine.noise(self.cache, source, self.out)
        self.assertEqual(source.read_bytes(), self.static.read_bytes())

    def test_same_file_or_copy_rejected(self):
        with self.assertRaisesRegex(engine.AnalysisError, "相同"):
            engine.fit(self.cache, self.train, self.train, self.out)
        copy = self.out / "copy.csv"
        shutil.copyfile(self.train, copy)
        with self.assertRaisesRegex(engine.AnalysisError, "相同"):
            engine.fit(self.cache, self.train, copy, self.out)

    def test_one_orientation_rejected(self):
        with self.assertRaisesRegex(engine.AnalysisError, "12.*need >=12 static means"):
            engine.fit(self.cache, self.static, self.test, self.out)

    def test_holdout_changes_metrics_not_profiles(self):
        result = engine.fit(self.cache, self.train, self.test, self.out)
        json.dumps(result, allow_nan=False)
        self.assertEqual((result["train_rests"], result["test_rests"]), (24, 10))
        self.assertLess(result["accel"]["test"]["corrected"], 0.005)
        self.assertLess(result["gyro"]["test"]["corrected"], 0.1)
        self.assertLess(
            result["gyro"]["test"]["corrected"], result["gyro"]["test"]["bias"]
        )
        self.assertEqual(result["warnings"], [])
        changed = self.out / "other.csv"
        with self.test.open() as original, (self.out / "corrected.csv").open() as fixed:
            src, corrected = list(csv.reader(original)), list(csv.reader(fixed))
        self.assertEqual(len(src), len(corrected))
        with changed.open("w", newline="") as dest:
            writer = csv.writer(dest)
            writer.writerow(src[0])
            for row, final in zip(src[1:], corrected[1:]):
                self.assertEqual(float(row[0]), float(final[0]))
                self.assertEqual(float(row[7]), float(final[7]))
                row[4] = str(float(row[4]) + 0.007)
                writer.writerow(row)
        out2 = self.out / "second"
        out2.mkdir()
        other = engine.fit(self.cache, self.train, changed, out2)
        self.assertGreater(
            other["gyro"]["test"]["corrected"], result["gyro"]["test"]["corrected"]
        )
        for filename in ("accel_profile.csv", "gyro_profile.csv"):
            self.assertEqual(
                (self.out / filename).read_bytes(), (out2 / filename).read_bytes()
            )


if __name__ == "__main__":
    unittest.main()
