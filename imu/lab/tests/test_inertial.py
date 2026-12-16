"""Cross-check measured gains, withheld errors and independent method failures."""

import csv
import json
import math
import statistics
import tempfile
import unittest
from pathlib import Path

import acquisition
import inertial
from storage import HEADER, G


def _demo(path, source, count):
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow([*HEADER, "temperature"])
        for i in range(count * 240):
            f = acquisition.demo_frame(i, source)
            writer.writerow(
                [
                    f["t"],
                    *(x * G for x in f["a"]),
                    *map(math.radians, f["w"]),
                    f["temp"],
                ]
            )


def _copy(source, path, transform):
    with source.open() as src, path.open("w", newline="") as dest:
        rows, writer = csv.reader(src), csv.writer(dest, lineterminator="\n")
        writer.writerow(next(rows))
        for i, row in enumerate(rows):
            writer.writerow(transform(i, list(map(float, row))))
    return path


class InertialTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        space = tempfile.TemporaryDirectory()
        cls.addClassCleanup(space.cleanup)
        cls.root = Path(space.name)
        cls.train = cls.root / "train.csv"
        cls.test = cls.root / "test.csv"
        _demo(cls.train, "demo", 24)
        _demo(cls.test, "demo_test", 10)

    def setUp(self):
        self.base = self.root / self._testMethodName
        self.base.mkdir()

    def compare(self, train=None, test=None, methods=None, out="results"):
        result = inertial.analyze(
            self.root / "cache",
            train or self.train,
            test or self.test,
            self.base / out,
            methods or ["six", "ellipsoid", "gyro"],
        )
        json.dumps(result, allow_nan=False)
        return result

    def test_recover_known_gains_on_same_held_out_segments(self):
        r = self.compare()
        self.assertEqual(r["errors"], {})
        self.assertEqual((r["train_rests"], r["test_rests"]), (24, 10))
        self.assertEqual(list(r["faces"].values()), [1] * 6)
        self.assertEqual(r["six"]["raw"], r["ellipsoid"]["raw"])
        for key in ("six", "ellipsoid"):
            for target, actual in zip((0.006, -0.009, 0.004), r[key]["bias"]):
                self.assertAlmostEqual(actual, G * target, delta=0.001)
            self.assertLess(r[key]["corrected"], 0.002)
        for k, gain in enumerate((1.012, 0.992, 1.004)):
            self.assertAlmostEqual(r["six"]["scale"][k], gain, delta=0.0002)
            self.assertAlmostEqual(
                r["ellipsoid"]["matrix"][k][k], 1 / gain, delta=0.0002
            )
        gyro = r["gyro"]
        self.assertEqual(gyro["accel_method"], "ellipsoid")
        self.assertLess(gyro["corrected"], gyro["bias_only"])
        self.assertLess(gyro["corrected"], 0.05)
        for target, actual in zip((0.985, 1.022, 0.98), gyro["scale"]):
            self.assertAlmostEqual(actual, target, delta=0.001)
        for target, actual in zip((0.15, -0.09, 0.12), gyro["bias"]):
            self.assertAlmostEqual(math.degrees(actual), target, delta=0.002)
        dest = self.base / "results"
        with (dest / "accel_validation.csv").open() as f:
            residuals = list(csv.DictReader(f))
        self.assertEqual(len(residuals), 10)
        with (dest / "test_means.csv").open() as f:
            means = list(csv.DictReader(f))
        for row, mean in zip(residuals, means, strict=True):
            self.assertEqual(float(row["time"]), float(mean["time"]))
            norm = math.hypot(*(float(mean[k]) for k in ("ax", "ay", "az")))
            self.assertAlmostEqual(norm - G, float(row["raw_norm_error_m_s2"]))
        for key in ("six", "ellipsoid"):
            sq = [float(s[key + "_norm_error_m_s2"]) ** 2 for s in residuals]
            self.assertAlmostEqual(math.sqrt(statistics.mean(sq)), r[key]["corrected"])
        for key in ("six", "ellipsoid", "gyro"):
            with self.test.open() as src, (dest / (key + "_corrected.csv")).open() as f:
                for a, b in zip(csv.DictReader(src), csv.DictReader(f), strict=True):
                    self.assertEqual(float(a["time"]), float(b["time"]))
                    self.assertEqual(float(a["temperature"]), float(b["temperature"]))

    def test_changed_holdout_cannot_change_params_or_model_selection(self):
        def perturb(_, row):
            row[1] += 0.04
            row[5] -= 0.005
            return row

        changed = _copy(self.test, self.base / "other.csv", perturb)
        original = self.compare()
        other = self.compare(test=changed, out="second")
        for key in ("six", "ellipsoid", "gyro"):
            name = key + "_profile.csv"
            self.assertEqual(
                (self.base / "results" / name).read_bytes(),
                (self.base / "second" / name).read_bytes(),
            )
            self.assertGreater(other[key]["corrected"], original[key]["corrected"])

    def test_report_degradation_when_validation_data_already_corrected(self):
        def remove_bias_and_gain(_, row):
            for k, (gain, bias) in enumerate(
                zip((1.012, 0.992, 1.004), (0.006, -0.009, 0.004)), 1
            ):
                row[k] = (row[k] - G * bias) / gain
            return row

        clean = _copy(self.test, self.base / "clean.csv", remove_bias_and_gain)
        report = self.compare(test=clean, methods=["six", "ellipsoid"])
        for key in ("six", "ellipsoid"):
            self.assertGreater(report[key]["corrected"], report[key]["raw"])
            self.assertTrue(report[key]["warnings"])

    def test_only_six_and_gyro_survive_insufficient_ellipsoid_coverage(self):
        small = self.base / "small.csv"
        _demo(small, "demo", 9)
        r = self.compare(train=small)
        self.assertEqual(list(r["errors"]), ["ellipsoid"])
        self.assertIn("12", r["errors"]["ellipsoid"])
        self.assertIn("six", r)
        self.assertEqual(r["gyro"]["accel_method"], "six")
        self.assertFalse((self.base / "results" / "ellipsoid_profile.csv").exists())
        only = self.compare(train=small, methods=["gyro"], out="only")
        self.assertNotIn("six", only)
        self.assertNotIn("ellipsoid", only)
        self.assertEqual(only["gyro"], r["gyro"])
        self.assertTrue((self.base / "only" / "six_profile.csv").is_file())

    def test_missing_face_does_not_block_other_methods(self):
        # Drop the sole +Z pose, keeping a continuous oblique-rich training log.
        cut = self.base / "trim.csv"
        rows = self.train.read_text().splitlines(keepends=True)
        cut.write_text(rows[0] + "".join(rows[241:]))
        r = self.compare(train=cut)
        self.assertIn("+Z", r["errors"]["six"])
        self.assertIn("ellipsoid", r)
        self.assertIn("gyro", r)
        self.assertNotIn("six", r)
        self.assertFalse((self.base / "results" / "six_profile.csv").exists())

    def test_near_face_excludes_a_tilted_pose(self):
        def pose(degrees):
            angle = math.radians(degrees)
            return 0, 0, G * math.sin(angle), G * math.cos(angle)

        groups = inertial._faces([pose(4.9), pose(5.1), pose(173), pose(179)])
        self.assertEqual(len(groups["+Z"]), 1)
        self.assertEqual(len(groups["-Z"]), 1)

    def test_true_gap_only_blocks_gyro(self):
        def gap(i, row):
            if i >= 400:
                row[0] += 0.02
            return row

        changed = _copy(self.train, self.base / "missing.csv", gap)
        r = self.compare(train=changed)
        self.assertIn("six", r)
        self.assertIn("ellipsoid", r)
        self.assertIn("gyro", r["errors"])
        self.assertNotIn("gyro", r)
        self.assertFalse((self.base / "results" / "gyro_profile.csv").exists())

    def test_validation_requires_independent_and_diverse_directions(self):
        copy = _copy(
            self.train, self.base / "copy.csv", lambda _, r: [r[0] + 5, *r[1:7], 12]
        )
        with self.assertRaisesRegex(ValueError, "相同"):
            self.compare(test=copy)
        limited = self.base / "test.csv"
        _demo(limited, "demo_test", 2)
        with self.assertRaisesRegex(ValueError, "至少需要 3"):
            self.compare(test=limited)

    def test_export_never_overwrites_earlier_profile(self):
        out = self.base / "results"
        out.mkdir()
        old = out / "six_profile.csv"
        old.write_text("original")
        with self.assertRaisesRegex(ValueError, "已存在"):
            self.compare(methods=["six"])
        self.assertEqual(old.read_text(), "original")
        self.assertEqual(list(out.iterdir()), [old])


if __name__ == "__main__":
    unittest.main()
