"""Check recovery, held-out scoring and failure modes of magnetic analysis."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

import magnetic

BIAS = np.array([520, -640, 290])
SOFT = np.array([[1.17, 0.04, -0.02], [0.04, 0.9, 0.07], [-0.02, 0.07, 1.06]])
FIELD = 5000


def samples(seed, count):
    rng = np.random.default_rng(seed)
    v = rng.normal(size=(count, 3))
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    return np.rint((FIELD * v) @ SOFT + BIAS + rng.normal(0, 7, size=v.shape))


def write(folder, vectors):
    folder.mkdir(exist_ok=True)
    with (folder / "frames.csv").open("w", newline="") as dest:
        writer = csv.writer(dest)
        writer.writerow(["time", "mx_raw", "my_raw", "mz_raw", "other_field"])
        for i, row in enumerate(vectors):
            writer.writerow([i / 50 + (i % 3) * 0.001, *row, "x"])


class MagneticTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.train = self.root / "train"
        self.test = self.root / "test"
        self.out = self.root / "out"
        self.out.mkdir()
        self.a, self.b = samples(47, 960), samples(83, 530)
        write(self.train, self.a)
        write(self.test, self.b)

    def run_fit(self):
        return magnetic.analyze(self.train, self.test, self.out)

    def test_spd_parameters_and_csv_witness(self):
        result = self.run_fit()
        json.dumps(result, allow_nan=False)
        self.assertEqual(result["train_count"], len(self.a))
        self.assertEqual(result["test_count"], len(self.b))
        self.assertEqual(result["train_coverage"], 6)
        self.assertEqual(result["test_coverage"], 6)
        self.assertEqual(len(result["points"]), 480)
        self.assertFalse(result["warnings"])
        matrix = np.asarray(result["matrix"])
        np.testing.assert_allclose(matrix, matrix.T, atol=1e-12)
        self.assertGreater(np.linalg.eigvalsh(matrix).min(), 0)
        np.testing.assert_allclose(matrix * FIELD @ SOFT, np.eye(3), atol=0.001)
        np.testing.assert_allclose(result["bias"], BIAS, atol=2)
        self.assertLess(result["corrected"], 0.2)
        self.assertLess(result["corrected"], result["sphere"])
        self.assertLess(result["sphere"], result["raw"])

        # Reproduce each validation metric using only exported parameters.
        p = np.loadtxt(
            self.out / "mag_profile.csv", skiprows=1, delimiter=",", usecols=range(1, 8)
        )
        v = np.loadtxt(self.out / "mag_corrected.csv", skiprows=1, delimiter=",")
        self.assertEqual(len(v), len(self.b))
        np.testing.assert_array_equal(v[:, 1:4], self.b)
        np.testing.assert_array_equal(
            v[:, 0], [i / 50 + (i % 3) * 0.001 for i in range(len(self.b))]
        )
        raw = self.b / p[0, 6]
        sphere = (self.b - p[:, 4]) / p[0, 5]
        corrected = (self.b - p[:, 0]) @ p[:, 1:4].T
        np.testing.assert_allclose(v[:, 4:7], corrected)
        np.testing.assert_allclose(result["points"][-1]["raw"], raw[-1])
        np.testing.assert_allclose(result["points"][0]["corrected"], corrected[0])
        for i, (key, data) in enumerate(
            [("raw", raw), ("sphere", sphere), ("corrected", corrected)]
        ):
            radii = np.linalg.norm(data, axis=1)
            np.testing.assert_allclose(v[:, 7 + i], radii)
            self.assertAlmostEqual(
                result[key], 100 * np.sqrt(np.mean((radii - 1) ** 2))
            )

    def test_validation_does_not_set_reference_field(self):
        before = self.run_fit()
        # Another environment has a 15% larger field. Its own mean cannot
        # be used to normalize away the change.
        alt = self.root / "alt"
        alt.mkdir()
        write(self.test, BIAS + 1.15 * (self.b - BIAS))
        after = magnetic.analyze(self.train, self.test, alt)
        self.assertAlmostEqual(after["corrected"], 15.0, delta=0.2)
        self.assertIn("5%", str(after["warnings"]))
        self.assertEqual(before["train_corrected"], after["train_corrected"])
        self.assertEqual(
            (self.out / "mag_profile.csv").read_bytes(),
            (alt / "mag_profile.csv").read_bytes(),
        )

    def test_sparse_spikes_remain_in_metrics(self):
        self.a[:3] *= 3
        write(self.train, self.a)
        result = self.run_fit()
        self.assertLess(result["corrected"], 0.2)
        self.assertGreater(result["train_corrected"], 8)
        self.assertIn("3 帧", str(result["warnings"]))

    def test_same_samples_or_reversed_copy_rejected(self):
        for v in (self.a, self.a[::-1]):
            write(self.test, v)
            with self.assertRaisesRegex(ValueError, "相同"):
                self.run_fit()
        self.assertEqual(list(self.out.iterdir()), [])

    def test_low_rank_and_inconsistent_field_rejected(self):
        angle = np.linspace(0, np.pi * 2, 480)
        plane = np.column_stack([np.cos(angle), np.sin(angle), np.zeros(len(angle))])
        for data in [
            np.tile([1, 2, 3], (300, 1)),
            BIAS + FIELD * plane @ SOFT,
            BIAS + FIELD * np.repeat(np.vstack([np.eye(3), -np.eye(3)]), 70, axis=0),
            self.a * np.linspace(0.6, 1.3, len(self.a))[:, None],
        ]:
            write(self.train, data)
            with self.assertRaises(ValueError):
                self.run_fit()
        self.assertEqual(list(self.out.iterdir()), [])

    def test_no_hemisphere_only_or_static_validation(self):
        write(self.train, self.a[self.a[:, 2] > BIAS[2]])
        with self.assertRaisesRegex(ValueError, "方向覆盖"):
            self.run_fit()
        write(self.train, self.a)
        write(self.test, np.tile(self.b[0], (70, 1)))
        with self.assertRaisesRegex(ValueError, "验证方向"):
            self.run_fit()

    def test_bad_input(self):
        for value in (np.nan, np.inf, -32768, 32767):
            self.b[3, 0] = value
            write(self.test, self.b)
            with self.assertRaises(ValueError):
                self.run_fit()
        write(self.test, self.a[:59])
        with self.assertRaisesRegex(ValueError, "60 帧"):
            self.run_fit()
        file = self.test / "frames.csv"
        file.write_text("time,mx_raw,my_raw,mz_raw\n1,2,3,4\n1,2,3,4\n")
        with self.assertRaisesRegex(ValueError, "时间戳"):
            self.run_fit()
        file.write_text("time,ax,ay,az\n1,2,3,4\n")
        with self.assertRaisesRegex(ValueError, "缺少"):
            self.run_fit()
        file.unlink()
        with self.assertRaisesRegex(ValueError, "缺少"):
            self.run_fit()

    def test_export_cannot_overwrite(self):
        file = self.out / "mag_corrected.csv"
        file.write_text("keep")
        with self.assertRaisesRegex(ValueError, "已存在"):
            self.run_fit()
        self.assertEqual(file.read_text(), "keep")
        self.assertFalse((self.out / "mag_profile.csv").exists())


if __name__ == "__main__":
    unittest.main()
