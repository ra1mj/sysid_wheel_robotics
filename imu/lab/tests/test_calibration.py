"""The same offline workflow as the web panel. No USB calls or user data."""

import csv
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from zipfile import ZipFile

import acquisition
import bench
import calibration
import storage


class ExperimentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.lab = bench.Bench(tmp.name)
        cls.addClassCleanup(cls.lab.close)
        with patch("acquisition._hardware", side_effect=AssertionError):
            cls.ids = cls.lab.examples(nine_axis=True)
        cls.train = cls.lab.data / cls.ids["train"]
        cls.test = cls.lab.data / cls.ids["test"]

    def analyze(self, methods, **params):
        return self.lab.analyze(
            {"kind": "calibration", "methods": methods, **self.ids, **params}
        )

    def test_all_methods_and_export(self):
        self.assertEqual(self.ids, self.lab.examples(nine_axis=True))
        self.assertNotEqual(self.ids["test"], self.lab.examples()["test"])
        files = [
            d / file
            for d in (self.train, self.test)
            for file in ("samples.csv", "frames.csv")
        ]
        originals = [p.read_bytes() for p in files]
        result = self.analyze(list(calibration.NAMES))
        self.assertTrue(result["sim"])
        data = result["result"]
        self.assertFalse(data["errors"])
        self.assertEqual((data["train_rests"], data["test_rests"]), (24, 10))
        self.assertEqual(data["six"]["raw"], data["ellipsoid"]["raw"])
        for key in calibration.NAMES:
            self.assertLess(data[key]["corrected"], data[key]["raw"])
        self.assertLess(data["gyro"]["corrected"], data["gyro"]["bias_only"])
        self.assertLess(data["mag"]["corrected"], data["mag"]["sphere"])
        for expected, actual in zip([600, -400, 300], data["mag"]["bias"]):
            self.assertAlmostEqual(actual, expected, delta=3)
        report = self.lab.reports / result["id"]
        with ZipFile(report / "report.zip") as z:
            self.assertIsNone(z.testzip())
            self.assertEqual(json.loads(z.read("result.json")), result)
            self.assertIn("只用于验证软件流程", z.read("report.md").decode())
            rows = list(csv.DictReader(io.StringIO(z.read("comparison.csv").decode())))
            self.assertEqual([r["method"] for r in rows], list(calibration.NAMES))
            for r in rows:
                k = r["method"]
                self.assertEqual(float(r["corrected_rmse"]), data[k]["corrected"])
                self.assertIn(f"{k}_profile.csv", z.namelist())
                self.assertIn(f"{k}_corrected.csv", z.namelist())
        self.assertEqual(originals, [p.read_bytes() for p in files])

    def test_only_magnetometer_does_not_invoke_cpp(self):
        with patch("analysis_engine.build", side_effect=AssertionError):
            d = self.analyze(["mag"])["result"]
        self.assertEqual(d["methods"], ["mag"])
        self.assertNotIn("gyro", d)

    def test_incomplete_magnetic_data_keeps_inertial_results(self):
        with tempfile.TemporaryDirectory() as d:
            test = Path(d) / "test"
            test.mkdir()
            (test / "samples.csv").write_bytes((self.test / "samples.csv").read_bytes())
            out = Path(d) / "out"
            out.mkdir()
            data = calibration.compare(
                self.lab.cache,
                self.train / "samples.csv",
                test / "samples.csv",
                out,
                ["six", "mag"],
            )
            self.assertIn("磁场", data["errors"]["mag"])
            self.assertIn("six", data)
            self.assertFalse((out / "mag_profile.csv").exists())

    def test_failed_analysis_never_publishes(self):
        before = set(self.lab.reports.iterdir())
        for methods in ([], None, ["six", "six"], ["invalid"], [[]]):
            with self.assertRaises(ValueError):
                self.analyze(methods)
        with self.assertRaises(ValueError):
            self.analyze(["mag"], test=self.ids["train"])
        copy = storage.ingest(
            self.lab.data, (self.train / "frames.csv").read_text(), "test", "copy"
        )
        self.assertEqual(copy["source"], "demo")
        with self.assertRaisesRegex(ValueError, "相同"):
            self.analyze(["mag"], test=copy["id"])
        si = storage.ingest(
            self.lab.data, (self.test / "samples.csv").read_text(), "test", "si"
        )
        with self.assertRaisesRegex(ValueError, "混用"):
            self.analyze(["six"], test=si["id"])
        self.assertEqual(before, set(self.lab.reports.iterdir()))

    def test_full_frame_import_rechecks_crc_and_values(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            rec = storage.Recording(root, "test", "device", 0)
            for i in range(2):
                packet = bytearray.fromhex(
                    "50 03 22 00 00 00 00 3b 02 03 d4 04 00 fe 00 08 00 40 00 e0 00 "
                    "00 00 00 03 ff f9 00 64 40 00 c0 00 20 00 09 5f 6f a3"
                )
                packet[9:11] = (i * 20).to_bytes(2, "big")
                packet[-2:] = acquisition._crc16(packet[:-2]).to_bytes(2, "little")
                _, f = acquisition._decode(packet)
                rec.add(dict(f, t=i / 50, host=1 + i / 50, rtt=2))
            rec.finish()
            raw = (rec.folder / "frames.csv").read_text()
            x = storage.ingest(root, raw, "test", "external")
            self.assertTrue(x["magnetic"])
            self.assertEqual(x["source"], "import")
            self.assertEqual(
                (root / x["id"] / "samples.csv").read_bytes(),
                (rec.folder / "samples.csv").read_bytes(),
            )
            for bad in (
                raw.replace("0.5,", "0.4,", 1),
                raw.replace("500322", "500323", 1),
                raw.replace("0.02,", "0.03,", 1),
            ):
                self.assertNotEqual(bad, raw)
                with self.assertRaisesRegex(ValueError, "回包|响应|CRC"):
                    storage.ingest(root, bad, "test", "corrupt")
            self.assertEqual(len(list(root.iterdir())), 2)
