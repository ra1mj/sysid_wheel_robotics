"""Check gyro timing boundaries through the compiled SysID commands."""

import csv
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import analysis_engine as engine


class TimingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        space = tempfile.TemporaryDirectory()
        cls.addClassCleanup(space.cleanup)
        cls.root = Path(space.name)
        cls.cache = cls.root / "cache"
        engine.examples(cls.root)
        source = engine._SOURCE / "imu" / "self.cpp"
        original = source.read_bytes()
        engine.build(cls.cache)
        if source.read_bytes() != original:
            raise AssertionError("Build modified the upstream source")
        cls.tools = engine._cache_dir(cls.cache)

    def test_cache_depends_only_on_build_inputs(self):
        self.assertEqual(
            (self.tools / "LICENSE").read_bytes(), (engine._SOURCE / "LICENSE").read_bytes()
        )
        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp)
            for name in engine._INPUTS:
                target = repo / name
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes((engine._SOURCE / name).read_bytes())
            with patch.object(engine, "_SOURCE", repo):
                self.assertEqual(engine._cache_dir(self.cache), self.tools)
                (repo / "imu" / "held_out.csv").write_text("unrelated")
                self.assertEqual(engine._cache_dir(self.cache), self.tools)
                (repo / "common" / "csv.hpp").write_text("// changed")
                self.assertNotEqual(engine._cache_dir(self.cache), self.tools)

    def recording(self, split, changed_time, next_time="0.22"):
        src = self.root / f"{split}.csv"
        target = self.root / f"{split}-{changed_time}.csv"
        # Perturb the 20 ms grid in a rest without changing angular motion.
        rows = src.read_text().splitlines()
        self.assertEqual(
            [float(r.split(",")[0]) for r in rows[10:13]], [0.18, 0.2, 0.22]
        )
        rows[11] = changed_time + "," + rows[11].split(",", 1)[1]
        rows[12] = next_time + "," + rows[12].split(",", 1)[1]
        target.write_text("\n".join(rows) + "\n")
        return target

    def test_both_inclusive_endpoints_and_unchanged_export(self):
        train = self.recording("train", "0.19")
        test = self.recording("test", "0.21")
        original = [p.read_bytes() for p in (train, test)]
        out = self.root / "valid"
        result = engine.fit(self.cache, train, test, out)
        self.assertEqual(result["warnings"], [])
        self.assertEqual([p.read_bytes() for p in (train, test)], original)
        with test.open() as before, (out / "corrected.csv").open() as after:
            self.assertEqual(
                [float(r["time"]) for r in csv.DictReader(before)],
                [float(r["time"]) for r in csv.DictReader(after)],
            )

    def test_outside_by_one_ns_or_less_is_rejected(self):
        for timestamp in ("0.189999999", "0.210000001", "0.21000000001"):
            with self.subTest(timestamp=timestamp):
                # Keep all subsequent gaps strictly inside (10 ms, 30 ms).
                next_time = "0.215" if float(timestamp) < 0.2 else "0.225"
                train = self.recording("train", timestamp, next_time)
                profile = self.root / "invalid.csv"
                with self.assertRaisesRegex(engine.AnalysisError, "gap or irregular"):
                    engine._run(
                        self.tools,
                        "imu_id",
                        "self",
                        train,
                        self.root / "test.csv",
                        profile,
                    )
                self.assertFalse(profile.exists())

    def test_allan_still_rejects_gyro_boundary_steps(self):
        samples = self.recording("static", "0.19")
        with self.assertRaisesRegex(engine.AnalysisError, "±1%.*regular sampling"):
            engine.noise(self.cache, samples, self.root / "noise")
