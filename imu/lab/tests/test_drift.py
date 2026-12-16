import csv
import math
import tempfile
import unittest
from pathlib import Path

import drift


class DriftTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "samples.csv"

    def record(self, n, temperature=True, rotate=False, gap=False):
        with self.path.open("w", newline="") as f:
            writer = csv.writer(f)
            header = ["time", "ax", "ay", "az", "gx", "gy", "gz"]
            writer.writerow(header + (["temperature"] if temperature else []))
            for i in range(n):
                t = i / 50 + (i % 3) * 0.001
                if gap and i == 50:
                    continue
                angle = math.radians(7) if rotate and i >= n // 2 else 0
                a = [9.80665 * math.sin(angle), 0, 9.80665 * math.cos(angle)]
                writer.writerow(
                    [300 + t, *a, 0, 0, 0] + ([23 + t / 30] if temperature else [])
                )
        return drift.inspect(self.path)

    def test_irregular_long_log(self):
        result = self.record(16001, gap=True)
        p = result["points"]
        self.assertEqual(len(p), 120)
        self.assertTrue(all(x["stable"] for x in p))
        self.assertLess(p[0]["t"], 2)
        self.assertAlmostEqual(result["delta_temp"], (p[-1]["t"] - p[0]["t"]) / 30)
        self.assertEqual(result["delta_a"], [0, 0, 0])
        self.assertEqual(result["delta_w"], [0, 0, 0])
        self.assertIn("角速度输出恒定", str(result["warnings"]))

    def test_too_short(self):
        for n in (1, 15, 99):
            result = self.record(n)
            self.assertIsNone(result["delta_a"])
            self.assertIsNone(result["delta_temp"])
            self.assertIn("稳定窗口不足", str(result["warnings"]))

    def test_optional_temperature(self):
        result = self.record(500, temperature=False)
        self.assertIsNone(result["delta_temp"])
        self.assertEqual(result["delta_w"], [0, 0, 0])
        self.assertTrue(all(p["temp"] is None for p in result["points"]))
        self.assertIn("没有温度列", str(result["warnings"]))

    def test_detects_separate_still_poses(self):
        result = self.record(3000, rotate=True)
        self.assertGreater(result["delta_a"][0], 1)
        self.assertIn("重力方向变化", str(result["warnings"]))
        self.assertIn("温差不足", str(result["warnings"]))

    def test_moving_edges_excluded_without_changing_source(self):
        lines = ["time,ax,ay,az,gx,gy,gz,temperature"]
        for i in range(1000):
            moving = i < 50 or i >= 950
            lines.append(f"{i / 50},0,0,9.81,{int(moving)},0,0,{99 if moving else 24}")
        content = "\n".join(lines)
        self.path.write_text(content)
        result = drift.inspect(self.path)
        self.assertFalse(result["points"][0]["stable"])
        self.assertFalse(result["points"][-1]["stable"])
        self.assertEqual(result["delta_temp"], 0)
        self.assertEqual(result["delta_w"], [0, 0, 0])
        self.assertEqual(self.path.read_text(), content)

    def test_rejects_duplicate_times(self):
        self.path.write_text("time,ax,ay,az,gx,gy,gz\n" + "1,0,0,9.8,0,0,0\n" * 2)
        with self.assertRaisesRegex(ValueError, "时间戳"):
            drift.inspect(self.path)
