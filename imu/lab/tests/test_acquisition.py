"""Hardware-free checks of the acquisition wire contract and simulated motion."""

import math
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import acquisition as acq

# Synthetic response: 00:02:59.980, known signed channels and 23.99 °C.
FRAME = bytes.fromhex(
    "50 03 22 00 00 00 00 3b 02 03 d4 04 00 fe 00 08 00 40 00 e0 00 "
    "00 00 00 03 ff f9 00 64 40 00 c0 00 20 00 09 5f 6f a3"
)


def clock_frame(minute, second, millis):
    data = (
        FRAME[:7] + bytes([second, minute]) + millis.to_bytes(2, "big") + FRAME[11:-2]
    )
    return data + acq._crc16(data).to_bytes(2, "little")


class AcquisitionTests(unittest.TestCase):
    def test_decoding(self):
        tick, f = acq._decode(FRAME)
        self.assertEqual(tick, 179980)
        self.assertEqual(f["a"], [0.5, -0.25, 1])
        self.assertEqual(f["w"], [1000, -500, 0])
        self.assertEqual(f["m"], [3, -7, 100])
        self.assertEqual(f["rpy"], [90, -90, 45])
        self.assertEqual(f["temp"], 23.99)
        self.assertEqual(f["raw"], FRAME.hex())

    def test_bad_reply(self):
        for frame, hint in (
            (b"", "超时"),
            (FRAME[:-1], "38/39"),
            (FRAME[:-1] + b"\x00", "CRC"),
            (b"\x51" + FRAME[1:], "地址"),
            (bytes.fromhex("50 83 02 91 20"), "异常码 0x02"),
            (clock_frame(60, 1, 1), "时钟"),
            (clock_frame(1, 60, 1), "时钟"),
            (clock_frame(1, 1, 1000), "时钟"),
        ):
            with self.subTest(hint=hint), self.assertRaisesRegex(ValueError, hint):
                acq._decode(frame)

    def test_only_read_holding_registers_and_stop_on_duplicate(self):
        port = MagicMock()
        port.write.return_value = 8
        port.read.side_effect = [FRAME, clock_frame(3, 0, 5), clock_frame(3, 0, 5)]
        with patch("acquisition._timer", return_value=lambda _: None):
            frames = acq._read(port, threading.Event())
            self.assertEqual(next(frames)["t"], 0)
            self.assertEqual(next(frames)["t"], 0.025)
            with self.assertRaisesRegex(ValueError, "重复"):
                next(frames)
        self.assertEqual(port.write.call_count, 3)
        for call in port.write.call_args_list:
            self.assertEqual(call.args, (bytes.fromhex("50 03 00 30 00 11 88 48"),))
        self.assertEqual(acq._crc16(acq._REQUEST), 0)

    def test_hardware_discovery_and_cleanup(self):
        fake = MagicMock()
        target = SimpleNamespace(
            vid=0x19F5, pid=0x5740, product="N32L40x Port", device="target"
        )
        other = SimpleNamespace(vid=0x19F5, pid=0x5740, product="other", device="other")
        ports = MagicMock(return_value=[target, other])
        modules = {
            "serial": fake,
            "serial.tools": MagicMock(),
            "serial.tools.list_ports": SimpleNamespace(comports=ports),
        }
        stop = threading.Event()
        with patch.dict("sys.modules", modules):
            self.assertEqual(acq.devices(), ["target"])
            ports.return_value = [target, target]
            with self.assertRaisesRegex(RuntimeError, "多个"):
                next(acq.stream("device", stop))
            fake.Serial.assert_not_called()
            ports.return_value = [target]
            port = fake.Serial.return_value.__enter__.return_value
            port.write.return_value = 8
            port.read.return_value = FRAME
            frames = acq.stream("device", stop)
            self.assertEqual(next(frames)["temp"], 23.99)
            stop.set()
            self.assertEqual(list(frames), [])
            fake.Serial.return_value.__exit__.assert_called_once()
            self.assertEqual(port.write.call_count, 1)

    def test_demo(self):
        stop = threading.Event()
        with patch("acquisition._hardware", side_effect=AssertionError):
            stream = acq.stream("demo", stop)
            self.assertEqual(next(stream)["t"], 0)
            self.assertEqual(next(stream)["t"], 0.02)
            stop.set()
            self.assertEqual(list(stream), [])
            for i in (0, 130, 200, 520, 1000):
                f = acq.demo_frame(i, "demo_static")
                self.assertAlmostEqual(math.hypot(*f["a"]), 1, delta=0.02)
                self.assertLess(math.hypot(*f["w"]), 0.5)
                self.assertEqual(f["raw"], "")
            self.assertGreater(math.hypot(*acq.demo_frame(200)["w"]), 50)
            self.assertNotEqual(
                acq.demo_frame(0)["rpy"], acq.demo_frame(0, "demo_test")["rpy"]
            )
            with self.assertRaisesRegex(ValueError, "未知"):
                next(acq.stream("invalid", threading.Event()))
