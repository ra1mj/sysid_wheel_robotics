"""Read-only WT931C USB acquisition and deterministic simulated trajectories."""

import math
import random
import struct
import sys
import time
from functools import lru_cache

HZ = 50
DEMO_MODES = (
    "demo",
    "demo_static",
    "demo_test",
    "demo_preview",
    "demo_guide_train",
    "demo_guide_test",
)
# Modbus RTU address 0x50, function 03, registers 0x30–0x40 inclusive.
# There is deliberately no configurable request or write-register interface.
_REQUEST = bytes.fromhex("50 03 00 30 00 11 88 48")
_USB_ID = (0x19F5, 0x5740, "N32L40x Port")


def devices() -> list[str]:
    try:
        from serial.tools.list_ports import comports
    except ImportError:
        return []
    return sorted(p.device for p in comports() if (p.vid, p.pid, p.product) == _USB_ID)


def _crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def _decode(frame):
    if len(frame) == 5 and frame[:2] == b"\x50\x83" and not _crc16(frame):
        raise ValueError(f"设备拒绝 17 寄存器读取，Modbus 异常码 0x{frame[2]:02X}")
    if len(frame) != 39:
        raise ValueError(f"串口超时或连接中断，收到 {len(frame)}/39 字节")
    if frame[:3] != b"\x50\x03\x22":
        raise ValueError("响应的设备地址、功能码或字节数与读取请求不符")
    if _crc16(frame):
        raise ValueError("Modbus CRC 校验失败，请检查 USB 连接")
    _, dh, ms, millis, *v = struct.unpack_from(">4H13h", frame, 3)
    hour, minute, second = dh >> 8, ms & 255, ms >> 8
    if hour > 23 or minute > 59 or second > 59 or millis > 999:
        raise ValueError("设备时钟寄存器超出有效范围")
    tick = ((hour * 60 + minute) * 60 + second) * 1000 + millis
    return tick, {
        "a": [x / 2048 for x in v[:3]],
        "w": [x * 2000 / 32768 for x in v[3:6]],
        "m": v[6:9],
        "rpy": [x * 180 / 32768 for x in v[9:12]],
        "temp": v[12] / 100,
        "raw": frame.hex(),
    }


def _timer(stop):
    """Use macOS deadline waits for short polls; do not smooth recorded times."""
    if sys.platform != "darwin":
        return lambda deadline: stop.wait(max(0, deadline - time.monotonic()))
    import ctypes

    lib = ctypes.CDLL("/usr/lib/libSystem.B.dylib")
    lib.mach_absolute_time.restype = ctypes.c_uint64
    lib.mach_wait_until.argtypes = [ctypes.c_uint64]
    ratio = (ctypes.c_uint32 * 2)()
    if lib.mach_timebase_info(ctypes.byref(ratio)) or not all(ratio):
        raise RuntimeError("无法取得系统时钟频率")
    ticks_per_second = 1e9 * ratio[1] / ratio[0]

    def wait(deadline):
        delay = deadline - time.monotonic()
        if delay > 0:
            lib.mach_wait_until(
                lib.mach_absolute_time() + int(delay * ticks_per_second)
            )

    return wait


def _read(port, stop):
    wait = _timer(stop)
    first = previous = None
    deadline = time.monotonic()
    while not stop.is_set():
        wait(deadline)
        if stop.is_set():
            return
        sent = time.monotonic()
        if port.write(_REQUEST) != len(_REQUEST):
            raise OSError("串口读取请求发送不完整")
        frame = port.read(39)
        received = time.monotonic()
        if stop.is_set():
            return
        tick, data = _decode(frame)
        if first is None:
            first = tick
        elif tick <= previous:
            raise ValueError(
                "设备时钟重复、回绕或复位，已停止采集，请重新连接后另录一段"
            )
        previous = tick
        yield dict(
            data, t=(tick - first) / 1000, host=sent, rtt=(received - sent) * 1000
        )
        # Do not burst multiple queries after a slow call or a paused consumer.
        deadline = max(deadline + 1 / HZ, received + 0.004, time.monotonic())


def _hardware(stop):
    try:
        from serial import Serial
    except ImportError as exc:
        raise RuntimeError("读取设备需要安装 pyserial 3.5") from exc
    matches = devices()
    if not matches:
        raise RuntimeError("未发现 N32L40x Port，请检查扩展坞和 USB 数据线")
    if len(matches) > 1:
        raise RuntimeError("发现多个同型号 USB 串口，请只保留一块目标 IMU")
    try:
        with Serial(
            matches[0], 9600, exclusive=True, timeout=0.2, write_timeout=0.2
        ) as port:
            if not stop.wait(0.2):
                yield from _read(port, stop)
    except OSError as exc:
        raise RuntimeError(f"串口不可用，请检查占用或连接状态。{exc}") from exc


# Directions of gravity in the sensor frame, including diagonals to excite
# off-diagonal terms in the ellipsoid fit. Each pose lasts 3.2 s + 1.6 s motion.
_DIRECTIONS = (
    (0, 0, 1),
    (-1, 0, 0),
    (0, 1, 0),
    (1, 0, 0),
    (0, -1, 0),
    (0, 0, -1),
    (1, 1, 1),
    (-1, 1, -1),
    (1, -1, 1),
    (-1, -1, -1),
    (-1, 1, 1),
    (1, -1, -1),
    (1, 0, 1),
    (0, -1, 1),
    (-1, 0, -1),
    (0, 1, -1),
    (1, 1, 0),
    (-1, 0, 1),
    (1, 0, -1),
    (0, 1, 1),
    (0, -1, -1),
    (-1, -1, 0),
    (1, 1, -1),
    (-1, -1, 1),
)


def _pose(index, test):
    if test:
        # A separate, oblique path for held-out demo data.
        z = math.sin(index * 1.73 + 0.9) * 0.96
        a = index * 2.4 + 0.27
        radius = math.sqrt(1 - z * z)
        x, y = radius * math.cos(a), radius * math.sin(a)
    else:
        x, y, z = _DIRECTIONS[index % len(_DIRECTIONS)]
    yaw = (index * (97 if test else -73) + 25) % 360
    return math.atan2(y, z), math.atan2(-x, math.hypot(y, z)), math.radians(yaw)


def _turn(vector, axis, angle):
    """Rodrigues rotation, in the device frame."""
    x, y, z = vector
    a, b, c = axis
    perpendicular = (b * z - c * y, c * x - a * z, a * y - b * x)
    sine, cosine = math.sin(angle), math.cos(angle)
    parallel = (a * x + b * y + c * z) * (1 - cosine)
    return [
        cosine * p + sine * q + parallel * r
        for p, q, r in zip(vector, perpendicular, axis)
    ]


@lru_cache(maxsize=2)
def _guide_steps(test):
    from fixture_tracking import CHECK, NORMALS, TRAIN

    route = CHECK if test else TRAIN
    horizontal = [-1 if test else 1, 0, 0]
    steps = []
    for i, label in enumerate(route):
        up = NORMALS[label]
        x, y, z = up
        a, b, c = NORMALS[route[min(i + 1, len(route) - 1)]]
        axis = (y * c - z * b, z * a - x * c, x * b - y * a)
        sine = math.hypot(*axis)
        angle = math.atan2(sine, x * a + y * b + z * c)
        axis = [n / sine for n in axis] if sine else [0, 0, 0]
        steps.append((up, horizontal, axis, angle))
        horizontal = _turn(horizontal, axis, angle)
    return steps


def _guide_motion(index, test):
    # Hold for 3.6 seconds, then roll across the shared edge in 1.2 seconds.
    # The world axes rotate opposite to the physical angular velocity.
    steps = _guide_steps(test)
    step, offset = divmod(index, 240)
    start, east, axis, angle = steps[min(step, len(steps) - 1)]
    u = max(0, (offset - 180) / 60)
    theta = angle * u * u * (3 - 2 * u)
    gravity = _turn(start, axis, theta)
    field = _turn(east, axis, theta)
    omega = [-v * angle * 6 * u * (1 - u) * HZ / 60 for v in axis]
    x, y, z = gravity
    a, b, c = field
    cp = math.hypot(y, z)
    pitch = math.atan2(-x, cp)
    if cp < 1e-8:
        roll, yaw = 0.0, math.atan2(-b, z * a - x * c)
    else:
        roll, yaw = math.atan2(y, z), math.atan2(y * c - z * b, a)
    return gravity, field, omega, (roll, pitch, yaw)


def _free_motion(index, source):
    pose, offset = divmod(index if source != "demo_static" else 0, 240)
    start = _pose(pose, source == "demo_test")
    end = _pose(pose + 1, source == "demo_test")
    delta = [math.remainder(b - a, math.tau) for a, b in zip(start, end)]
    u = max(0, (offset - 160) / 80)
    angles = [
        math.remainder(a + d * u * u * (3 - 2 * u), math.tau)
        for a, d in zip(start, delta)
    ]
    dr, dp, dy = (d * 6 * u * (1 - u) / 1.6 for d in delta)
    if source == "demo_preview":
        # Coupled low-amplitude oscillation of the live demo. Never mixed with USB data.
        t = index / HZ
        components = (
            ((0.24, 1.57, 0.4), (0.065, 4.03, 0)),
            ((0.19, 1.19, 1), (0.055, 3.3, 0)),
            ((0.25, 0.86, 0), (0.075, 2.7, 2)),
        )
        angles = [
            sum(a * math.sin(b * t + c) for a, b, c in terms) for terms in components
        ]
        dr, dp, dy = (
            sum(a * b * math.cos(b * t + c) for a, b, c in terms)
            for terms in components
        )
    sr, sp, sy = map(math.sin, angles)
    cr, cp, cy = map(math.cos, angles)
    # ZYX Euler rotation: transform gravity and a fixed magnetic vector into
    # the sensor frame. The gyroscope measures body rates, not Euler rates.
    gravity = [-sp, sr * cp, cr * cp]
    field = [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy]
    omega = [dr - dy * sp, dp * cr + dy * sr * cp, -dp * sr + dy * cr * cp]
    return gravity, field, omega, angles


def demo_frame(index: int, source="demo") -> dict:
    """Generate a reproducible simulated frame, with no USB request or reply."""
    if index < 0 or source not in DEMO_MODES:
        raise ValueError("无效的演示帧或轨迹类型")
    if source.startswith("demo_guide_"):
        gravity, field, omega, angles = _guide_motion(
            index, source == "demo_guide_test"
        )
    else:
        gravity, field, omega, angles = _free_motion(index, source)
    rng = random.Random(index + 100_000 * DEMO_MODES.index(source))
    # A fixed field rotated with the same body as gravity, plus hard/soft iron.
    x, y, z = [2600 * h - 4900 * g for h, g in zip(field, gravity)]
    mag = (
        1.15 * x + 0.04 * y + 600,
        0.04 * x + 0.90 * y - 0.02 * z - 400,
        -0.02 * y + 1.06 * z + 300,
    )
    t = index / HZ
    return {
        "t": t,
        "host": time.monotonic(),
        "rtt": 0.0,
        "raw": "",
        "a": [
            g * k + b + rng.gauss(0, 0.0005)
            for g, k, b in zip(gravity, (1.012, 0.992, 1.004), (0.006, -0.009, 0.004))
        ],
        "w": [
            math.degrees(w) * k + b + rng.gauss(0, 0.015)
            for w, k, b in zip(omega, (0.985, 1.022, 0.98), (0.15, -0.09, 0.12))
        ],
        "m": [round(v + rng.gauss(0, 8)) for v in mag],
        "rpy": list(map(math.degrees, angles)),
        "temp": round(27 + 1.8 * (1 - math.exp(-t / 120)) + rng.gauss(0, 0.02), 2),
    }


def stream(source: str, stop):
    """Yield 50 Hz target data, with t in seconds, a in g, w in °/s, rpy in °."""
    if source not in (*DEMO_MODES, "device"):
        raise ValueError("未知的数据源")
    if stop.is_set():
        return
    if source == "device":
        yield from _hardware(stop)
        return
    index = 0
    deadline = time.monotonic()
    while not stop.is_set():
        frame = demo_frame(index + (525 if source == "demo_preview" else 0), source)
        frame["t"] = index / HZ
        yield frame
        index += 1
        deadline = max(deadline + 1 / HZ, time.monotonic())
        stop.wait(max(0, deadline - time.monotonic()))
