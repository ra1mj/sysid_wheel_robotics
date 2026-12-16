"""Read-only gravity matching and sequential holds for the printed WT931C fixture."""

import math
from itertools import product

# Keep these upward labels in sync with fixture/build.py. No CAD dependencies at runtime.
TRAIN = (
    "+Z",
    "13",
    "22",
    "7",
    "+Y",
    "17",
    "23",
    "14",
    "-X",
    "18",
    "24",
    "9",
    "-Y",
    "10",
    "21",
    "12",
    "-Z",
    "8",
    "19",
    "15",
    "+X",
    "16",
    "20",
    "11",
)
CHECK = ("+Z", "9", "20", "11", "+X", "15", "+Y", "8", "23", "17")
ROUTES = {"train": TRAIN, "test": CHECK}
HOLD_SECONDS = 3.0
FACE_DEGREES = 10.0
ALIGN_DEGREES = 5.0
DEBOUNCE = 0.12
MAX_GAP = 0.10


def _normals():
    for axis, name in enumerate("XYZ"):
        for sign, prefix in ((1, "+"), (-1, "-")):
            yield prefix + name, tuple(sign if i == axis else 0 for i in range(3))
    label = 7
    for axis in range(3):
        for pair in product((1, -1), repeat=2):
            vector = [x / math.sqrt(2) for x in pair]
            vector.insert(axis, 0)
            yield str(label), tuple(vector)
            label += 1
    corners = ("A", "19", "20", "21", "22", "23", "24", "B")
    for corner, signs in zip(corners, product((1, -1), repeat=3)):
        yield corner, tuple(x / math.sqrt(3) for x in signs)


NORMALS = dict(_normals())


class Orientation:
    """Match only stationary, plausible gravity samples. Time comes from the IMU."""

    def __init__(self):
        self.reset()

    def reset(self):
        self._candidate = self._anchor = self._last = None
        self._since = self._aligned_since = None
        self.face = self.angle = None
        self.still = self.aligned = 0.0

    def add(self, frame):
        t, a, w = frame["t"], frame["a"], frame["w"]
        magnitude = math.hypot(*a)
        if not (
            math.isfinite(t) and abs(magnitude - 1.0) <= 0.055 and math.hypot(*w) <= 2.5
        ):
            self.reset()
            return
        x, y, z = (v / magnitude for v in a)
        dot, label = max(
            (x * nx + y * ny + z * nz, name) for name, (nx, ny, nz) in NORMALS.items()
        )
        angle = math.degrees(math.acos(min(1.0, dot)))
        if angle > FACE_DEGREES + 1e-9:
            self.reset()
            return
        if (
            label != self._candidate
            or not 0 < t - self._last < MAX_GAP - 1e-9
            or math.dist(self._anchor, a) > 0.030
        ):
            self._anchor = tuple(a)
            self._candidate = label
            self._since = t
            self._aligned_since = None
        self._last = t
        if angle > ALIGN_DEGREES + 1e-9:
            self._aligned_since = None
        elif self._aligned_since is None:
            self._aligned_since = t
        self.still = t - self._since
        if self.still + 1e-9 < DEBOUNCE:
            self.face = self.angle = None
            self.aligned = 0.0
            return
        self.face = label
        self.angle = angle
        self.aligned = (
            t - self._aligned_since if self._aligned_since is not None else 0.0
        )

    def info(self):
        return {
            "face": self.face,
            "angle": self.angle,
            "still": round(self.still, 3) if self.face else 0.0,
        }


class Progress:
    """Advance strictly in order, counting only elapsed time within this recording."""

    def __init__(self, role):
        self.route = ROUTES[role]
        self.done = 0
        self.hold = 0.0

    def add(self, orientation, elapsed):
        self.hold = 0.0
        if self.done < len(self.route) and orientation.face == self.route[self.done]:
            self.hold = min(elapsed, orientation.aligned)
            if self.hold + 1e-9 >= HOLD_SECONDS:
                self.done += 1
                self.hold = 0.0

    def info(self):
        return {"done": self.done, "hold": round(self.hold, 3)}
