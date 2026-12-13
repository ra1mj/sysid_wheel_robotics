"""Extract one raw gyro mean (rad/s) per distinct stop in a synchronized log.

Assumes q:* covers the moving axes, u:* is zero at rest, and the base is
supported on stationary ground. A carried robot or a slowly rotating platform
can fool onboard-only checks. This estimates offsets, not scale or heading.
"""

from math import hypot
from statistics import fmean


def estimate(log):
    """Return {axis: [stop means]} for repeatable stops, or {} to abstain."""
    time = log["time"]
    enc = [key for key in log if key.startswith("q:")]
    gyro = [key for key in ("gx", "gy", "gz") if key in log]
    accel = [key for key in ("ax", "ay", "az") if key in log]
    if len(enc) < 2 or not gyro:
        return {}
    limits = {k: 1e-6 for k in log if k.startswith("u:")}
    limits.update((k, 0.02) for k in log if k.startswith("v:"))
    limits.update((k, 0.07) for k in gyro)
    limits.update((k, 11.1) for k in accel)
    required = enc + list(limits)
    stops = {k: [] for k in gyro}
    start, last, moving = 0, None, None
    for i, t in enumerate(time):
        if i and t - time[i - 1] > 0.1:
            start, moving = i, None
        if last is not None:
            # A long wait, a missing packet or a single encoder spike cannot
            # manufacture a second stop. Require sustained displacement.
            if any(log[k][i] != "?" and abs(log[k][i] - log[k][last]) > 0.03 for k in enc):
                if moving is None:
                    moving = t
                if t - moving >= 0.1:
                    last, moving, start = None, None, i + 1
            else:
                moving = None
            continue
        if any(log[k][i] == "?" for k in required) or any(abs(log[k][i]) > v for k, v in limits.items()):
            start = i + 1
            continue
        if any(abs(log[k][i] - log[k][start]) > 0.002 for k in enc):
            start = i
        if t - time[start] < 1.0 or i - start < 19:
            continue
        block = {k: log[k][start : i + 1] for k in gyro + accel}
        start = i + 1
        mean = {k: fmean(v) for k, v in block.items()}
        # Gyros in rad/s, specific force including gravity in m/s².
        if hypot(*(mean[k] for k in gyro)) > 0.05:
            continue
        if any(
            max(abs(x - mean[k]) for x in block[k]) > 0.02
            or fmean((x - mean[k]) ** 2 for x in block[k]) > 0.005**2
            for k in gyro
        ):
            continue
        if len(accel) == 3 and abs(hypot(*(mean[k] for k in accel)) - 9.80665) > 1.0:
            continue
        if any(max(abs(x - mean[k]) for x in block[k]) > 0.25 for k in accel):
            continue
        for k in gyro:
            stops[k].append(mean[k])
        last = i

    return {k: v for k, v in stops.items() if len(v) >= 2 and max(v) - min(v) <= 0.005}
