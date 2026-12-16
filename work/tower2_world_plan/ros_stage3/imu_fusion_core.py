"""Pure decision logic for the three independent IMU streams."""

from dataclasses import dataclass
from math import isfinite, sqrt


@dataclass(frozen=True)
class ImuSample:
    gyro: tuple[float, float, float]
    accel: tuple[float, float, float]
    received_at: float  # monotonic seconds; health uses receipt, not simulation time
    stamp_ns: int


@dataclass(frozen=True)
class FusionResult:
    state: str
    accepted: tuple[int, ...]
    status: dict[int, str]
    gyro: tuple[float, float, float] | None
    accel: tuple[float, float, float] | None
    stamp_ns: int | None

    @property
    def safe_action_required(self) -> bool:
        return len(self.accepted) < 2


def _distance(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    return sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def _mean(samples: list[tuple[float, float, float]]) -> tuple[float, float, float]:
    n = len(samples)
    return tuple(sum(v[i] for v in samples) / n for i in range(3))


def fuse(
    samples: dict[int, ImuSample],
    enabled: dict[int, bool],
    now: float,
    timeout_s: float = 0.5,
    max_skew_s: float = 0.08,
    gyro_delta: float = 0.30,
    accel_delta: float = 2.0,
) -> FusionResult:
    """Select an agreeing pair/clique, reject outliers, then average its readings.

    Thresholds are provisional and should be tuned from stationary and motion logs.
    With two disagreeing sensors, there is no defensible way to identify the bad one.
    """
    status: dict[int, str] = {}
    valid: list[int] = []
    for sensor_id in (1, 2, 3):
        if not enabled.get(sensor_id, False):
            status[sensor_id] = "disabled"
            continue
        sample = samples.get(sensor_id)
        if sample is None or now - sample.received_at > timeout_s:
            status[sensor_id] = "stale"
            continue
        if sample.received_at > now or not all(
            isfinite(v) for v in sample.gyro + sample.accel
        ):
            status[sensor_id] = "invalid"
            continue
        valid.append(sensor_id)
        status[sensor_id] = "ready"

    if valid:
        latest_stamp = max(samples[i].stamp_ns for i in valid)
        synchronized = []
        for sensor_id in valid:
            if latest_stamp - samples[sensor_id].stamp_ns > max_skew_s * 1_000_000_000:
                status[sensor_id] = "unsynchronized"
            else:
                synchronized.append(sensor_id)
        valid = synchronized

    def agrees(i: int, j: int) -> bool:
        return (
            _distance(samples[i].gyro, samples[j].gyro) <= gyro_delta
            and _distance(samples[i].accel, samples[j].accel) <= accel_delta
        )

    accepted: tuple[int, ...] = ()
    if len(valid) == 3 and all(agrees(i, j) for i, j in ((1, 2), (1, 3), (2, 3))):
        accepted = (1, 2, 3)
    elif len(valid) >= 2:
        pairs = [(i, j) for i in valid for j in valid if i < j and agrees(i, j)]
        if len(pairs) == 1:
            accepted = pairs[0]
        elif len(pairs) > 1:
            # A chain of agreements without a unanimous clique is ambiguous.
            # The closest pair gives the most conservative supported estimate.
            accepted = min(
                pairs,
                key=lambda p: _distance(samples[p[0]].gyro, samples[p[1]].gyro)
                + _distance(samples[p[0]].accel, samples[p[1]].accel),
            )
    elif len(valid) == 1:
        accepted = (valid[0],)

    for sensor_id in valid:
        status[sensor_id] = "accepted" if sensor_id in accepted else "outlier_or_disagreement"
    if not accepted:
        return FusionResult("fault", (), status, None, None, None)
    return FusionResult(
        "healthy" if len(accepted) >= 2 else "degraded",
        accepted,
        status,
        _mean([samples[i].gyro for i in accepted]),
        _mean([samples[i].accel for i in accepted]),
        max(samples[i].stamp_ns for i in accepted),
    )
