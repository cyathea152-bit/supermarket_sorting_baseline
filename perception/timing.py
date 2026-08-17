"""Pure timestamp freshness checks shared by public-sensor adapters."""

from __future__ import annotations

import math
from typing import Iterable, TypeVar


T = TypeVar("T")


def public_state_is_fresh(timestamp: float, state_timestamps: Iterable[float | None], maximum_age_sec: float) -> bool:
    if not math.isfinite(timestamp) or not math.isfinite(maximum_age_sec) or maximum_age_sec <= 0.0:
        return False
    return all(
        state_timestamp is not None
        and math.isfinite(state_timestamp)
        and abs(timestamp - state_timestamp) <= maximum_age_sec
        for state_timestamp in state_timestamps
    )


def nearest_timed_sample(timestamp: float, samples: Iterable[tuple[float, T]]) -> tuple[float, T] | None:
    if not math.isfinite(timestamp):
        return None
    values = tuple(samples)
    if not values:
        return None
    if any(not math.isfinite(sample_timestamp) for sample_timestamp, _ in values):
        raise ValueError("sample timestamps must be finite")
    return min(values, key=lambda sample: abs(sample[0] - timestamp))
