"""Integer deadlines for observations sampled by a slower clock on a control grid."""

from __future__ import annotations

from fractions import Fraction

NANOSECONDS_PER_SECOND = 1_000_000_000


def sample_duration_ns(period_ns: int, frames: int) -> int:
    """Recover exact elapsed time when a whole-Hz period was rounded for transport."""
    rate_hz = round(NANOSECONDS_PER_SECOND / period_ns)
    if rate_hz > 0 and round(NANOSECONDS_PER_SECOND / rate_hz) == period_ns:
        return (frames * NANOSECONDS_PER_SECOND + rate_hz // 2) // rate_hz
    return frames * period_ns


def is_adjacent_capture(duration_ns: int, period_ns: int, grid_ns: int) -> bool:
    """Accept one period rounded to either neighboring control tick."""
    low = period_ns // grid_ns * grid_ns
    high = (period_ns + grid_ns - 1) // grid_ns * grid_ns
    return duration_ns > 0 and duration_ns in (low, high)


class CaptureClock:
    """Schedule observations from one phase origin without accumulating rounding."""

    def __init__(self, rate_hz: float, *, origin_ns: int = 0, first_index: int = 1) -> None:
        period = NANOSECONDS_PER_SECOND / Fraction(str(rate_hz))
        self._period_numerator = period.numerator
        self._period_denominator = period.denominator
        self._origin_ns = origin_ns
        self._index = first_index

    def due(self, time_ns: int) -> bool:
        """Return whether the next exact capture time falls on or before this tick."""
        elapsed = (time_ns - self._origin_ns) * self._period_denominator
        return elapsed >= self._index * self._period_numerator

    def advance(self, time_ns: int) -> None:
        """Advance once after publishing, skipping any deadlines already missed."""
        elapsed = (time_ns - self._origin_ns) * self._period_denominator
        self._index = elapsed // self._period_numerator + 1
