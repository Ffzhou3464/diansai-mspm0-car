"""缓存设备时间上的显示桶，随时间窗滚动只重算改变的桶。"""
from __future__ import annotations

from bisect import bisect_left
from collections.abc import Callable
from dataclasses import dataclass
from math import floor
from typing import Generic, TypeVar


Point = tuple[float, float]
Sample = TypeVar("Sample")
MAX_PLOT_BUCKETS = 400


@dataclass(slots=True)
class PlotBucket(Generic[Sample]):
    first: Sample
    last: Sample
    preceding: Sample | None
    lines: dict[str, tuple[bool, list[list[Point]]]]


class PlotBuckets(Generic[Sample]):
    def __init__(self, seconds: Callable[[Sample], float], starts_segment: Callable[[Sample], bool]) -> None:
        self._seconds = seconds
        self._starts_segment = starts_segment
        self._buckets: dict[int, PlotBucket[Sample]] = {}
        self._settings: tuple[object, ...] | None = None

    def curves(
        self,
        samples: list[Sample],
        span: float,
        channels: tuple[str, ...],
        value_of: Callable[[Sample, str], float | None],
        *,
        view_options: tuple[object, ...] = (),
        wrap_channels: tuple[str, ...] = (),
    ) -> dict[str, list[list[Point]]]:
        settings = (span, channels, view_options, wrap_channels)
        old = self._buckets if self._settings == settings else {}
        current: dict[int, PlotBucket[Sample]] = {}
        curves: dict[str, list[list[Point]]] = {channel: [] for channel in channels}
        if channels:
            start = 0
            while start < len(samples):
                first = samples[start]
                number = floor(self._seconds(first) / span)
                end = bisect_left(samples, (number + 1) * span, start + 1, key=self._seconds)
                last = samples[end - 1]
                preceding = samples[start - 1] if start else None
                bucket = old.get(number)
                if (bucket is None or bucket.first is not first or bucket.last is not last
                        or bucket.preceding is not preceding):
                    rows = samples[start:end]
                    lines = {
                        channel: self._channel_segments(rows, preceding, channel, value_of, channel in wrap_channels)
                        for channel in channels
                    }
                    bucket = PlotBucket(first, last, preceding, lines)
                current[number] = bucket

                for channel, (joins_previous, lines) in bucket.lines.items():
                    if not lines:
                        continue
                    target = curves[channel]
                    if joins_previous and target:
                        target[-1].extend(lines[0])
                        lines = lines[1:]
                    # 后续桶会追加点，保留缓存中这一桶的边界。
                    target.extend(line.copy() for line in lines)
                start = end

        self._buckets = current
        self._settings = settings
        return curves

    def _channel_segments(
        self,
        samples: list[Sample],
        preceding: Sample | None,
        channel: str,
        value_of: Callable[[Sample, str], float | None],
        split_at_wrap: bool,
    ) -> tuple[bool, list[list[Point]]]:
        segments: list[list[Point]] = []
        segment: list[Point] = []

        def flush() -> None:
            if not segment:
                return
            if len(segment) <= 4:
                segments.append(segment.copy())
            else:
                keys = range(len(segment))
                low = min(keys, key=lambda index: segment[index][1])
                high = max(keys, key=lambda index: segment[index][1])
                segments.append([segment[index] for index in sorted({0, low, high, len(segment) - 1})])
            segment.clear()

        previous = value_of(preceding, channel) if preceding is not None else None
        joins_previous = False
        for index, sample in enumerate(samples):
            value = value_of(sample, channel)
            connected = (
                previous is not None and value is not None and not self._starts_segment(sample)
                and (not split_at_wrap or abs(value - previous) <= 180)
            )
            if index == 0:
                joins_previous = connected
            if not connected:
                flush()
            if value is not None:
                segment.append((self._seconds(sample), value))
            previous = value
        flush()
        return joins_previous, segments
