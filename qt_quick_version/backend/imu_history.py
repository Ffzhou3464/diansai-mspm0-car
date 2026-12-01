"""设备时间轴、计数器回绕和曲线断点处理。"""
from __future__ import annotations

import time
from bisect import bisect_left
from collections import deque
from dataclasses import dataclass

from .imu_parser import ImuFrame, UINT32_MASK


@dataclass(frozen=True, slots=True)
class ImuSample:
    seconds: float
    frame: ImuFrame
    yaw_continuous: float
    break_before: bool


def compact_points(
    points: list[tuple[float, float]],
    pixels: int,
    x_min: float,
    x_max: float,
) -> list[tuple[float, float]]:
    """按横坐标映射到像素桶，保留首尾和极值，避免高速尖峰被抽掉。"""
    if len(points) <= pixels * 2:
        return list(points)

    buckets: dict[int, list[tuple[int, tuple[float, float]]]] = {}
    span = max(1e-12, x_max - x_min)
    for index, point in enumerate(points):
        pixel = int((point[0] - x_min) / span * pixels)
        pixel = max(0, min(pixels - 1, pixel))
        buckets.setdefault(pixel, []).append((index, point))

    chosen: list[tuple[int, tuple[float, float]]] = []
    for group in buckets.values():
        extrema = (
            group[0],
            min(group, key=lambda item: item[1][1]),
            max(group, key=lambda item: item[1][1]),
            group[-1],
        )
        by_index = {item[0]: item[1] for item in extrema}
        chosen.extend(sorted(by_index.items()))
    return [point for _, point in sorted(chosen)]


class ImuHistory:
    """复制旧版实际运行规则，不在这里滤波或改写原始数值。"""

    def __init__(self, max_samples: int = 12000) -> None:
        self.samples: deque[ImuSample] = deque(maxlen=max_samples)
        self.rate_times: deque[float] = deque(maxlen=201)
        self.last: ImuFrame | None = None
        self.received = 0
        self.lost = 0
        self.duplicates = 0
        self.restarts = 0
        self.out_of_order = 0
        self.last_host_time = 0.0
        self._last_yaw: float | None = None
        self._continuous_yaw = 0.0
        self._forced_gap = False
        self._restart_pending = False

    @property
    def rate(self) -> float:
        if len(self.rate_times) < 2:
            return 0.0
        elapsed = self.rate_times[-1] - self.rate_times[0]
        return (len(self.rate_times) - 1) / elapsed if elapsed > 0 else 0.0

    def append(self, frame: ImuFrame) -> bool:
        previous = self.last
        restart = self._restart_pending
        self._restart_pending = False
        gap = restart
        sample_advanced = True

        if previous is not None and restart:
            self.restarts += 1
            self.rate_times.clear()
            seconds = self.samples[-1].seconds + 0.01
        elif previous is not None:
            sequence_delta = (frame.seq - previous.seq) & UINT32_MASK
            time_delta = (frame.t_us - previous.t_us) & UINT32_MASK
            restart = sequence_delta >= 0x80000000 and time_delta >= 0x80000000
            restart |= (
                sequence_delta == 0
                and frame.t_us < previous.t_us
                and time_delta >= 0x80000000
            )

            if restart:
                self.restarts += 1
                self.rate_times.clear()
                seconds = self.samples[-1].seconds + 0.01
                gap = True
            elif sequence_delta == 0:
                self.duplicates += 1
                return False
            elif time_delta == 0 and 0 < sequence_delta < 0x80000000:
                # The board can report the same sensor sample on successive telemetry ticks.
                self.lost += sequence_delta - 1
                seconds = self.samples[-1].seconds
                gap = True
                sample_advanced = False
            elif (
                sequence_delta >= 0x80000000
                or time_delta >= 0x80000000
            ):
                self.out_of_order += 1
                return False
            else:
                self.lost += sequence_delta - 1
                seconds = self.samples[-1].seconds + time_delta / 1e6
                gap = sequence_delta != 1 or time_delta > 50000
        else:
            seconds = 0.0
            gap = True
            if restart:
                self.restarts += 1

        gap = gap or self._forced_gap
        self._forced_gap = False
        attitude_ok = frame.calibrated and frame.valid
        if attitude_ok:
            if self._last_yaw is None or restart or gap:
                self._continuous_yaw = frame.yaw
            else:
                self._continuous_yaw += (frame.yaw - self._last_yaw + 180) % 360 - 180
            self._last_yaw = frame.yaw
        else:
            self._last_yaw = None

        self.samples.append(ImuSample(seconds, frame, self._continuous_yaw, gap))
        self.last = frame
        self.received += 1
        self.last_host_time = time.monotonic()
        if sample_advanced:
            self.rate_times.append(seconds)
        return True

    def reset(self) -> None:
        self.samples.clear()
        self.rate_times.clear()
        self.last = None
        self.received = self.lost = self.duplicates = 0
        self.restarts = self.out_of_order = 0
        self.last_host_time = 0.0
        self._last_yaw = None
        self._continuous_yaw = 0.0
        self._forced_gap = False
        self._restart_pending = False

    def mark_gap(self) -> None:
        self._forced_gap = True

    def mark_restart(self) -> None:
        """Accept the next frame as a new device session, even if counters are small."""
        self._restart_pending = True

    def nearest(self, seconds: float, samples: list[ImuSample] | None = None) -> ImuSample | None:
        visible = samples if samples is not None else list(self.samples)
        if not visible:
            return None
        positions = [sample.seconds for sample in visible]
        index = min(bisect_left(positions, seconds), len(visible) - 1)
        if index and abs(positions[index - 1] - seconds) < abs(positions[index] - seconds):
            index -= 1
        return visible[index]
