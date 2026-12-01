"""与旧版 IMU 文本协议兼容的行解析器。"""
from __future__ import annotations

import math
from dataclasses import dataclass

UINT32_MASK = 0xFFFFFFFF
IMU_PREFIX = b"IMU,"
BOOT_PREFIX = b"BOOT IMU_CAL_V1"
MAX_LINE_BYTES = 512
MAX_BUFFER_BYTES = 8192


@dataclass(frozen=True, slots=True)
class ImuFrame:
    seq: int
    t_us: int
    roll: float
    pitch: float
    yaw: float
    gx: float
    gy: float
    gz: float
    temp: float
    calibrated: bool
    valid: bool


class ImuParser:
    """支持串口分包、粘包和 IMU 与普通日志混排。"""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.discarding = False
        self.invalid = 0
        self.ignored = 0

    def reset_stream(self) -> None:
        self.buffer.clear()
        self.discarding = False

    def mark_stream_gap(self) -> None:
        """丢字节后丢弃下一残行，避免把半帧拼成完整帧。"""
        self.buffer.clear()
        self.discarding = True

    def feed_events(self, data: bytes) -> list[ImuFrame | None]:
        """按线序返回 IMU 帧；None 表示设备启动标记。"""
        self.buffer.extend(data)
        events: list[ImuFrame | None] = []

        while (end := self.buffer.find(b"\n")) >= 0:
            line = bytes(self.buffer[:end]).strip()
            del self.buffer[: end + 1]

            if self.discarding:
                self.discarding = False
                continue
            if line.startswith(BOOT_PREFIX):
                self.ignored += 1
                events.append(None)
                continue
            if not line.startswith(IMU_PREFIX):
                self.ignored += 1
                continue

            try:
                if len(line) > MAX_LINE_BYTES:
                    raise ValueError("帧过长")
                fields = line.decode("ascii").split(",")
                if len(fields) != 12:
                    raise ValueError("字段数错误")

                seq, t_us = (int(value, 10) for value in fields[1:3])
                values = [float(value) for value in fields[3:10]]
                if not 0 <= seq <= UINT32_MASK or not 0 <= t_us <= UINT32_MASK:
                    raise ValueError("计数值越界")
                if not all(math.isfinite(value) and abs(value) <= 1e7 for value in values):
                    raise ValueError("数值非法")
                if not -100 <= values[-1] <= 200:
                    raise ValueError("温度越界")
                if fields[10] not in ("0", "1") or fields[11] not in ("0", "1"):
                    raise ValueError("状态必须为 0 或 1")

                events.append(
                    ImuFrame(
                        seq,
                        t_us,
                        *values,
                        fields[10] == "1",
                        fields[11] == "1",
                    )
                )
            except (UnicodeDecodeError, ValueError, OverflowError):
                self.invalid += 1

        if len(self.buffer) > MAX_BUFFER_BYTES:
            self.buffer.clear()
            self.discarding = True
            self.invalid += 1
        return events

    def feed(self, data: bytes) -> list[ImuFrame]:
        return [event for event in self.feed_events(data) if event is not None]
