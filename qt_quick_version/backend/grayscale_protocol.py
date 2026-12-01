"""八路灰度遥测分帧与校验。"""
from __future__ import annotations

import re
from collections.abc import Iterator
from dataclasses import dataclass


_FRAME = re.compile(rb"GRAY X1\.\.X8=([01]{8}) LOG seq=([0-9]{1,10}) uptime_ms=([0-9]{1,7})")
_MAX_LINE_LENGTH = 128  # 同时容纳 GRAY 和当前固件的 BOOT 行。
UINT32_MAX = (1 << 32) - 1
_BOOT_MARKER = b"BOOT IMU_CAL_V1"


@dataclass(frozen=True)
class GrayscaleFrame:
    channels: tuple[int, ...]
    sequence: int
    uptime_ms: int


class GrayscaleStream:
    """从混合串口流提取完整 GRAY 行，另以 None 标记板端重启。"""

    def __init__(self) -> None:
        self._tail = b""
        self._skip_line = False

    def reset(self, *, skip_partial: bool = False) -> None:
        self._tail = b""
        self._skip_line = skip_partial

    def feed(self, data: bytes) -> Iterator[GrayscaleFrame | None]:
        parts = data.split(b"\n")
        for part in parts[:-1]:
            row, self._tail = self._tail + part, b""
            if self._skip_line:
                self._skip_line = False
                continue
            if len(row) > _MAX_LINE_LENGTH:
                continue
            row = row.removesuffix(b"\r")
            if row == _BOOT_MARKER or row.startswith(_BOOT_MARKER + b" "):
                yield None
                continue
            match = _FRAME.fullmatch(row)
            if match is None:
                continue
            digits, seq_text, time_text = match.groups()
            sequence, uptime_ms = int(seq_text), int(time_text)
            if sequence <= UINT32_MAX and uptime_ms <= UINT32_MAX // 1000:
                yield GrayscaleFrame(tuple(digit - ord("0") for digit in digits), sequence, uptime_ms)

        if not self._skip_line:
            self._tail += parts[-1]
            if len(self._tail) > _MAX_LINE_LENGTH:
                self.reset(skip_partial=True)
