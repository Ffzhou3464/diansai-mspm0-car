"""向 QML 提供八路灰度的最新有效帧与接收状态。"""
from __future__ import annotations

from collections import deque

from PySide6.QtCore import QObject, Property, Signal

from backend.grayscale_protocol import GrayscaleFrame, GrayscaleStream, UINT32_MAX


class GrayscaleModel(QObject):
    changed = Signal()

    STALE_SECONDS = 0.25

    def __init__(self) -> None:
        super().__init__()
        self._stream = GrayscaleStream()
        self._connected = False
        self._frame: GrayscaleFrame | None = None
        self._rate_times: deque[float] = deque(maxlen=21)
        self._missing = 0
        self._status = "offline"

    @Property("QVariantMap", notify=changed)
    def snapshot(self) -> dict[str, str | list[int]]:
        frame = self._frame if self._status == "live" else None
        times = self._rate_times
        elapsed = times[-1] - times[0] if len(times) > 1 else 0.0
        return {
            "status": self._status,
            "channels": list(frame.channels) if frame else [-1] * 8,
            "sequence": str(frame.sequence) if frame else "—",
            "uptime": str(frame.uptime_ms) if frame else "—",
            "rate": f"{(len(times) - 1) / elapsed:.1f}" if frame and elapsed > 0 else "—",
            "missing": str(self._missing) if self._connected else "—",
        }

    def _reset_session(self) -> None:
        self._frame = None
        self._rate_times.clear()
        self._missing = 0

    def set_connected(self, connected: bool) -> None:
        self._connected = connected
        self._stream.reset()
        self._reset_session()
        self._status = "waiting" if connected else "offline"
        self.changed.emit()

    def _accept(self, frame: GrayscaleFrame, received_at: float) -> bool:
        if self._frame is not None:
            advance = (frame.sequence - self._frame.sequence) & UINT32_MAX
            if advance == 0 or advance >= (1 << 31):
                return False
            self._missing += advance - 1
        self._frame = frame
        if self._rate_times and received_at - self._rate_times[-1] >= self.STALE_SECONDS:
            self._rate_times.clear()
        self._rate_times.append(received_at)
        return True

    def update(
        self,
        chunks: list[tuple[bytes, float]],
        dropped: int,
        at_line_boundary: bool,
        now: float,
    ) -> None:
        if not self._connected:
            return

        updated = False
        for data, received_at in chunks:
            for frame in self._stream.feed(data):
                if frame is None:
                    self._reset_session()
                    updated = True
                else:
                    updated = self._accept(frame, received_at) or updated

        if dropped:
            # 缺口之后仅在确认已到下一行时继续分帧。
            self._stream.reset(skip_partial=not at_line_boundary)
            self._rate_times.clear()

        if self._frame is None:
            status = "waiting"
        elif not self._rate_times or now - self._rate_times[-1] >= self.STALE_SECONDS:
            status = "stale"
        else:
            status = "live"

        if updated or status != self._status:
            self._status = status
            self.changed.emit()
