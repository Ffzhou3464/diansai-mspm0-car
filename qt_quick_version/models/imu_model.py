"""QML 绑定的 IMU 状态与批量曲线数据模型。"""
from __future__ import annotations

import bisect
import csv
import math
import time
from operator import attrgetter
from pathlib import Path
from typing import Any

from PySide6.QtCore import QObject, Property, Signal, Slot, QUrl

from backend.imu_history import ImuHistory, ImuSample
from backend.imu_parser import ImuFrame, ImuParser
from backend.plot_buckets import MAX_PLOT_BUCKETS, PlotBuckets


ANGLE_CHANNELS = ("roll", "pitch", "yaw")
GYRO_CHANNELS = ("gx", "gy", "gz")
CHANNEL_LABELS = {
    "roll": "横滚 Roll",
    "pitch": "俯仰 Pitch",
    "yaw": "航向 Yaw",
    "gx": "角速度 X",
    "gy": "角速度 Y",
    "gz": "角速度 Z",
}


class ImuModel(QObject):
    changed = Signal()
    latestChanged = Signal()
    qualityChanged = Signal()
    cursorChanged = Signal()
    plotRateChanged = Signal()
    plotDataChanged = Signal()
    exportFinished = Signal(bool, str)

    def __init__(self) -> None:
        super().__init__()
        self.parser = ImuParser()
        self.history = ImuHistory()
        self._connected = False
        self._awaiting = True
        self._paused_samples: list[ImuSample] | None = None
        self._plot_data: dict[str, Any] = {
            "xStart": 0.0,
            "xEnd": 10.0,
            "yMin": -180.0,
            "yMax": 180.0,
            "seriesOrder": ANGLE_CHANNELS,
            "lanes": [],
            "notice": "等待 IMU 数据",
            "curves": {key: [] for key in ANGLE_CHANNELS + GYRO_CHANNELS},
        }
        self._cursor_text = "移动鼠标读取数值"
        self._cursor_ratio = -1.0
        self._plot_ticks = 0
        self._plot_rate: float | None = None
        self._plot_rate_started = time.monotonic()
        self._last_plot_sample: ImuSample | None = None
        self._plot_samples: list[ImuSample] = []
        self._last_plot_request: tuple[object, ...] | None = None
        self._plot_buckets = PlotBuckets[ImuSample](attrgetter("seconds"), attrgetter("break_before"))
        self._last_duration = 10.0
        self._stale_notified = False
        self._last_latest_publish = 0.0
        self._latest_pending = False
        self._demo = False

    @Property("QVariantMap", notify=latestChanged)
    def latest(self) -> dict[str, Any]:
        frame = self.history.last
        if frame is None or self._awaiting:
            return {
                "roll": "—",
                "pitch": "—",
                "yaw": "—",
                "gx": "—",
                "gy": "—",
                "gz": "—",
                "temp": "—",
            }
        attitude_is_current = frame.calibrated and frame.valid and not self._stale_notified
        return {
            "roll": f"{frame.roll:.3f}" if attitude_is_current else "—",
            "pitch": f"{frame.pitch:.3f}" if attitude_is_current else "—",
            "yaw": f"{frame.yaw:.3f}" if attitude_is_current else "—",
            "gx": f"{frame.gx:.3f}",
            "gy": f"{frame.gy:.3f}",
            "gz": f"{frame.gz:.3f}",
            "temp": f"{frame.temp:.2f}",
        }

    @Property("QVariantMap", notify=qualityChanged)
    def quality(self) -> dict[str, Any]:
        stale = self.history.last is not None and time.monotonic() - self.history.last_host_time > 1.0
        visible = self._visible_samples(self._last_duration)
        valid_yaw: list[ImuSample] = []
        for sample in visible:
            frame = sample.frame
            if not (frame.calibrated and frame.valid):
                valid_yaw.clear()
            elif sample.break_before:
                valid_yaw[:] = [sample]
            else:
                valid_yaw.append(sample)
        yaw_drift = None
        if len(valid_yaw) >= 2:
            elapsed = valid_yaw[-1].seconds - valid_yaw[0].seconds
            if elapsed >= 1.0:
                yaw_drift = (valid_yaw[-1].yaw_continuous - valid_yaw[0].yaw_continuous) * 60.0 / elapsed
        gz_values = [sample.frame.gz for sample in visible]
        gz_mean = sum(gz_values) / len(gz_values) if gz_values else None
        gz_std = (math.sqrt(sum((value - gz_mean) ** 2 for value in gz_values) / len(gz_values))
                  if gz_mean is not None else None)
        return {
            "rate": f"{self.history.rate:.1f}",
            "received": self.history.received,
            "lost": self.history.lost,
            "invalid": self.parser.invalid,
            "duplicates": self.history.duplicates,
            "outOfOrder": self.history.out_of_order,
            "restarts": self.history.restarts,
            "stale": stale,
            "plotRate": f"{self._plot_rate:.1f}" if self._plot_rate is not None else "—",
            "yawDrift": f"{yaw_drift:+.3f}" if yaw_drift is not None else "—",
            "yawWindowSeconds": (f"{valid_yaw[-1].seconds - valid_yaw[0].seconds:.1f}"
                                 if yaw_drift is not None else "< 1 s / 无有效姿态"),
            "gzMean": f"{gz_mean:+.3f}" if gz_mean is not None else "—",
            "gzStd": f"{gz_std:.3f}" if gz_std is not None else "—",
        }

    @Property(str, notify=changed)
    def calibrationText(self) -> str:
        frame = self.history.last
        if self._awaiting or frame is None:
            return "等待设备校准状态"
        return "参数有效" if frame.calibrated else "未校准"

    @Property(str, notify=changed)
    def attitudeText(self) -> str:
        frame = self.history.last
        if self._awaiting or frame is None:
            return "等待姿态数据"
        if not frame.calibrated:
            return "参数无效"
        if not frame.valid:
            return "姿态无效"
        if time.monotonic() - self.history.last_host_time > 1.0:
            return "数据超时"
        return "姿态有效"

    @Property(bool, notify=changed)
    def ready(self) -> bool:
        frame = self.history.last
        return bool(
            not self._awaiting
            and frame is not None
            and frame.calibrated
            and frame.valid
            and not self._stale_notified
        )

    @Property(str, notify=changed)
    def statusText(self) -> str:
        if self._demo:
            return "离线模拟 · 非设备数据"
        if self._awaiting:
            return "等待 IMU 遥测"
        parts = [self.calibrationText, self.attitudeText]
        if self._paused_samples is not None:
            parts.append("波形暂停 · 接收与记录继续")
        if not self._connected:
            parts.append("串口已断开 · 保留历史")
        return "  ·  ".join(parts)

    @Property(bool, notify=changed)
    def paused(self) -> bool:
        return self._paused_samples is not None

    @Property(str, notify=cursorChanged)
    def cursorText(self) -> str:
        return self._cursor_text

    @Property(float, notify=cursorChanged)
    def cursorRatio(self) -> float:
        return self._cursor_ratio

    @Property(bool, notify=cursorChanged)
    def cursorActive(self) -> bool:
        return self._cursor_ratio >= 0.0

    @Property(bool, constant=True)
    def demoMode(self) -> bool:
        return self._demo

    @Property("QVariantMap", notify=plotDataChanged)
    def plotData(self) -> dict[str, Any]:
        return self._plot_data

    @Property("QVariantMap", notify=plotDataChanged)
    def plotAxes(self) -> dict[str, Any]:
        return {key: self._plot_data[key] for key in ("xStart", "xEnd", "yMin", "yMax", "lanes", "notice")}

    @Property(str, notify=plotRateChanged)
    def plotRateText(self) -> str:
        if self._plot_rate is None:
            return "绘图 —"
        return f"绘图 {self._plot_rate:.1f} FPS"

    def record_plot_paint(self) -> None:
        self._plot_ticks += 1

    @Slot(bool)
    def setConnected(self, connected: bool) -> None:
        self._connected = connected
        self.parser.reset_stream()
        if connected:
            self.history.reset()
            self._last_plot_request = None
            self._last_plot_sample = None
            self._plot_samples = []
            self._paused_samples = None
            self._awaiting = True
            self._stale_notified = False
            self._latest_pending = False
            self._cursor_ratio = -1.0
            self._plot_data["curves"] = {
                key: [] for key in ANGLE_CHANNELS + GYRO_CHANNELS
            }
            self._plot_data["notice"] = "等待 IMU 数据"
            self._reset_plot_rate()
            self.plotDataChanged.emit()
            self.latestChanged.emit()
            self.qualityChanged.emit()
            self.cursorChanged.emit()
        self.changed.emit()

    @Slot(bytes)
    def ingest(self, data: bytes) -> None:
        before = self.history.last
        accepted = False
        for event in self.parser.feed_events(data):
            if event is None:
                accepted = False
                before = self.history.last
                self._handle_restart()
            else:
                accepted |= self.history.append(event)
        if accepted:
            after = self.history.last
            state_changed = (
                self._awaiting or self._stale_notified or before is None
                or (before.calibrated, before.valid) != (after.calibrated, after.valid)
            )
            self._awaiting = False
            self._stale_notified = False
            now = self.history.last_host_time
            # 曲线使用完整历史；仪表数值每秒最多刷新约 30 次。
            if state_changed or now - self._last_latest_publish >= 1 / 30:
                self._last_latest_publish = now
                self._latest_pending = False
                self.latestChanged.emit()
            else:
                self._latest_pending = True
            if state_changed:
                self.changed.emit()

    @Slot()
    def markStreamGap(self) -> None:
        self.parser.mark_stream_gap()
        self.history.mark_gap()
        self._cursor_ratio = -1.0
        self.cursorChanged.emit()
        self.qualityChanged.emit()

    @Slot()
    def markDeviceRestart(self) -> None:
        """Mark an explicit BOOT line before parsing telemetry from the new session."""
        self.parser.mark_stream_gap()
        self._handle_restart()

    def _handle_restart(self) -> None:
        self.history.mark_restart()
        self._awaiting = True
        self._stale_notified = False
        self._cursor_ratio = -1.0
        self._cursor_text = "移动鼠标读取数值"
        self.cursorChanged.emit()
        self.latestChanged.emit()
        self.qualityChanged.emit()
        self.changed.emit()

    @Slot()
    def clear(self) -> None:
        self.parser.reset_stream()
        self.history.reset()
        self._last_plot_request = None
        self._last_plot_sample = None
        self._plot_samples = []
        self._paused_samples = None
        self._awaiting = True
        self._stale_notified = False
        self._latest_pending = False
        self._cursor_ratio = -1.0
        self._cursor_text = "移动鼠标读取数值"
        self._plot_data["curves"] = {
            key: [] for key in ANGLE_CHANNELS + GYRO_CHANNELS
        }
        self._plot_data["notice"] = "等待 IMU 数据"
        self._reset_plot_rate()
        self.plotDataChanged.emit()
        self.latestChanged.emit()
        self.qualityChanged.emit()
        self.cursorChanged.emit()
        self.changed.emit()

    @Slot()
    def togglePause(self) -> None:
        self._paused_samples = (
            list(self.history.samples) if self._paused_samples is None else None
        )
        self.changed.emit()

    @Slot(float, float, str, "QVariantList", str, bool)
    def updatePlot(
        self,
        plot_width: float,
        duration: float,
        mode: str,
        selected: list[bool],
        scale: str,
        unwrap_yaw: bool,
    ) -> None:
        duration = max(0.2, duration)
        self._last_duration = duration
        angles = mode == "angle"
        channels = ANGLE_CHANNELS if angles else GYRO_CHANNELS
        pixels = min(MAX_PLOT_BUCKETS, max(1, int(plot_width)))
        request = (pixels, duration, mode, tuple(selected), scale, unwrap_yaw)
        source = self.history.samples if self._paused_samples is None else self._paused_samples
        last_sample = source[-1] if source else None
        if request == self._last_plot_request and last_sample is self._last_plot_sample:
            return
        self._last_plot_request, self._last_plot_sample = request, last_sample

        samples = self._visible_samples(duration)
        self._plot_samples = samples
        split_axes = angles and scale == "分轴自动"
        auto_scale = split_axes or scale == "自动"
        limit = math.inf if auto_scale else self._scale_limit(scale)
        visible_channels = tuple(channel for channel, enabled in zip(channels, selected) if enabled)

        def plot_value(sample: ImuSample, channel: str) -> float | None:
            frame = sample.frame
            if angles and not (frame.calibrated and frame.valid):
                return None
            value = sample.yaw_continuous if channel == "yaw" and unwrap_yaw else getattr(frame, channel)
            return value if -limit <= value <= limit else None

        plotted = self._plot_buckets.curves(
            samples, duration / pixels, visible_channels, plot_value,
            view_options=(angles, limit, unwrap_yaw),
            wrap_channels=(("roll",) if unwrap_yaw else ("roll", "yaw")) if angles else (),
        )
        x_end = samples[-1].seconds if samples else 0.0
        x_start = max(0.0, x_end - duration)
        x_end = max(x_end, x_start + duration)

        lanes = []
        if split_axes:
            for channel, segments in plotted.items():
                low, high = self._auto_bounds(segments, angles)
                lanes.append({"channel": channel, "yMin": low, "yMax": high})
            low, high = -180.0, 180.0
        elif auto_scale:
            low, high = self._auto_bounds(
                [segment for segments in plotted.values() for segment in segments], angles
            )
        else:
            low, high = -limit, limit

        notice = self._plot_notice(samples, plotted, visible_channels, angles)
        if notice and not self._plot_data["notice"]:
            self._reset_plot_rate()
        self._plot_data = {
            "xStart": x_start,
            "xEnd": x_end,
            "yMin": low,
            "yMax": high,
            "seriesOrder": channels,
            "lanes": lanes,
            "notice": notice,
            "curves": {key: plotted.get(key, []) for key in ANGLE_CHANNELS + GYRO_CHANNELS},
        }
        self.plotDataChanged.emit()

    @staticmethod
    def _plot_notice(
        samples: list[ImuSample],
        plotted: dict[str, list[list[tuple[float, float]]]],
        channels: tuple[str, ...],
        angles: bool,
    ) -> str:
        if not samples:
            return "等待 IMU 数据"
        if not channels:
            return "请选择要显示的曲线"
        if any(len(segment) >= 2 for segments in plotted.values() for segment in segments):
            return ""
        if angles:
            frame = samples[-1].frame
            if not frame.calibrated:
                return "当前窗口无可绘制的姿态角 · 校准参数无效"
            if not frame.valid:
                return "当前窗口无可绘制的姿态角 · 板端标记姿态无效，可切换查看角速度"
        if any(plotted.values()):
            return "等待连续采样以绘制曲线"
        return "当前纵轴范围内没有可绘制的数据"

    @Slot(float, float, str, "QVariantList", bool)
    def updateCursor(
        self,
        ratio: float,
        duration: float,
        mode: str,
        selected: list[bool],
        unwrap_yaw: bool,
    ) -> None:
        samples = self._plot_samples
        if not samples:
            self._cursor_ratio = -1.0
            self._cursor_text = "移动鼠标读取数值"
            self.cursorChanged.emit()
            return

        ratio = min(1.0, max(0.0, ratio))
        left, right = self._plot_data["xStart"], self._plot_data["xEnd"]
        seconds = left + ratio * (right - left)
        index = min(bisect.bisect_left(samples, seconds, key=attrgetter("seconds")), len(samples) - 1)
        if index and abs(samples[index - 1].seconds - seconds) < abs(samples[index].seconds - seconds):
            index -= 1
        sample = samples[index]
        angles = mode == "angle"
        if angles and not (sample.frame.calibrated and sample.frame.valid):
            self._cursor_ratio = ratio
            self._cursor_text = f"t={sample.seconds:.4f} s  ·  此帧姿态无效"
            self.cursorChanged.emit()
            return

        channels = ANGLE_CHANNELS if angles else GYRO_CHANNELS
        values = []
        for selected_value, channel in zip(selected, channels):
            if not selected_value:
                continue
            value = (
                sample.yaw_continuous
                if channel == "yaw" and unwrap_yaw
                else float(getattr(sample.frame, channel))
            )
            values.append(f"{CHANNEL_LABELS[channel]} {value:.4f}")
        unit = "°" if angles else "°/s"
        self._cursor_ratio = ratio
        self._cursor_text = (
            f"t={sample.seconds:.4f} s  ·  "
            + ("  ".join(values) if values else "未选择曲线")
            + f" {unit}"
        )
        self.cursorChanged.emit()

    @Slot()
    def clearCursor(self) -> None:
        if self._cursor_ratio < 0:
            return
        self._cursor_ratio = -1.0
        self._cursor_text = "移动鼠标读取数值"
        self.cursorChanged.emit()

    @Slot(str, result=bool)
    def exportCsv(self, path: str) -> bool:
        samples = self._visible_samples(self._last_duration)
        if not samples:
            self.exportFinished.emit(False, "没有可导出的 IMU 数据")
            return False
        try:
            target = Path(path)
            with target.open("w", newline="", encoding="utf-8-sig") as stream:
                writer = csv.writer(stream)
                writer.writerow(
                    (
                        "time_s",
                        "seq",
                        "t_us",
                        "roll_deg",
                        "pitch_deg",
                        "yaw_deg",
                        "yaw_continuous_deg",
                        "gx_dps",
                        "gy_dps",
                        "gz_dps",
                        "temperature_c",
                        "calibrated",
                        "attitude_valid",
                        "break_before",
                    )
                )
                for sample in samples:
                    frame = sample.frame
                    writer.writerow(
                        (
                            sample.seconds,
                            frame.seq,
                            frame.t_us,
                            frame.roll,
                            frame.pitch,
                            frame.yaw,
                            sample.yaw_continuous,
                            frame.gx,
                            frame.gy,
                            frame.gz,
                            frame.temp,
                            int(frame.calibrated),
                            int(frame.valid),
                            int(sample.break_before),
                        )
                    )
        except OSError as exc:
            self.exportFinished.emit(False, f"导出失败：{exc}")
            return False
        self.exportFinished.emit(True, str(target))
        return True

    @Slot(QUrl, result=bool)
    def exportCsvUrl(self, url: QUrl) -> bool:
        return self.exportCsv(url.toLocalFile())

    @Slot()
    def refreshStatus(self) -> None:
        now = time.monotonic()
        stale = self.history.last is not None and now - self.history.last_host_time > 1.0
        status_changed = stale != self._stale_notified
        self._stale_notified = stale
        elapsed = now - self._plot_rate_started
        if elapsed >= 1.0:
            plot_rate = None if self._plot_data["notice"] else self._plot_ticks / elapsed
            rate_changed = plot_rate != self._plot_rate
            self._plot_rate = plot_rate
            self._plot_ticks = 0
            self._plot_rate_started = now
            if rate_changed:
                self.plotRateChanged.emit()
        self.qualityChanged.emit()
        if status_changed or (self._latest_pending and now - self._last_latest_publish >= 1 / 30):
            self._last_latest_publish = now
            self._latest_pending = False
            self.latestChanged.emit()
        if status_changed:
            self.changed.emit()

    def _reset_plot_rate(self) -> None:
        self._plot_rate = None
        self._plot_ticks = 0
        self._plot_rate_started = time.monotonic()
        self.plotRateChanged.emit()

    @Slot()
    def loadDemoData(self) -> None:
        """只供带明显离线标识的截图/压测使用，不连接或伪装为设备。"""
        self.history.reset()
        self.parser.reset_stream()
        self._demo = True
        count = 1200
        for index in range(count):
            phase = index * 0.017
            frame = ImuFrame(
                index,
                index * 10000,
                8.0 * math.sin(phase),
                5.0 * math.sin(phase * 0.7),
                23.0 + 11.0 * math.sin(phase * 0.2),
                0.7 * math.sin(phase * 1.3),
                0.4 * math.sin(phase * 0.9),
                2.2 * math.cos(phase * 0.8),
                27.3 + 0.1 * math.sin(phase * 0.05),
                True,
                True,
            )
            self.history.append(frame)
        self._awaiting = False
        self.latestChanged.emit()
        self.qualityChanged.emit()
        self.changed.emit()

    def _visible_samples(self, duration: float) -> list[ImuSample]:
        values = self._paused_samples if self._paused_samples is not None else self.history.samples
        if not values:
            return []
        start = values[-1].seconds - max(0.2, duration)
        visible: list[ImuSample] = []
        for sample in reversed(values):
            if sample.seconds < start:
                break
            visible.append(sample)
        visible.reverse()
        return visible

    @staticmethod
    def _auto_bounds(segments: list[list[tuple[float, float]]], angles: bool) -> tuple[float, float]:
        # 时间桶保留了极值，可用它们确定纵轴范围。
        values = [value for segment in segments for _, value in segment]
        if not values:
            return (-180.0, 180.0) if angles else (-5.0, 5.0)
        low, high = min(values), max(values)
        padding = max((high - low) * 0.12, 0.01 if angles else 0.005)
        low -= padding
        high += padding
        min_span = 1.0 if angles else 2.0
        if high - low < min_span:
            center = 0.5 * (low + high)
            low = center - 0.5 * min_span
            high = center + 0.5 * min_span
        return low, high

    @staticmethod
    def _scale_limit(scale: str) -> float:
        try:
            return abs(float(scale.replace("±", "")))
        except ValueError:
            return math.inf
