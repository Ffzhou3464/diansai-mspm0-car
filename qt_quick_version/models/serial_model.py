"""QML 可绑定的串口状态；UI 只按定时器批量取有界队列。"""
from __future__ import annotations

import os
import time
from pathlib import Path

from PySide6.QtCore import QObject, Property, QTimer, Signal, Slot, QUrl
from PySide6.QtGui import QDesktopServices
from serial.tools import list_ports

from backend.serial_worker import SerialWorker
from models.imu_model import ImuModel
from models.motor_model import MotorModel
from models.motor_control_model import MotorControlModel
from models.calibration_model import CalibrationModel
from backend.track_autotuner import TrackAutotuner
from models.grayscale_model import GrayscaleModel
from models.ui_settings import UiSettings


def encode_payload(text: str, mode: str, ending: str) -> bytes:
    """按旧版 UTF-8/HEX 与行尾规则生成串口载荷。"""
    if mode == "HEX":
        data = bytes.fromhex(text)
    elif mode == "UTF-8":
        data = text.encode("utf-8")
    else:
        raise ValueError("未知发送编码")
    endings = {"无": b"", "LF": b"\n", "CRLF": b"\r\n"}
    if ending not in endings:
        raise ValueError("未知行尾设置")
    return data + endings[ending]


class SerialModel(QObject):
    changed = Signal()
    notification = Signal(str)
    logCleanupChanged = Signal()
    uiSettingsChanged = Signal()

    BAUD_OPTIONS = ("9600", "57600", "115200", "230400", "460800")

    def __init__(
        self,
        imu_model: ImuModel,
        log_directory: Path,
        *,
        demo_mode: bool = False,
        additional_log_directories: tuple[Path, ...] = (),
        profile_path: Path | None = None,
    ) -> None:
        super().__init__()
        self._imu_model = imu_model
        self._motor = MotorModel()
        self._last_probe_done_revision = self._motor.probe_done_revision
        self._last_turn_probe_done_revision = self._motor.turn_probe_done_revision
        self._last_motor_session_revision = self._motor.session_revision
        self._grayscale = GrayscaleModel()
        self._ui_settings = UiSettings(profile_path if profile_path is not None else log_directory.parent / ".user_profile.json")
        self._grayscale.setActiveHigh(bool(self._ui_settings.values["activeHigh"]))
        self._worker = SerialWorker(log_directory, additional_log_directories=additional_log_directories)
        self._motor_control = MotorControlModel(self._worker)
        self._track_autotuner = TrackAutotuner()
        self._last_track_seq = 0
        self._track_was_running = False
        self._motor_control.odometryReset.connect(self._motor.invalidate_odometry)
        self._motor_control.stopConfirmed.connect(self._motor.confirm_stopped)
        self._motor_control.stopIssued.connect(self._cancel_pending_after_reset)
        self._motor_control.moveIssued.connect(self._motor.note_move_command)
        self._motor_control.feedbackLost.connect(self.notification)
        self._motor.stepDone.connect(self._motor_control.queueFeedforwardSync)
        self._motor.changed.connect(self._sync_motor_probes_to_control)
        self._motor_control.stepIdIssued.connect(self._motor.note_step_id)
        self._motor_control.wizardStarted.connect(self._motor.clearWizardState)
        self._worker.motorControlReceived.connect(self._motor_control.receive)
        self._calibration = CalibrationModel(self._worker)
        self._pending_after_reset: tuple[object, ...] | None = None
        self._worker.controlReceived.connect(self._calibration.receive)
        self._calibration.changed.connect(self._on_calibration_changed)
        self._worker.connectionChanged.connect(self._on_connection_changed)
        self._worker.errorOccurred.connect(self._on_worker_error)
        self._worker.writeCompleted.connect(self._on_write_completed)
        self._worker.logPathChanged.connect(self._on_log_path_changed)
        self._worker.logCleanupFinished.connect(self._on_log_cleanup_finished)
        self._worker.start()

        self._ports: list[str] = []
        self._selected_port = ""
        self._baud_rate = 460800
        self._connected = False
        self._connecting = False
        self._status_text = "离线预览" if demo_mode else "未连接"
        self._last_error = ""
        self._log_path = ""
        self._log_cleanup_busy = False
        self._rx_bytes = 0
        self._tx_bytes = 0
        self._rx_rate = 0.0
        self._display_paused = False
        self._demo_mode = demo_mode
        self._last_rate_time = time.monotonic()
        self._rate_bytes = 0
        self._timer = QTimer(self)
        # 串口仍在独立线程采集与落盘；GUI 每 16 ms 合并批量解析。
        self._timer.setInterval(16)
        self._timer.timeout.connect(self.drain)
        self._timer.start()
        if not demo_mode:
            self.refreshPorts()
        self._hotplug_timer = QTimer(self)
        self._hotplug_timer.setInterval(3000)
        self._hotplug_timer.timeout.connect(self._check_hotplug)
        if not demo_mode:
            self._hotplug_timer.start()

    @Property("QStringList", notify=changed)
    def ports(self) -> list[str]:
        return self._ports

    @Property("QVariantMap", notify=uiSettingsChanged)
    def uiSettings(self) -> dict[str, object]:
        return dict(self._ui_settings.values)

    @Property(QObject, constant=True)
    def calibration(self) -> QObject:
        return self._calibration

    @Property(QObject, constant=True)
    def motor(self) -> QObject:
        return self._motor

    @Property(QObject, constant=True)
    def grayscale(self) -> QObject:
        return self._grayscale

    @Property(QObject, constant=True)
    def motorControl(self) -> QObject:
        return self._motor_control

    @Property(QObject, constant=True)
    def trackAutotuner(self) -> QObject:
        return self._track_autotuner

    def _sync_motor_probes_to_control(self) -> None:
        self._motor_control.observeProbes(
            self._motor.deadzone_probe,
            self._motor.turn_probe,
            self._motor.step_id,
            self._motor.step_id_analysis_final,
        )
        motion = self._motor.motion or {}
        track_running = motion.get('mode') == 3 and motion.get('state') == 1
        if track_running and not self._track_was_running:
            speed, kp, kd = getattr(self._motor_control, 'last_track_params', (25.0, 12.0, 1.0))
            self._track_autotuner.start_run(kp, kd, speed)
            self._track_was_running = True
        if track_running and self._motor._track_seq != self._last_track_seq:
            self._last_track_seq = self._motor._track_seq
            trk = self._motor.track or {}
            imu_last = self._imu_model.history.last
            gz_dps = float(imu_last.gz) if imu_last is not None else 0.0
            self._track_autotuner.record_sample(
                trk.get('positionC', 0) / 100.0,
                trk.get('diffCrpm', 0) / 100.0,
                trk.get('lostMs', 0),
                gz_dps,
                trk.get('activeCount', 0),
            )
        if not track_running and self._track_was_running:
            self._track_was_running = False
            self._track_autotuner.finish_run(
                int(motion.get('state', 2)),
                int(motion.get('reason', 0)),
            )

    @Property("QStringList", constant=True)
    def baudOptions(self) -> list[str]:
        return list(self.BAUD_OPTIONS)

    @Property(str, notify=changed)
    def selectedPort(self) -> str:
        return self._selected_port

    @Property(int, notify=changed)
    def baudRate(self) -> int:
        return self._baud_rate

    @Property(bool, notify=changed)
    def connected(self) -> bool:
        return self._connected

    @Property(bool, notify=changed)
    def connecting(self) -> bool:
        return self._connecting

    @Property(str, notify=changed)
    def statusText(self) -> str:
        return self._status_text

    @Property(str, notify=changed)
    def lastError(self) -> str:
        return self._last_error

    @Property(str, notify=changed)
    def logPath(self) -> str:
        return self._log_path

    @Property(bool, notify=logCleanupChanged)
    def logCleanupBusy(self) -> bool:
        return self._log_cleanup_busy

    @Property(int, notify=changed)
    def rxBytes(self) -> int:
        return self._rx_bytes

    @Property(int, notify=changed)
    def txBytes(self) -> int:
        return self._tx_bytes

    @Property(float, notify=changed)
    def rxRate(self) -> float:
        return self._rx_rate

    @Property(int, notify=changed)
    def queueSize(self) -> int:
        return self._worker.queue_size

    @Property(bool, notify=changed)
    def displayPaused(self) -> bool:
        return self._display_paused

    @Property(bool, constant=True)
    def demoMode(self) -> bool:
        return self._demo_mode

    @Slot()
    def refreshPorts(self) -> None:
        if self._demo_mode:
            return
        try:
            found = [item.device for item in list_ports.comports()]
        except Exception as exc:
            self._last_error = f"扫描串口失败：{exc}"
            self._status_text = self._last_error
            self.changed.emit()
            return
        self._ports = found
        remembered = self._ui_settings.values["selectedPort"]
        if remembered in found:
            self._selected_port = remembered
        elif self._selected_port not in found:
            self._selected_port = found[0] if found else ""
        self.changed.emit()

    def _check_hotplug(self) -> None:
        if self._demo_mode:
            return
        try:
            found = [item.device for item in list_ports.comports()]
        except Exception:
            return
        if found == self._ports:
            return
        prev_port = self._selected_port
        self._ports = found
        if self._connected and prev_port and prev_port not in found:
            self.closePort()
            self.notification.emit(f"串口已拔出并断开：{prev_port}")
            return
        if self._selected_port not in found:
            self._selected_port = found[0] if found else ""
        self.changed.emit()
    @Slot(str)
    def setSelectedPort(self, port: str) -> None:
        if port in self._ports or not self._ports:
            self._selected_port = port
            self._ui_settings.set("selectedPort", port)
            self.changed.emit()

    @Slot(str, "QVariant")
    def saveUiSetting(self, key: str, value: object) -> None:
        self._ui_settings.set(key, value)
        self.uiSettingsChanged.emit()

    @Slot(int, float, float, bool, bool, int, int, bool, int, int)
    def resetAttitudeAndStartLineTrack(
        self, speed_cms: int, kp: float, kd: float, active_high: bool, invert_steer: bool,
        lost_ms: int, stop_junctions: int, adaptive: bool, track_mode: int, corner_advance_mm: int,
    ) -> None:
        args = (speed_cms, kp, kd, active_high, invert_steer, lost_ms, stop_junctions, adaptive, True, track_mode, corner_advance_mm)
        if self._imu_model.ready and self._calibration.status.get("canQuery"):
            self._pending_after_reset = ("track", args, time.monotonic())
            self._calibration.resetAttitude()
        else:
            self._motor_control.startLineTrack(*args)

    def _cancel_pending_after_reset(self) -> None:
        self._pending_after_reset = None

    @Slot()
    def resetAttitudeAndOdometry(self) -> None:
        if self._imu_model.ready and self._calibration.status.get("canQuery"):
            self._pending_after_reset = ("odom", (), time.monotonic())
            self._calibration.resetAttitude()
        else:
            self._motor_control.resetOdometry()

    def _on_calibration_changed(self) -> None:
        pending = self._pending_after_reset
        if pending is None:
            return
        kind, args, started_at = pending
        state = self._calibration.status.get("state", "")
        if self._calibration.pending is not None:
            return
        self._pending_after_reset = None
        if state == "姿态已归零":
            if kind == "track":
                self._motor_control.startLineTrack(*args)
            elif kind == "odom":
                self._motor_control.resetOdometry()
        elif time.monotonic() - started_at >= 1.0 or state in ("请求被拒绝", "结果未知"):
            self.notification.emit(f"姿态归零未完成（{state}），已取消后续操作")

    @Slot(int)
    def setBaudRate(self, baud: int) -> None:
        if baud in {int(value) for value in self.BAUD_OPTIONS}:
            self._baud_rate = baud
            self.changed.emit()

    @Slot(str, int)
    def openPort(self, port: str, baud: int) -> None:
        if self._demo_mode:
            self.notification.emit("离线预览不会连接真实串口")
            return
        if self._connected or self._connecting:
            return
        port = port.strip()
        if not port or baud <= 0:
            self.notification.emit("请选择有效的串口和波特率")
            return

        self._selected_port = port
        self._ui_settings.set("selectedPort", port)
        self._baud_rate = baud
        self._connecting = True
        self._status_text = f"正在连接 {port}"
        self._last_error = ""
        self.changed.emit()
        self._worker.request_open(port, baud)

    @Slot()
    def closePort(self) -> None:
        if self._connected or self._connecting:
            self._pending_after_reset = None
            self._status_text = "正在断开"
            self._motor_control.link(False)
            self._grayscale.set_connected(False)
            self.changed.emit()
            self._worker.request_close()

    @Slot(str, str, str)
    def send(self, text: str, mode: str, ending: str) -> None:
        if not self._connected:
            self.notification.emit("请先连接串口")
            return
        try:
            data = encode_payload(text, mode, ending)
        except ValueError as exc:
            self.notification.emit(f"发送内容无效：{exc}")
            return
        if data:
            self._worker.request_send(data)

    @Slot(bool)
    def setDisplayPaused(self, paused: bool) -> None:
        self._display_paused = paused
        self.changed.emit()

    @Slot(str)
    def notifyUser(self, message: str) -> None:
        self.notification.emit(message)
    @Slot()
    def openLogs(self) -> None:
        path = Path(self._log_path).parent if self._log_path else self._worker.log_directory
        path.mkdir(parents=True, exist_ok=True)
        if not QDesktopServices.openUrl(QUrl.fromLocalFile(str(path.resolve()))):
            self.notification.emit(f"无法打开日志目录：{path}")

    @Slot()
    def clearLogs(self) -> None:
        if self._demo_mode or self._log_cleanup_busy:
            return
        if self._worker.request_clear_logs():
            self._log_cleanup_busy = True
            self.logCleanupChanged.emit()

    @Slot(str)
    def _on_log_path_changed(self, path: str) -> None:
        self._log_path = path
        self.changed.emit()

    @Slot(str)
    def _on_log_cleanup_finished(self, message: str) -> None:
        self._log_cleanup_busy = False
        self.logCleanupChanged.emit()
        self.notification.emit(message)

    @Slot()
    def clearCounters(self) -> None:
        self._rx_bytes = self._tx_bytes = 0
        self._rx_rate = 0.0
        self._rate_bytes = 0
        self._last_rate_time = time.monotonic()
        self.changed.emit()

    @Slot()
    def shutdown(self) -> None:
        self._timer.stop()
        self._motor_control.link(False)
        self._worker.shutdown()

    @Slot()
    def drain(self) -> None:
        self._calibration.tick()
        if (self._pending_after_reset is not None
                and time.monotonic() - self._pending_after_reset[2] >= 1.5):
            self._pending_after_reset = None
            self.notification.emit("姿态归零超时，已取消后续操作")
        chunks, dropped, at_line_boundary = self._worker.take_timed_batch(limit=200)
        if self._connected:
            previous = self._motor.rows[-1] if self._motor.rows else None
            previous_motion = self._motor.motion
            self._motor.feed_timed(chunks)
            telemetry = self._motor.rows[-1] if self._motor.rows else None
            fresh = (telemetry is not previous and not self._motor.stale
                     and bool(self._motor.host_times))
            if fresh or self._motor.motion is not previous_motion:
                self._motor_control.observe(
                    telemetry if fresh else None,
                    bool(self._motor.motion and self._motor.motion['state'] == 1),
                    self._motor.host_times[-1] if fresh else None)
        self._motor_control.tick()
        received = sum(len(chunk) for chunk, _ in chunks)
        if chunks:
            self._rx_bytes += received
            self._rate_bytes += received
            data = b"".join(chunk for chunk, _ in chunks)
            self._imu_model.ingest(data)

        if dropped:
            self._rx_bytes += dropped
            self._rate_bytes += dropped
            self._imu_model.markStreamGap()
            self._motor.stream_gap()

        now = time.monotonic()
        self._grayscale.update(chunks, dropped, at_line_boundary, now)
        session_revision = self._motor.session_revision
        if session_revision != self._last_motor_session_revision:
            self._last_motor_session_revision = session_revision
            self._last_probe_done_revision = 0
            self._last_turn_probe_done_revision = 0
        probe_revision = self._motor.probe_done_revision
        turn_revision = self._motor.turn_probe_done_revision
        if ((probe_revision != self._last_probe_done_revision or
             turn_revision != self._last_turn_probe_done_revision) and
                self._motor_control.view['canQuery'] and
                self._motor_control.syncEncoderAndStore()):
            self._last_probe_done_revision = probe_revision
            self._last_turn_probe_done_revision = turn_revision
        elapsed = now - self._last_rate_time
        if elapsed >= 0.25:
            self._rx_rate = self._rate_bytes / elapsed
            self._rate_bytes = 0
            self._last_rate_time = now
            self._imu_model.refreshStatus()
            self.changed.emit()

    @Slot(bool, str, str)
    def _on_connection_changed(self, connected: bool, status: str, log_path: str) -> None:
        self._motor_control.link(connected, self._selected_port)
        if connected:
            self._motor.reset()
            self._last_probe_done_revision = self._motor.probe_done_revision
            self._last_turn_probe_done_revision = self._motor.turn_probe_done_revision
            self._last_motor_session_revision = self._motor.session_revision
        else:
            self._pending_after_reset = None
            self._motor.disconnected()
        self._calibration.connection(connected, self._selected_port)
        self._grayscale.set_connected(connected)
        self._connected = connected
        self._connecting = False
        self._status_text = f"已连接 · {status}" if connected else status
        self._log_path = log_path
        self._imu_model.setConnected(connected)
        if connected:
            self.notification.emit(f"已连接 {status}，正在保存原始日志")
        elif status.startswith("连接失败"):
            self._last_error = status
            self.notification.emit(status)
        self.changed.emit()

    @Slot(str)
    def _on_worker_error(self, message: str) -> None:
        self._last_error = message
        self.notification.emit(message)
        self.changed.emit()

    @Slot(int, int, str)
    def _on_write_completed(self, written: int, requested: int, error: str) -> None:
        if error:
            self._last_error = error
            self.notification.emit(f"发送失败：{error}")
        else:
            self._tx_bytes += written
            if written != requested:
                self.notification.emit(f"发送不完整：已写入 {written}/{requested} 字节")
        self.changed.emit()
