"""串口读取线程和原始日志写入；不接触任何界面对象。"""
from __future__ import annotations

import base64
import datetime as dt
import json
import queue
import threading
import time
from pathlib import Path
from typing import Any, BinaryIO, Callable, TextIO

import serial
from PySide6.QtCore import QThread, Signal
from backend.calibration_protocol import ControlLines
from backend.log_cleanup import collect_logs, delete_logs


class SerialWorker(QThread):
    """串口由本线程独占；日志先于显示队列写入。"""

    connectionChanged = Signal(bool, str, str)
    errorOccurred = Signal(str)
    writeCompleted = Signal(int, int, str)
    controlReceived = Signal(str, float)
    motorControlReceived = Signal(str, float, float)
    logPathChanged = Signal(str)
    logCleanupFinished = Signal(str)

    def __init__(
        self,
        log_directory: Path,
        queue_capacity: int = 1500,
        serial_factory: Callable[..., Any] | None = None,
        *,
        additional_log_directories: tuple[Path, ...] = (),
    ) -> None:
        super().__init__()
        self.log_directory = Path(log_directory)
        self._log_directories = tuple(dict.fromkeys(
            Path(directory).absolute() for directory in (self.log_directory, *additional_log_directories)
        ))
        self._cleanup_thread: threading.Thread | None = None
        self._cleanup_lock = threading.Lock()
        self._serial_factory = serial_factory or serial.serial_for_url
        self._commands: queue.Queue[tuple[Any, ...]] = queue.Queue(maxsize=256)
        self._display_queue: queue.Queue[tuple[bytes, float]] = queue.Queue(maxsize=queue_capacity)
        self._queue_lock = threading.Lock()
        self._gap_pending = False
        self._dropped_bytes = 0
        self._dropped_at_line_boundary = False
        self._stop_event = threading.Event()
        self._wake_event = threading.Event()
        self._port: str | None = None
        self._baud = 460800
        self._serial: serial.Serial | None = None
        self._jsonl = None
        self._raw = None
        self._log_path = ""
        self._control_lines = ControlLines()
        self._motor_lock = threading.Lock()
        self._motor_command = None
        self._motor_stop = None
        self._motor_ping = False
        self._last_motor_write_completed_at = 0.0
        self._last_flush_at = 0.0

    def request_open(self, port: str, baud: int) -> None:
        self._enqueue_command(("open", port, baud))

    def request_close(self) -> None:
        self._enqueue_command(("close",))

    def request_send(self, data: bytes) -> None:
        self._enqueue_command(("send", data))

    def request_clear_logs(self) -> bool:
        return self._enqueue_command(("clear_logs",))

    def request_motor(self, data: bytes, stop: bool = False) -> None:
        with self._motor_lock:
            if stop:
                self._motor_stop = data
                self._motor_command = None
                self._motor_ping = False
            else:
                self._motor_command = (data, time.monotonic() + .35)
        self._wake_event.set()

    def set_motor_ping(self, enabled: bool) -> None:
        with self._motor_lock:
            self._motor_ping = enabled
        if enabled:
            self._wake_event.set()

    def clear_motor_requests(self) -> None:
        with self._motor_lock:
            self._motor_stop = self._motor_command = None
            self._motor_ping = False

    def _send_motor_request(self) -> None:
        with self._motor_lock:
            data = self._motor_stop
            if data is not None:
                self._motor_stop = None
            elif self._motor_command is not None:
                (command, deadline), self._motor_command = self._motor_command, None
                if time.monotonic() < deadline:
                    data = command
            elif self._motor_ping:
                self._motor_ping = False
                data = b"MCTL,1,0,PING\n"
        if data is not None:
            self._send_bytes(data)

    def shutdown(self) -> None:
        with self._cleanup_lock:
            self._stop_event.set()
            self._wake_event.set()
            cleanup_thread = self._cleanup_thread
        if self.isRunning() and not self.wait(3000):
            self.requestInterruption()
            self.wait(1000)
        if cleanup_thread is not None and cleanup_thread is not threading.current_thread():
            cleanup_thread.join(3.0)

    def take_batch(self, limit: int = 200) -> tuple[list[bytes], int]:
        chunks, dropped, _ = self.take_timed_batch(limit)
        return [data for data, _ in chunks], dropped

    def take_timed_batch(self, limit: int = 200) -> tuple[list[tuple[bytes, float]], int, bool]:
        """返回带单调接收时间的数据块，以及其后的缺口和行边界。"""
        chunks: list[tuple[bytes, float]] = []
        for _ in range(limit):
            try:
                chunks.append(self._display_queue.get_nowait())
            except queue.Empty:
                break

        dropped = 0
        at_line_boundary = False
        with self._queue_lock:
            # 仅在丢失区间前的缓存全部取完后恢复显示，保证断点顺序。
            if self._gap_pending and self._display_queue.empty():
                dropped = self._dropped_bytes
                at_line_boundary = self._dropped_at_line_boundary
                self._dropped_bytes = 0
                self._gap_pending = False
        return chunks, dropped, at_line_boundary

    @property
    def queue_size(self) -> int:
        return self._display_queue.qsize()

    @property
    def log_path(self) -> str:
        return self._log_path

    def _enqueue_command(self, command: tuple[Any, ...]) -> bool:
        try:
            self._commands.put_nowait(command)
        except queue.Full:
            self.errorOccurred.emit("串口命令队列已满")
            return False
        self._wake_event.set()
        return True

    def run(self) -> None:
        while not self._stop_event.is_set():
            self._wake_event.clear()
            received = self._run_once()
            now = time.monotonic()
            if self._serial is not None and now - self._last_flush_at >= 0.25:
                self._flush_logs()
                self._last_flush_at = now
            if received or not self._commands.empty() or self._has_pending_motor_request():
                continue
            # Event 可被跨线程请求立即唤醒；连接空闲时短暂等待，避免忙轮询。
            self._wake_event.wait(.002 if self._serial is not None else .1)
        self._close_connection()

    def _run_once(self) -> bool:
        # 先处理控制/用户命令，避免接收与文件 flush 把动作请求排在后面。
        self._process_commands()
        self._send_motor_request()
        return self._poll_serial()

    def _has_pending_motor_request(self) -> bool:
        with self._motor_lock:
            return bool(self._motor_stop or self._motor_command or self._motor_ping)

    def _process_commands(self) -> None:
        for _ in range(16):
            self._send_motor_request()
            try:
                command = self._commands.get_nowait()
            except queue.Empty:
                return

            kind = command[0]
            if kind == "open":
                self._open_connection(str(command[1]), int(command[2]))
            elif kind == "close":
                self._close_connection()
            elif kind == "send":
                self._send_bytes(bytes(command[1]))
            elif kind == "clear_logs":
                self._clear_logs()

    def _create_log_files(self) -> tuple[Path, TextIO, BinaryIO]:
        self.log_directory.mkdir(parents=True, exist_ok=True)
        stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        summary_path = (self.log_directory / stamp).with_suffix(".jsonl")
        summary = summary_path.open("x", encoding="utf-8")
        try:
            raw = summary_path.with_suffix(".rx.bin").open("xb")
        except OSError:
            summary.close()
            summary_path.unlink(missing_ok=True)
            raise
        return summary_path, summary, raw

    def _clear_logs(self) -> None:
        with self._cleanup_lock:
            if self._cleanup_thread is not None:
                busy = True
            elif self._stop_event.is_set():
                return
            else:
                busy = False
                # 先固定待删除列表。清理期间重新连接或轮换时产生的文件不会进入列表。
                files, errors = collect_logs(self._log_directories)
                if self._serial is not None:
                    active_path = Path(self._log_path).absolute()
                    if active_path in files or active_path.with_suffix(".rx.bin") in files:
                        try:
                            self._rotate_logs()
                        except OSError as exc:
                            self.logCleanupFinished.emit(f"无法切换日志，清理未执行：{exc}")
                            return
                self._cleanup_thread = threading.Thread(
                    target=self._delete_logs, args=(files, errors)
                )
                self._cleanup_thread.start()
        if busy:
            self.logCleanupFinished.emit("日志正在清理，请稍后重试")

    def _rotate_logs(self) -> None:
        path, summary, raw = self._create_log_files()
        try:
            self._write_event(summary, "open", b"", port=self._port, baud=self._baud)
        except OSError:
            summary.close()
            raw.close()
            path.unlink(missing_ok=True)
            path.with_suffix(".rx.bin").unlink(missing_ok=True)
            raise
        try:
            self._event("close", b"")
        except OSError as exc:
            self.errorOccurred.emit(f"关闭旧日志时写入失败：{exc}")
        self._flush_logs()
        self._close_files()
        self._jsonl, self._raw, self._log_path = summary, raw, str(path)
        self.logPathChanged.emit(self._log_path)

    def _delete_logs(self, files: list[Path], errors: list[str]) -> None:
        message = None
        try:
            message = delete_logs(files, errors)
        finally:
            with self._cleanup_lock:
                if self._cleanup_thread is threading.current_thread():
                    self._cleanup_thread = None
                if message is not None and not self._stop_event.is_set():
                    self.logCleanupFinished.emit(message)

    def _open_connection(self, port: str, baud: int) -> None:
        if self._serial is not None:
            self._close_connection()

        connection = None
        path = None
        self._log_path = ""
        try:
            connection = self._serial_factory(
                port,
                baudrate=baud,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.1,
                write_timeout=1,
                dsrdtr=False,
                rtscts=False,
                xonxoff=False,
            )
            self._serial = connection
            try:
                path, self._jsonl, self._raw = self._create_log_files()
                self._log_path = str(path)
            except OSError as log_exc:
                path, self._jsonl, self._raw = None, None, None
                self._log_path = ""
                self.errorOccurred.emit(f"日志目录不可写，仅保持串口连接：{log_exc}")
            self._control_lines = ControlLines()
            self._last_motor_write_completed_at = 0.0
            self._last_flush_at = time.monotonic()
            self._port = port
            self._baud = baud
            self._event("open", b"", port=port, baud=baud)
            with self._queue_lock:
                self._gap_pending = False
                self._dropped_bytes = 0
                self._dropped_at_line_boundary = False
            while True:
                try:
                    self._display_queue.get_nowait()
                except queue.Empty:
                    break
            self.connectionChanged.emit(True, port, self._log_path)
        except Exception as exc:
            self._close_files()
            if connection is not None:
                try:
                    connection.close()
                except Exception as close_exc:
                    self.errorOccurred.emit(f"关闭串口失败：{close_exc}")
            self._serial = None
            self._port = None
            self._log_path = ""
            if path is not None:
                path.unlink(missing_ok=True)
                path.with_suffix(".rx.bin").unlink(missing_ok=True)
            self.logPathChanged.emit("")
            self.connectionChanged.emit(False, f"连接失败：{exc}", "")
            self.errorOccurred.emit(f"连接失败：{exc}")

    def _close_connection(self) -> None:
        self.clear_motor_requests()
        connection = self._serial
        if connection is None:
            self._close_files()
            return

        try:
            self._event("close", b"")
        except OSError as exc:
            self.errorOccurred.emit(f"关闭日志时写入失败：{exc}")
        self._flush_logs()
        try:
            connection.close()
        except Exception as exc:
            self.errorOccurred.emit(f"关闭串口失败：{exc}")
        self._serial = None
        self._port = None
        self._close_files()
        self.connectionChanged.emit(False, "未连接", "")

    def _send_bytes(self, data: bytes) -> None:
        connection = self._serial
        if connection is None:
            self.writeCompleted.emit(0, len(data), "串口未连接")
            return
        try:
            written = connection.write(data)
            if data.startswith(b"MCTL,1,") and b",0,PING\n" not in data:
                self._last_motor_write_completed_at = time.monotonic()
            self._event("tx", data[:written])
            self.writeCompleted.emit(written, len(data), "")
        except Exception as exc:
            self.writeCompleted.emit(0, len(data), str(exc))
            self.errorOccurred.emit(f"发送失败：{exc}")

    def _poll_serial(self) -> bool:
        connection = self._serial
        if connection is None:
            return False
        try:
            waiting = connection.in_waiting
            if waiting <= 0:
                return False
            data = connection.read(min(waiting, 4096))
            if not data:
                return False
            received_at = time.monotonic()

            # 原始日志在任何 UI 队列操作之前写出；队列满不影响原始数据保存。
            self._event("rx", data)
            if self._raw is not None:
                self._raw.write(data)

            for line in self._control_lines.feed(data):
                if line.startswith("BOOT IMU_CAL_V1"):
                    self.clear_motor_requests()
                self.controlReceived.emit(line, received_at)
                if line.startswith(("MCTL,1,", "BOOT IMU_CAL_V1")):
                    self.motorControlReceived.emit(
                        line, received_at, self._last_motor_write_completed_at
                    )

            with self._queue_lock:
                if not self._gap_pending:
                    try:
                        self._display_queue.put_nowait((data, received_at))
                        return True
                    except queue.Full:
                        self._gap_pending = True
                self._dropped_bytes += len(data)
                self._dropped_at_line_boundary = data.endswith(b"\n")
            return True
        except Exception as exc:
            self.errorOccurred.emit(f"串口接收失败：{exc}")
            self._flush_logs()
            self._close_connection()
            return False

    def _event(self, direction: str, data: bytes, **extra: Any) -> None:
        if self._jsonl is not None:
            self._write_event(self._jsonl, direction, data, **extra)

    @staticmethod
    def _write_event(stream: TextIO, direction: str, data: bytes, **extra: Any) -> None:
        record = {
            "time": dt.datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "direction": direction,
            "bytes_base64": base64.b64encode(data).decode("ascii"),
            **extra,
        }
        stream.write(json.dumps(record, ensure_ascii=False) + "\n")

    def _flush_logs(self) -> None:
        for stream_name in ("_jsonl", "_raw"):
            stream = getattr(self, stream_name)
            if stream is not None:
                try:
                    stream.flush()
                except OSError:
                    pass

    def _close_files(self) -> None:
        self._flush_logs()
        for stream_name in ("_jsonl", "_raw"):
            stream = getattr(self, stream_name)
            if stream is not None:
                try:
                    stream.close()
                except OSError:
                    pass
                setattr(self, stream_name, None)
