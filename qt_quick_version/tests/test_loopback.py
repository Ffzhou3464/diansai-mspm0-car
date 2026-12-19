import base64
import json
import threading
import time
from pathlib import Path
from PySide6.QtCore import Qt
from backend.log_cleanup import collect_logs, delete_logs
from backend.serial_worker import SerialWorker


def test_loopback_logs_exact_bytes(tmp_path):
    worker = SerialWorker(tmp_path)
    payload = b'IMU,1,10000,1,2,3,4,5,6,25,1,1\n'
    worker.start()
    try:
        worker.request_open('loop://', 460800)
        deadline = time.monotonic() + 3
        while worker._serial is None and time.monotonic() < deadline:
            time.sleep(.01)
        assert worker._serial is not None
        worker.request_send(payload)
        received = b''
        while len(received) < len(payload) and time.monotonic() < deadline:
            chunks, dropped = worker.take_batch()
            assert not dropped
            received += b''.join(chunks)
            time.sleep(.01)
        assert received == payload
    finally:
        worker.shutdown()
    events = [json.loads(x) for x in next(tmp_path.glob('*.jsonl')).read_text(encoding='utf8').splitlines()]
    assert [e['direction'] for e in events] == ['open', 'tx', 'rx', 'close']
    assert base64.b64decode(events[2]['bytes_base64']) == payload
    assert next(tmp_path.glob('*.rx.bin')).read_bytes() == payload


def test_worker_dispatches_commands_before_polling_and_wakes_on_requests(tmp_path):
    worker = SerialWorker(tmp_path)
    order = []
    worker._process_commands = lambda: order.append('commands')
    worker._send_motor_request = lambda: order.append('motor')
    worker._poll_serial = lambda: order.append('poll') or False

    worker.request_send(b'PING\n')
    assert worker._wake_event.is_set()
    worker._wake_event.clear()
    assert worker._run_once() is False
    assert order == ['commands', 'motor', 'poll']


def test_poll_serial_reports_success_after_enqueuing_received_data(tmp_path):
    class ReadableConnection:
        def __init__(self, payload):
            self.payload = payload

        @property
        def in_waiting(self):
            return len(self.payload)

        def read(self, size):
            data, self.payload = self.payload[:size], self.payload[size:]
            return data

    worker = SerialWorker(tmp_path)
    payload = b'IMU,1,10000,1,2,3,4,5,6,25,1,1\n'
    worker._serial = ReadableConnection(payload)

    assert worker._poll_serial() is True
    chunks, dropped, _ = worker.take_timed_batch()
    assert not dropped
    assert [data for data, _ in chunks] == [payload]


def test_open_failures_leave_no_log_pair_and_close_opened_port(tmp_path):
    failed_dir = tmp_path / 'open-fails'
    failed = SerialWorker(failed_dir, serial_factory=lambda *args, **kwargs: (_ for _ in ()).throw(OSError('open failed')))
    failed._open_connection('COM_MISSING', 460800)
    assert failed._log_path == '' and list(failed_dir.glob('*')) == []

    blocked_directory = tmp_path / 'not-a-directory'
    blocked_directory.write_text('file', encoding='utf-8')

    class Connection:
        closed = False

        def close(self):
            self.closed = True

    errors = []
    connection = Connection()
    worker = SerialWorker(blocked_directory, serial_factory=lambda *args, **kwargs: connection)
    worker.errorOccurred.connect(errors.append)
    worker._open_connection('COM_TEST', 460800)
    assert not connection.closed and worker._serial is connection and worker._log_path == ''
    assert any('日志目录不可写' in msg for msg in errors)
    worker._close_connection()
    assert connection.closed and worker._serial is None
    assert list(tmp_path.glob('not-a-directory*')) == [blocked_directory]


def test_shutdown_waits_for_log_cleanup_without_emitting_finished(tmp_path, monkeypatch):
    started = threading.Event()
    release = threading.Event()
    finished = []
    worker = SerialWorker(tmp_path)
    worker.logCleanupFinished.connect(finished.append)

    def slow_delete(files, errors):
        started.set()
        release.wait(1)
        return 'cleaned'

    monkeypatch.setattr('backend.serial_worker.delete_logs', slow_delete)
    worker._clear_logs()
    assert started.wait(1)
    release_timer = threading.Timer(0.02, release.set)
    release_timer.start()
    worker.shutdown()
    release_timer.join()

    assert worker._cleanup_thread is None
    assert finished == []


def test_loopback_control_line_carries_write_completion_timestamp(tmp_path):
    worker = SerialWorker(tmp_path)
    received = []
    worker.motorControlReceived.connect(lambda line, received_at, sent_at:
                                       received.append((line, received_at, sent_at)),
                                       Qt.ConnectionType.DirectConnection)
    worker.start()
    try:
        worker.request_open('loop://', 460800)
        deadline = time.monotonic() + 3
        while worker._serial is None and time.monotonic() < deadline:
            time.sleep(.005)
        assert worker._serial is not None
        worker.request_send(b'MCTL,1,1,STATUS\n')
        while not received and time.monotonic() < deadline:
            time.sleep(.005)
        assert received
        line, received_at, sent_at = received[0]
        assert line == 'MCTL,1,1,STATUS'
        assert 0 < sent_at <= received_at
    finally:
        worker.shutdown()


def test_clear_logs_rotates_active_pair_and_keeps_the_port_open(tmp_path):
    active_dir = tmp_path / 'current'
    legacy_dir = tmp_path / 'legacy'
    legacy_dir.mkdir()
    old_files = [legacy_dir / name for name in (
        '20261117_090000_000001.jsonl', '20261117_090000_000001.rx.bin',
        'direct_latency_20261117_01.json',
    )]
    export = legacy_dir / 'export.csv'
    for path in [*old_files, export]:
        path.write_bytes(b'historical')
    worker = SerialWorker(active_dir, additional_log_directories=(legacy_dir,))

    def until(check):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if check():
                return
            time.sleep(.01)
        raise AssertionError('串口日志操作超时')

    worker.start()
    try:
        worker.request_open('loop://', 460800)
        until(lambda: worker._serial is not None and worker.log_path)
        connection = worker._serial
        previous = Path(worker.log_path)
        worker.request_send(b'old\n')
        until(lambda: previous.with_suffix('.rx.bin').read_bytes() == b'old\n')

        assert worker.request_clear_logs()
        until(lambda: not any(path.exists() for path in (
            previous, previous.with_suffix('.rx.bin'), *old_files
        )))
        current = Path(worker.log_path)
        assert current != previous and worker._serial is connection
        assert export.read_bytes() == b'historical'

        worker.request_send(b'new\n')
        until(lambda: current.with_suffix('.rx.bin').read_bytes() == b'new\n')
    finally:
        worker.shutdown()
    events = [json.loads(row) for row in current.read_text(encoding='utf8').splitlines()]
    assert [row['direction'] for row in events] == ['open', 'tx', 'rx', 'close']
    assert events[0]['port'] == 'loop://' and events[0]['baud'] == 460800


def test_cleanup_keeps_going_when_one_file_is_locked(tmp_path, monkeypatch):
    locked = tmp_path / 'held.jsonl'
    removable = tmp_path / 'old.rx.bin'
    export = tmp_path / 'export.csv'
    child_directory = tmp_path / 'other'
    child_directory.mkdir()
    child_log = child_directory / 'isolated.jsonl'
    for path in (locked, removable, export, child_log):
        path.touch()

    unlink = Path.unlink

    def simulated_unlink(path):
        if path == locked:
            raise PermissionError(13, '文件正在使用')
        unlink(path)

    files, errors = collect_logs((tmp_path,))
    monkeypatch.setattr(Path, 'unlink', simulated_unlink)
    message = delete_logs(files, errors)
    assert '已删除 1 个文件，1 项失败' in message and locked.name in message
    assert not removable.exists()
    assert locked.exists() and export.exists() and child_log.exists()
