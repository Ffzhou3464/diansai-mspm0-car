"""用串口线程的接收时间模拟单向断流，无需启动串口线程。"""
import time

import pytest
from PySide6.QtCore import QSettings

from backend.serial_worker import SerialWorker
from models.imu_model import ImuModel
from models.serial_model import SerialModel


@pytest.fixture
def monitor(tmp_path, monkeypatch):
    monkeypatch.setattr(SerialWorker, 'start', lambda self: None)
    serial = SerialModel(ImuModel(), tmp_path, demo_mode=True)
    serial._connected = True
    control = serial.motorControl
    control.settings = QSettings(str(tmp_path / 'motor.ini'), QSettings.Format.IniFormat)
    control.connected = True
    control.port = 'TEST'
    try:
        yield serial
    finally:
        serial.shutdown()


def complete(control, action, payload, received_at):
    control.issue(action)
    request_id = control.pending[0]
    control.receive(f'MCTL,1,{request_id},{action},OK,{payload}', received_at)


def test_feedback_watchdog_waits_for_owned_motion_then_stops_once(monitor):
    control = monitor.motorControl
    worker = monitor._worker
    sent = []
    worker._send_bytes = sent.append
    now = time.monotonic()
    complete(control, 'STATUS', '1,0,1,0,0,0,0,0,500', now - 1)
    monitor.drain()
    assert worker._motor_stop is None
    complete(control, 'START', '1,1,1,0,100,100,0,0,500', now - 1)
    monitor.drain()
    assert not control.heartbeat and not worker._motor_ping
    assert not control.view['statusKnown']
    assert '反馈超时' in control.message
    worker._send_motor_request()
    monitor.drain()
    worker._send_motor_request()
    assert len(sent) == 1 and sent[0].endswith(b',STOP\n')


def test_confirmed_stop_unlocks_controls_without_terminal_motion_frame(monitor):
    now = time.monotonic()
    control = monitor.motorControl
    complete(control, 'SEQSTART', '1,1,1,0,0,0,0,0,500', now - .2)
    active = b'MMOT,1,4,1,0,900,400,500\nMSEQ,1,1,0,1,2,4\n'
    monitor._worker._display_queue.put_nowait((active, now - .1))
    monitor.drain()
    assert control.motion_active and monitor.motor.summary['seqActive']
    control.stop()
    rid = control.pending[0]
    control.receive(f'MCTL,1,{rid},STOP,OK,1,0,1,0,0,0,0,0,500', now)
    delayed = b'MPID,1,6,60000,10000,1,1,0,0,0,0,0,0,0,0,0\n' + active
    monitor._worker._display_queue.put_nowait((delayed, now - .05))
    monitor.drain()
    assert not control.heartbeat and not control.motion_active
    assert control.view['canEdit'] and not monitor.motor.summary['seqActive']
    assert not monitor.motor.summary['motionActive']


def test_wait_uses_new_mpid_not_gui_time_or_other_traffic(monitor, monkeypatch):
    control = monitor.motorControl
    worker = monitor._worker
    current = 10.0
    monkeypatch.setattr(time, 'monotonic', lambda: current)
    complete(control, 'SEQSTART', '1,1,1,0,0,0,0,0,500', current)
    current = 10.46
    frame = b'MPID,1,5,50000,10000,0,1,0,0,0,0,0,0,0,0,0\n'
    worker._display_queue.put_nowait((b'MMOT,1,4,1,0,900,400,500\n' + frame[:18], 10.2))
    worker._display_queue.put_nowait((frame[18:], 10.4))
    monitor.drain()
    assert control.heartbeat and control.motion_active
    assert control.last_feedback_at == 10.4
    current = 10.91
    worker._display_queue.put_nowait((frame + b'MPID,1,invalid\nIMU,other\n', 10.9))
    monitor.drain()
    assert not control.heartbeat and worker._motor_stop.endswith(b',STOP\n')
    assert all(monitor.motor.summary[name] == '—' for name in ('a', 'b', 'dutyA', 'filteredRpmB'))
    worker._display_queue.put_nowait((frame.replace(b',5,50000,', b',6,60000,'), current))
    monitor.drain()
    assert not control.heartbeat and not worker._motor_ping


@pytest.mark.parametrize(('action', 'payload'), [
    ('ODOMRESET', '1,0,1,0,0,0,0,0,500'),
    ('SETENC', '1496,1496,0,0,0,0,0,0'),
])
def test_odometry_expires_separately_and_ignores_pre_reset_queue(monitor, action, payload):
    now = time.monotonic()
    model = monitor.motor
    frame = b'MODOM,1,103000,0,0,300,299,301,0,0\n'
    model.feed_timed([(frame, now - 1)])
    assert not model.summary['odomFresh']
    model.feed_timed([(frame, now - .2)])
    assert not model.summary['odomFresh']  # 重发相同设备时间不代表重新采样。
    model.feed_timed([(frame.replace(b'103000', b'203000'), now - .1)])
    assert model.summary['odomFresh'] and not model.summary['odomValid']
    complete(monitor.motorControl, action, payload, now)
    assert not model.summary['odomFresh']
    model.feed_timed([(frame.replace(b'103000', b'303000'), now - .05)])
    assert model.summary['odomDistMm'] is None
    model.feed_timed([(frame.replace(b'103000', b'403000'), now + .01)])
    assert model.summary['odomFresh']
    monitor._on_connection_changed(False, '', '')
    assert not model.summary['odomFresh']
