import time
import pytest
from PySide6.QtCore import QSettings
from backend.calibration_protocol import ControlLines, describe
from models.calibration_model import CalibrationModel

class Worker:
    def __init__(self): self.sent=[]
    def request_send(self,data): self.sent.append(data)

def model(tmp_path):
    w=Worker(); m=CalibrationModel(w)
    m.settings=QSettings(str(tmp_path/'ids.ini'), QSettings.Format.IniFormat)
    m.connection(True,'TEST')
    rid, action, sent = m.pending
    m.receive(f'ICAL,STATUS,{rid},IDLE,1,0,0,0,24960,0,0', sent + .001)
    return m,w

def status(m, state='IDLE', active=0):
    m.query(); rid=m.pending[0]
    m.receive(f'ICAL,STATUS,{rid},{state},1,1,0,0,24960,0,{active}',time.monotonic())

def test_fragment_and_bound():
    p=ControlLines()
    assert p.feed(b'IMU,log\nICAL,ACK,')==[]
    assert p.feed(b'2,START,ACCEPTED\r\n')==['ICAL,ACK,2,START,ACCEPTED']
    assert p.feed(b'x'*2000+b'\nIERR,1,2,1002,-3\n')==['IERR,1,2,1002,-3']
    assert p.feed(b'IRX,1,0,3,4\n')==['IRX,1,0,3,4']

def test_start_ack_saved(tmp_path):
    m,w=model(tmp_path); status(m); m.start(); rid=m.active; sent=m.pending[2]
    assert w.sent[-1]==f'ICAL,START,{rid},60000\n'.encode()
    m.receive(f'ICAL,ACK,{rid},START,ACCEPTED',sent+.02)
    assert '20.00 ms' in m.status['ack'] and not m.status['saved']
    m.receive(f'ICAL,PROGRESS,{rid},SAMPLING,1,0,0,100,24960,250,{rid}',sent+.25)
    assert m.status['samples']==100
    m.receive(f'ICAL,RESULT,{rid},SAVED,1,0,0,24960,24960,60000,{rid}',sent+60)
    assert m.status['saved'] and m.status['canStart']

def test_reject_error_and_unknown(tmp_path):
    m,w=model(tmp_path); status(m); m.start(); rid=m.active
    m.receive(f'ICAL,ACK,{rid},START,E1002',time.monotonic())
    m.receive(f'IERR,1,{rid},1002,-3',time.monotonic())
    assert '芯片 ID 不匹配' in m.status['diagnostic'] and not m.status['saved']
    assert '未知错误' in describe(9999)
    assert '不是设备故障' in describe(3003)


def test_rx_tx_diagnostics_and_background_zero_do_not_replace_error(tmp_path):
    m,w=model(tmp_path)
    m.receive('IRX,1,0,3,4',time.monotonic())
    rx = m.status['rxTransport']
    m.receive('ITX,1,0,5,6',time.monotonic())
    assert m.status['rxTransport'] == rx and '普通 6' in m.status['txTransport']
    assert '接收错误累计' in m.status['transport'] and '发送入队失败累计' in m.status['transport']

    m.receive('IERR,1,0,4003,7',time.monotonic())
    diagnostic = m.status['diagnostic']
    m.receive('IERR,1,0,0,0',time.monotonic())
    assert m.status['diagnostic'] == diagnostic and m.status['diagnosticCode'] == 4003

    assert '姿态解算异常' in describe(1007)
    assert '串口接收硬件错误' in describe(4003)
    assert '缓冲区满' in describe(4004)

@pytest.mark.parametrize(('detail', 'reason'), [
    (1, '底盘移动'), (11, 'X 轴角速度'), (12, 'Y 轴角速度'), (13, 'Z 轴角速度'),
    (20, '重力模长异常'), (31, 'X 轴陀螺仪方差'), (32, 'Y 轴陀螺仪方差'),
    (33, 'Z 轴陀螺仪方差'), (41, 'X 轴加速度方差'), (42, 'Y 轴加速度方差'),
    (43, 'Z 轴加速度方差'), (50, '温升超过 2°C'), (60, '传感器量程饱和'),
])
def test_calibration_motion_detail_has_chinese_reason(detail, reason):
    diagnostic = describe(3001, detail)
    assert reason in diagnostic
    assert f'detail={detail}' in diagnostic

def test_status_diagnostic_not_query_failure(tmp_path):
    m,w=model(tmp_path); status(m)
    m.receive('IERR,1,1,1102,-6',time.monotonic())
    assert m.status['canStart'] and not m.status['saved']

def test_timeout_no_automatic_restart(tmp_path):
    m,w=model(tmp_path); status(m); m.start()
    rid, action, sent=m.pending; m.pending=(rid,action,sent-2)
    count=len(w.sent); m.tick()
    assert len(w.sent)==count and not m.status['canStart'] and m.status['canQuery']

def test_cancel_and_persist(tmp_path):
    m,w=model(tmp_path); status(m); m.start(); rid=m.active
    m.receive(f'ICAL,ACK,{rid},START,ACCEPTED',time.monotonic()); m.cancel(); cid=m.pending[0]
    assert w.sent[-1]==f'ICAL,CANCEL,{cid},{rid}\n'.encode()
    m.receive(f'ICAL,ACK,{cid},CANCEL,ACCEPTED',time.monotonic())
    m.receive(f'ICAL,RESULT,{rid},CANCELLED,1,0,0,10,24960,50,{rid}',time.monotonic())
    assert m.status['state']=='已取消' and not m.status['saved']
    fresh,w2=model(tmp_path); fresh.query(); assert fresh.pending[0]>cid

def test_boot_and_invalid(tmp_path):
    m,w=model(tmp_path); status(m); m.start()
    m.receive('ICAL,RESULT,2,SAVED,1,0,0,-1,24960,60000,2',time.monotonic())
    assert not m.status['saved']
    m.receive('BOOT IMU_CAL_V1 init=0 code=0',time.monotonic())
    assert not m.status['canStart'] and m.pending[1] == 'STATUS'
    assert w.sent[-1].startswith(b'ICAL,STATUS,')


def test_connection_and_boot_automatically_query_status(tmp_path):
    w = Worker(); m = CalibrationModel(w)
    m.settings = QSettings(str(tmp_path / 'auto.ini'), QSettings.Format.IniFormat)
    m.connection(True, 'TEST')
    assert m.pending[1] == 'STATUS'
    assert w.sent[-1] == b'ICAL,STATUS,1\n'
    m.receive('ICAL,STATUS,1,IDLE,1,0,0,0,24960,0,0', m.pending[2] + .001)
    m.receive('BOOT IMU_CAL_V1 init=1 code=0', time.monotonic())
    assert m.pending[1] == 'STATUS'
    assert w.sent[-1] == b'ICAL,STATUS,2\n'


def test_reset_attitude_request_and_ack(tmp_path):
    m, w = model(tmp_path)
    m.resetAttitude()
    rid, action, sent = m.pending
    assert action == 'RESET_ATT'
    assert w.sent[-1] == f'ICAL,RESET_ATT,{rid}\n'.encode()
    m.receive(f'ICAL,ACK,{rid},RESET_ATT,ACCEPTED', sent + .012)
    assert m.pending is None
    assert m.status['state'] == '姿态已归零'
    assert m.status['diagnostic'] == '姿态参考已重置'

    m.resetAttitude()
    rid, action, sent = m.pending
    m.receive(f'ICAL,ACK,{rid},RESET_ATT,E2009', sent + .01)
    assert m.status['diagnosticCode'] == 2009


def test_connection_change_clears_device_specific_calibration_state(tmp_path):
    m,w=model(tmp_path)
    status(m)
    m.start()
    rid=m.active
    m.receive(f'ICAL,PROGRESS,{rid},SAMPLING,1,1,25,120,24960,500,{rid}',time.monotonic())
    m.receive('ITX,1,0,4,7',time.monotonic())
    assert m.status['samples'] == 120 and m.status['loaded']
    assert m.status['storageKnown'] and m.status['transport']

    m.connection(False, 'OTHER')
    assert m.status['samples'] == 0
    assert m.status['target'] == 24960 and m.status['elapsed'] == 0
    assert not m.status['loaded'] and not m.status['saved']
    assert m.status['storage'] == -10 and not m.status['storageKnown']
    assert not m.status['transport']


def test_idle_status_clears_old_start_timeout_clock(tmp_path):
    m, _ = model(tmp_path)
    status(m)
    m.start()
    rid, action, sent = m.pending
    m.pending = (rid, action, sent - 2)
    m.started = time.monotonic() - 2
    m.tick()
    assert m.pending is None and m.started > 0

    m.query()
    query_id = m.pending[0]
    received_at = time.monotonic()
    m.receive(
        f'ICAL,STATUS,{query_id},IDLE,1,0,0,0,24960,0,0',
        received_at,
    )
    assert m.started == 0
    m.tick()
    assert m.status['state'] == '空闲'


def test_sampling_status_starts_timeout_clock_when_missing(tmp_path):
    m, _ = model(tmp_path)
    m.query()
    query_id = m.pending[0]
    received_at = time.monotonic()
    m.receive(
        f'ICAL,STATUS,{query_id},SAMPLING,1,0,0,100,24960,500,{query_id}',
        received_at,
    )
    assert m.started == received_at


def test_result_storage_state_is_current_even_when_loaded_is_true(tmp_path):
    m, _ = model(tmp_path)
    status(m)
    m.start()
    rid = m.active
    sent = m.pending[2]
    m.receive(f'ICAL,ACK,{rid},START,ACCEPTED', sent + 0.01)
    m.receive(
        f'ICAL,RESULT,{rid},SAVE_FAILED,1,1,321,120,24960,60000,{rid}',
        sent + 60,
    )
    assert m.status['resultKnown']
    assert m.status['state'] == '保存失败'
    assert m.status['loaded']
    assert m.status['storage'] == 321
    assert not m.status['saved']
