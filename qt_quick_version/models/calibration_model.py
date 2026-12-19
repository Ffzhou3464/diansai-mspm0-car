"""ICAL 校准状态机；请求序号先持久化，再提交串口。"""
import time
from PySide6.QtCore import QObject, Property, Signal, Slot, QSettings
from backend.calibration_protocol import describe

STATES = {'IDLE':'空闲', 'SAMPLING':'采样中', 'SAVED':'参数已保存', 'MOTION':'稳定性检查未通过', 'TIMEOUT':'采样超时', 'SAVE_FAILED':'保存失败', 'CANCELLED':'已取消'}

class CalibrationModel(QObject):
    changed = Signal()
    def __init__(self, worker):
        super().__init__()
        self.worker = worker
        self.settings = QSettings('CompetitionMonitor', 'CalibrationRequests')
        self.port = ''; self.connected = False; self.pending = None
        self.active = 0; self.known = False; self.started = 0.0
        self.data = dict(state='未连接', diagnostic='等待设备诊断', diagnosticCode=None, samples=0, target=24960,
                         elapsed=0, ack='尚未发送', saved=False, loaded=False, storage=-10,
                         storageKnown=False, resultKnown=False, transport='', canStart=False, canCancel=False,
                         rxTransport='', txTransport='', canQuery=False, requestId=0, zScale='')

    @Property('QVariantMap', notify=changed)
    def status(self):
        return self.data

    def publish(self):
        self.data.update(canStart=self.connected and self.known and not self.active and self.pending is None
                         and self.data['state'] != '采样中',
                         canCancel=self.connected and bool(self.active) and self.pending is None,
                         canQuery=self.connected and self.pending is None)
        self.changed.emit()

    def connection(self, connected, port=''):
        self.connected = connected; self.port = port or self.port
        self.pending = None; self.known = False; self.active = 0; self.started = 0
        self.data.update(state='等待查询' if connected else '连接断开 · 结果未知', saved=False,
                         diagnostic='连接后请查询设备状态', diagnosticCode=None, ack='尚未发送', samples=0,
                         target=24960, elapsed=0, loaded=False, storage=-10,
                         storageKnown=False, resultKnown=False, transport='', rxTransport='', txTransport='')
        self.publish()
        if connected:
            self.query()

    def issue(self, action, suffix=''):
        if not self.connected or self.pending is not None:
            return
        key = 'next/' + self.port.encode('utf8').hex()
        try:
            rid = int(self.settings.value(key, 1))
            if not 1 <= rid <= 4294967295: raise ValueError('请求序号已耗尽')
            self.settings.setValue(key, str(rid+1)); self.settings.sync()
            if self.settings.status() != QSettings.Status.NoError: raise ValueError('无法保存请求序号')
        except (ValueError, TypeError) as exc:
            self.data['diagnostic'] = str(exc); self.publish(); return
        now = time.monotonic()
        self.pending = (rid, action, now)
        self.data.update(requestId=rid, ack='等待应答', saved=False)
        self.worker.request_send(f'ICAL,{action},{rid}{suffix}\n'.encode('ascii'))
        if action == 'START':
            self.data['resultKnown'] = False
            self.started = now; self.active = rid; self.data['state'] = '等待开始确认'
        self.publish()

    @Slot()
    def query(self): self.issue('STATUS')

    @Slot()
    def start(self):
        if self.data['canStart']: self.issue('START', ',60000')

    @Slot()
    def cancel(self):
        if self.data['canCancel']: self.issue('CANCEL', f',{self.active}')

    @Slot()
    def resetAttitude(self):
        if self.data['canQuery']:
            self.issue('RESET_ATT')

    @Slot()
    def getZScale(self):
        if self.data['canQuery']:
            self.issue('GET_ZSCALE')

    @Slot(str)
    def setZScale(self, scale_text):
        if not self.data['canQuery']:
            return
        try:
            scale = float(str(scale_text).strip())
            scale_e4 = int(round(scale * 10000.0))
            if not 5000 <= scale_e4 <= 20000:
                raise ValueError('Z 轴缩放系数须在 0.5000～2.0000 之间')
        except (TypeError, ValueError) as exc:
            self.data['diagnostic'] = f'ZSCALE 输入无效：{exc}'
            self.publish()
            return
        self._pending_zscale = f'{scale_e4 / 10000.0:.4f}'
        self.issue('SET_ZSCALE', f',{scale_e4}')

    def tick(self):
        now = time.monotonic()
        if self.pending:
            rid, action, sent = self.pending
            if now-sent >= .05 and self.data['ack'] == '等待应答':
                self.data['ack'] = '超过 50 ms · 结果未知，继续等待应答'
                self.publish()
            if now-sent >= 1:
                self.pending = None
                self.known = False
                self.data.update(ack='应答超时 · 请查询状态，勿重复开始', state='结果未知')
                self.publish()
        if self.started and now-self.started > 245:
            self.started = 0; self.known = False
            self.data.update(state='最终结果等待超时 · 请查询状态')
            self.publish()

    def _refresh_transport(self):
        self.data['transport'] = '；'.join(
            text for text in (self.data['rxTransport'], self.data['txTransport']) if text
        )

    @Slot(str, float)
    def receive(self, line, received_at):
        if not self.connected: return
        if line.startswith('BOOT IMU_CAL_V1'):
            self.connection(True, self.port)
            self.data['diagnostic'] = '检测到设备启动，请查询状态后再操作'
            self.publish(); return
        f = line.split(',')
        try:
            if f[0] == 'IERR' and len(f) == 5 and f[1] == '1':
                rid, code, detail = map(int, f[2:])
                if not 0 <= rid <= 4294967295 or code < 0 or not -(2**63) <= detail < 2**63: return
                if not (rid == 0 and code == 0 and self.data['diagnosticCode'] not in (None, 0)):
                    self.data.update(diagnostic=describe(code, detail), diagnosticCode=code)
                self.publish(); return
            if f[0] == 'ITX' and len(f) == 5 and f[1:3] == ['1','0']:
                high, low = map(int, f[3:])
                if not all(0 <= n <= 4294967295 for n in (high, low)): return
                self.data['txTransport'] = f'发送入队失败累计：高优先级 {high}，普通 {low}（含重试）'
                self._refresh_transport()
                self.publish(); return
            if f[0] == 'IRX' and len(f) == 5 and f[1:3] == ['1','0']:
                hw, full = map(int, f[3:])
                if not all(0 <= n <= 4294967295 for n in (hw, full)): return
                self.data['rxTransport'] = f'接收错误累计：硬件错误 {hw}，缓冲区满 {full}'
                self._refresh_transport()
                self.publish(); return
            if f[0] != 'ICAL': return
            rid = int(f[2])
            pending = self.pending
            match = pending is not None and rid == pending[0]
            if f[1] in ('ACK','ERR'):
                if not match: return
                if f[1] == 'ACK' and (len(f) != 5 or f[3] != pending[1]): return
                if f[1] == 'ERR' and len(f) != 4: return
                reason = f[-1]
                if reason != 'ACCEPTED' and not (reason.startswith('E') and reason[1:].isdigit()): return
                ms = max(0, (received_at-pending[2])*1000)
                self.data['ack'] = f'{ms:.2f} ms · ' + ('达标' if ms < 50 else '超过 50 ms')
                self.pending = None
                if reason != 'ACCEPTED':
                    code = int(reason[1:])
                    self.data.update(state='请求被拒绝', diagnostic=describe(code), diagnosticCode=code)
                    if pending[1] == 'START': self.active = 0; self.started = 0; self.known = False
                elif pending[1] == 'START': self.data['state'] = '采样中'
                elif pending[1] == 'CANCEL': self.data['state'] = '取消已接受 · 等待最终结果'
                elif pending[1] == 'RESET_ATT':
                    self.data.update(state='姿态已归零', diagnostic='姿态参考已重置', diagnosticCode=0)
                elif pending[1] == 'SET_ZSCALE':
                    val = getattr(self, '_pending_zscale', self.data.get('zScale', ''))
                    self.data.update(zScale=val, diagnostic=f'ZSCALE 已写入：{val}', diagnosticCode=0)
            elif f[1] == 'ZSCALE' and len(f) == 4:
                if not match or pending[1] != 'GET_ZSCALE': return
                scale_e4 = int(f[3])
                if not 5000 <= scale_e4 <= 20000: return
                ms = max(0, (received_at-pending[2])*1000)
                self.pending = None
                self.data.update(zScale=f'{scale_e4 / 10000.0:.4f}',
                                 ack=f'查询 {ms:.2f} ms',
                                 diagnostic=f'已读取 ZSCALE：{scale_e4 / 10000.0:.4f}')
            elif f[1] in ('STATUS','PROGRESS','RESULT') and len(f) == 11:
                state = f[3]
                if state not in STATES or f[4] not in ('0','1') or f[5] not in ('0','1'): return
                storage, samples, target, elapsed, active = map(int, f[6:])
                if not all(0 <= n <= 4294967295 for n in (samples,target,elapsed,active)): return
                if f[1] == 'STATUS':
                    if not match or pending[1] != 'STATUS': return
                    ms = max(0, (received_at-pending[2])*1000)
                    self.data['ack'] = f'查询 {ms:.2f} ms'
                    self.pending = None; self.known = True
                    self.active = active if state == 'SAMPLING' else 0
                    if state == 'SAMPLING':
                        self.started = self.started or received_at
                    else:
                        self.started = 0
                else:
                    if rid != self.active or not self.active: return
                    if f[1] == 'RESULT':
                        self.active = 0; self.started = 0; self.known = True
                        self.data['resultKnown'] = True
                        if match and pending[1] == 'START': self.pending = None
                saved = f[1] == 'RESULT' and state == 'SAVED' and storage == 0
                self.data.update(state=STATES[state], samples=samples, target=target, elapsed=elapsed,
                                 saved=saved, loaded=f[5]=='1', storage=storage,
                                 storageKnown=True)
                if state == 'SAVED' and not saved:
                    self.data['state'] = '设备报告已保存（非本次保存确认）'
            else: return
        except (ValueError, IndexError, OverflowError): return
        self.publish()
