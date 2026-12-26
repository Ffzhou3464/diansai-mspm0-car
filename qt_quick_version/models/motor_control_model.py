"""MCTL v1 请求关联、保活与设备配置。"""
import json
import math
import time
from collections import deque
from decimal import Decimal, DecimalException

from PySide6.QtCore import QObject, Property, QSettings, Signal, Slot
from models.motor_model import (
    DZ_PROBE_FAILURES,
    MOTOR_FEEDBACK_TIMEOUT_S,
    STEP_ID_FAILURES,
    TURN_PROBE_FAILURES,
)
from backend.wheel_speed import DEFAULT_ENCODER_CPR, WHEEL_DIAMETER_MM, cm_s_to_centi_rpm, rpm_to_cm_s

MAX_ID = 0xffffffff
ERRORS = {
    1: '命令格式或请求编号不合规', 2: '板端不支持此协议版本',
    3: '请求编号过期或冲突，请核对设备与串口配置',
    4: '板端不支持此动作', 5: '速度环初始化未完成',
    6: '参数或转速超限、新限值低于当前目标，或死区与 PWM 上限冲突',
    7: '电机已使能，请先停止或查询状态',
    8: 'IMU 校准进行中，结束或取消后再启动',
    9: '测速反馈未就绪，请等待有效编码器数据',
    10: '双路目标均为零，请先设置目标转速',
    11: 'Flash 扇区擦除失败', 12: 'Flash 编程失败',
    13: 'Flash 读取或 ECC 检查失败', 14: '写后回读校验失败',
    15: '存在未知版本记录，板端拒绝覆盖',
}
STORE_SOURCES = {
    1: '上电已加载 Flash 参数', 2: '存储为空，上电使用默认值',
    3: '记录损坏，上电使用默认值', 4: '记录版本不支持，上电使用默认值',
    5: '读取异常，上电使用默认值',
}


def describe_encoder_cpr(encoder, store=None, default_cpr=DEFAULT_ENCODER_CPR):
    """返回板端实际 CPR 读数与默认 1768 的差异说明及告警等级。"""
    if not encoder or len(encoder) < 2:
        return f'板端编码器 CPR 待查询（默认 {default_cpr}）', 'unknown'
    cpr_a, cpr_b = int(encoder[0]), int(encoder[1])
    source_tag = ' · 来源：Flash' if store and store[0] == 1 else ''
    if cpr_a == default_cpr and cpr_b == default_cpr:
        return f'板端实际 CPR：A {cpr_a} / B {cpr_b}（与默认 {default_cpr} 一致）{source_tag}', 'match'

    def _fmt_diff(actual):
        delta = actual - default_cpr
        pct = delta / default_cpr * 100.0
        return f'{actual}（{delta:+d}，{pct:+.1f}%）'

    max_ratio = max(abs(cpr_a - default_cpr), abs(cpr_b - default_cpr)) / default_cpr
    detail = f'A {_fmt_diff(cpr_a)} / B {_fmt_diff(cpr_b)}'
    if max_ratio > 0.05:
        flash_hint = '（Flash 保留了旧参数）' if store and store[0] == 1 else ''
        return (f'注意：板端实际 CPR 为 {detail}，与当前电机默认 {default_cpr} 差异较大'
                f'{flash_hint}，请核对并保存'), 'mismatch'
    return f'板端实际 CPR：{detail} · 与默认 {default_cpr} 存在微调差异{source_tag}', 'minor'


def scaled(text, factor, minimum, maximum):
    value = Decimal(text) * factor
    if not value.is_finite() or not minimum <= value <= maximum or value != int(value):
        raise ValueError('超出范围或小数精度')
    return int(value)


class MotorControlModel(QObject):
    changed = Signal()
    odometryReset = Signal(float)
    stopConfirmed = Signal(float)
    feedbackLost = Signal(str)
    stepIdIssued = Signal('QVariantList')
    wizardStarted = Signal()
    stopIssued = Signal()
    moveIssued = Signal(int, object)

    def __init__(self, worker):
        super().__init__()
        self.worker = worker
        self.settings = QSettings('CompetitionMonitor', 'MotorControlV1')
        self.connected = False
        self.port = ''
        self.pending = None
        self.flow = deque()
        self.restoring = False
        self.heartbeat = False
        self.motion_active = False
        self.next_ping = 0.
        self.start_ack_at = 0.
        self.last_feedback_at = 0.
        self.last_stop_at = None
        self.board = None
        self.pid = None
        self.deadzone = None
        self.speed_snapshot = None
        self.speed_status = '等待读取板端轮速快照'
        self.store = None
        self.store_supported = None
        self.ff = None
        self.ff_supported = None
        self.track_gyro_kd_m = None
        self.track_gyro_supported = None
        self.ff_sync_pending = False
        self.ff_sync_complete = False
        self.ff_sync_awaiting_store = False
        self.ff_sync_message = ''
        self.save_status = ''
        self.save_attempt = None
        self.encoder = None
        self.message = '连接兼容固件后查询电机状态'
        self.latency = ''
        self.late = False
        self.target_revision = 0
        self.connection_revision = 0
        self.config_revision = 0
        self.wizard_state = 'idle'
        self.wizard_step = 0
        self.wizard_message = ''
        self._wizard_pause_before_step_id = True
        self._wizard_base_delta = 40
        self._wizard_step_delta = 160
        self._wizard_cmd_action = ''
        self._wizard_cmd_sent_at = 0.0
        self._wizard_step_started_at = 0.0
        self._wizard_generation = 0
        self._wizard_seen_active = False
        self._apply_verify_expected = {}
        self._apply_awaiting_getstore = False
        self.h24_status = '待机'
        self.h24_receipt = ''
        self.h24_running = False
        self.h24_error = False

    def key(self, field):
        return self.port.encode('utf8').hex() + '/' + field

    def local_config(self):
        try:
            config = json.loads(self.settings.value(self.key('config'), '{}'))
            return config if isinstance(config, dict) else {}
        except (ValueError, TypeError):
            return {}

    @Slot(result='QVariantMap')
    def savedProfiles(self):
        """读取有已确认配置的串口记录，供未连接时查看。"""
        profiles = {}
        for group in self.settings.childGroups():
            try:
                port = bytes.fromhex(group).decode('utf8')
                config = json.loads(self.settings.value(group + '/config', '{}'))
            except (ValueError, TypeError):
                continue
            if isinstance(config, dict) and any(
                key in config for key in ('shared_pid', 'pid', 'deadzone', 'encoder', 'targets')
            ):
                profiles[port] = config
        return profiles

    @Property('QVariantMap', notify=changed)
    def view(self):
        board = self.board or {}
        idle = self.connected and self.pending is None and not self.flow
        ready = bool(board.get('ready'))
        running = bool(board.get('run'))
        config = self.local_config()
        legacy = config.get('pid', {})
        shared = self.pid and self.pid['A'] == self.pid['B']
        editable = idle and ready and not running and shared and self.deadzone is not None
        editable = editable and not self.motion_active
        pid_summary = '板端 PID / PWM 上限 / 死区：等待参数查询'
        if self.board is not None and shared and self.deadzone is not None:
            kp, ki, kd, duty_limit, _ = self.pid['A']
            zones = ' / '.join(map(str, self.deadzone))
            pid_summary = (f'板端 Kp {kp / 1000:.3f}  Ki {ki / 1000:.3f}  '
                           f'Kd {kd / 1000:.3f}  PWM 上限 {duty_limit} ‰  '
                           f'死区 {zones} ‰')
        store_text = '等待查询板端保存状态'
        flash_sync_status = 'RAM 未保存'
        if self.store_supported is False:
            store_text = '板端固件未提供掉电保存接口'
            flash_sync_status = '不支持保存'
        elif self.store:
            source, matches, sequence, state, error, _ = self.store
            flash_sync_status = '已存 Flash' if matches == 1 else 'RAM 未保存'
            match_text = {0: '当前配置与记录不同或无有效记录',
                          1: '当前配置与记录一致', None: '当前配置与记录待核对'}[matches]
            store_text = f'{STORE_SOURCES.get(source, "开机来源待查询")} · 记录 {sequence or "无"} · {match_text}'
            if state == 3:
                store_text += f' · 最近保存失败：{ERRORS.get(error, "未知错误")}（{error}）'
        ff_text = '板端前馈 Kv 待查询'
        if self.ff_supported is False:
            ff_text = '板端固件未提供前馈读写接口，已静默降级'
        elif self.ff:
            ff_text = (f'板端前馈 Kv：A {self.ff[0] / 1000:.2f} · '
                       f'B {self.ff[1] / 1000:.2f} ‰/RPM')
        cpr_status, cpr_level = describe_encoder_cpr(self.encoder, self.store)
        return dict(
            board=board, pid=self.pid['A'] if shared else [], encoder=self.encoder or [],
            defaultEncoderCpr=DEFAULT_ENCODER_CPR,
            encoderCprStatus=cpr_status,
            encoderCprLevel=cpr_level,
            encoderCprMismatch=cpr_level == 'mismatch',
            deadzone=self.deadzone or [],
            pidSummary=pid_summary,
            legacyConflict=bool(legacy and legacy.get('A') != legacy.get('B')),
            legacyPid=legacy,
            statusKnown=self.board is not None, connected=self.connected,
            canQuery=idle, canEdit=idle and ready and not running and not self.motion_active,
            canReadSpeed=idle and ready,
            speedSnapshot=self.speed_snapshot or {}, speedStatus=self.speed_status,
            canTune=bool(editable),
            motionActive=self.motion_active,
            canRunMotion=bool(self.connected and ready and not running and
                              board.get('enc') == 1 and not self.motion_active and
                              self.pending is None and not self.flow),
            canSave=bool(editable and self.encoder and self.store_supported),
            storeText=store_text, saveStatus=self.save_status,
            flashSyncStatus=flash_sync_status,
            storeSupported=self.store_supported,
            feedforward=list(self.ff) if self.ff else [],
            ffSupported=self.ff_supported,
            ffText=ff_text,
            canSetFf=bool(editable and self.ff_supported is not False),
            trackGyroKdM=self.track_gyro_kd_m,
            trackGyroKdText=(f'{self.track_gyro_kd_m / 1000:.3f}'
                             if self.track_gyro_kd_m is not None else '0.060'),
            trackGyroSupported=self.track_gyro_supported,
            canSetTrackGyro=bool(idle and ready and not running and not self.motion_active
                                 and self.track_gyro_supported is not False),
            canTarget=idle and ready and self.pid is not None and not self.motion_active,
            canDecelerate=idle and ready and running and not self.motion_active,
            canStart=idle and ready and not running and board.get('enc') == 1
                     and bool(board.get('a') or board.get('b')) and not self.motion_active,
            canRestore=bool(editable and config),
            message=self.message, latency=self.latency,
            late=self.late, heartbeat=self.heartbeat,
            targetRevision=self.target_revision,
            connectionRevision=self.connection_revision,
            configRevision=self.config_revision,
            targetPending=bool(self.pending and self.pending[1] == 'TARGET'),
        )

    def link(self, connected, port=''):
        self.worker.clear_motor_requests()
        self.connection_revision += 1
        self.connected, self.port = connected, port
        self.last_stop_at = None
        self.pending = None
        self.flow.clear()
        self.restoring = self.heartbeat = False
        self.motion_active = False
        self.board = self.pid = self.encoder = self.deadzone = None
        self.speed_snapshot = None
        self.speed_status = '等待读取板端轮速快照'
        self.store = self.store_supported = None
        self.ff = self.ff_supported = None
        self.track_gyro_kd_m = self.track_gyro_supported = None
        self.ff_sync_pending = self.ff_sync_complete = self.ff_sync_awaiting_store = False
        self.ff_sync_message = ''
        self.save_status = ''
        if not connected:
            self.h24_running = False
            self.h24_error = False
            self.h24_status = '已断开连接'
        if self.save_attempt:
            attempt_port, rid, snapshot, _ = self.save_attempt
            self.save_attempt = ((attempt_port, rid, snapshot, True)
                                 if not connected or port == attempt_port else None)
            if self.save_attempt:
                self.save_status = '保存结果未确认，等待连接后核对'
        self.latency = ''
        self.late = False
        self.message = '正在查询电机接口' if connected else '串口已断开'
        if not connected and self.wizard_state in ('running', 'paused', 'done'):
            self.wizard_state = 'failed'
            self.wizard_message = '串口已断开，标定已失效'
            self._wizard_cmd_action = ''
            self._wizard_cmd_sent_at = 0.0
            self._wizard_step_started_at = 0.0
            self._wizard_seen_active = False
            self._wizard_generation += 1
            self._apply_verify_expected.clear()
            self._apply_awaiting_getstore = False
            self.wizardStarted.emit()
        if connected:
            self.query()
        self.changed.emit()

    def issue(self, action, args=()):
        # 请求编号与回包关联在模型层维护，串口线程只负责传输和时间戳。
        started = time.monotonic()
        try:
            rid = int(self.settings.value(self.key('next'), '1'))
            if not 1 <= rid <= MAX_ID:
                raise ValueError('请求编号无效')
            self.settings.setValue(self.key('next'), str(1 if rid == MAX_ID else rid + 1))
            self.settings.sync()
            if self.settings.status() != QSettings.Status.NoError:
                raise ValueError('无法保存请求编号')
        except (ValueError, TypeError) as exc:
            self.pending = None
            self.flow.clear()
            self.restoring = False
            self.message = str(exc)
            if action == 'GETSPEED':
                self.speed_status = '未发送轮速查询 · ' + str(exc)
            if action == 'SAVE' or self.save_status == '等待参数应用成功后保存':
                self.save_status = '未提交板端保存'
            if action == 'STOP':
                self.worker.request_motor(b'MCTL,1,1,STOP\n', True)
                self.board = None
                self.message += '，已提交停止，请查询是否停止'
            self.changed.emit()
            return
        payload = ','.join(map(str, ('MCTL', 1, rid, action, *args))) + '\n'
        self.pending = (rid, action, started)
        if action == self._wizard_cmd_action:
            self._wizard_cmd_sent_at = started
        self.message = f'{action} · 等待完成回包'
        if action == 'SAVE':
            self.save_attempt = (self.port, rid, self.config_snapshot(), False)
            self.save_status = '正在保存板端整组配置'
        self.latency = ''
        self.late = False
        self.worker.request_motor(payload.encode('ascii'), action == 'STOP')
        self.changed.emit()

    @Slot()
    def query(self):
        if not self.connected or self.pending:
            return
        self.flow = deque([('GETPID', ()), ('GETENC', ()), ('GETDZ', ()), ('GETFF', ()), ('GETSTORE', ())])
        self.issue('STATUS')

    @Slot(str)
    def sendMotorQuery(self, action):
        if action not in {'STATUS', 'GETSTORE', 'GETENC', 'GETPID', 'GETDZ', 'GETFF', 'GETTRKGYRO'}:
            self.bad_input('不支持此电机查询指令')
            return
        if not self.connected:
            return
        if self.pending or self.flow:
            self.flow.append((action, ()))
            self.changed.emit()
            return
        self.issue(action)

    @Slot()
    def readSpeed(self):
        if not self.view['canReadSpeed']:
            return
        self.speed_snapshot = None
        self.speed_status = '正在读取板端轮速快照'
        self.issue('GETSPEED')

    @Slot()
    def start(self):
        if self.view['canStart']:
            self.issue('START')

    @Slot()
    def probeDeadzone(self):
        if self.view['canTune'] and self.board and self.board.get('enc') == 1:
            self.issue('PROBEDZ')

    @Slot()
    def probeTurnDirection(self):
        if self.view['canTune'] and self.board and self.board.get('enc') == 1:
            self.issue('PROBETURN')

    @Slot(result=bool)
    def syncEncoderAndStore(self):
        if not self.view['canQuery']:
            return False
        self.flow = deque([('GETSTORE', ())])
        self.issue('GETENC')
        return self.pending is not None

    @Slot()
    @Slot(int, int)
    def startStepId(self, base_delta=40, step_delta=160):
        if not (self.view['canTune'] and self.board and self.board.get('enc') == 1):
            return
        if not (0 <= base_delta <= 65535 and 0 <= step_delta <= 65535):
            self.bad_input()
            return
        self.stepIdIssued.emit([self.pid['A'][0] if self.pid else None,
                                  self.pid['A'][1] if self.pid else None,
                                  self.pid['A'][2] if self.pid else None])
        self.issue('STEPID', (base_delta, step_delta))

    @Slot(int, int)
    def setFeedforward(self, kv_a_m, kv_b_m):
        if not self.view['canSetFf']:
            return
        if not (300 <= kv_a_m <= 8000 and 300 <= kv_b_m <= 8000):
            self.bad_input('前馈 Kv 必须在 0.30～8.00 ‰/RPM（300～8000）之间')
            return
        self.issue('SETFF', (kv_a_m, kv_b_m))

    @Slot()
    def queryTrackGyro(self):
        if not self.connected or self.track_gyro_supported is False:
            return
        self._enqueue_or_issue('GETTRKGYRO')

    @Slot(str)
    @Slot(float)
    def setTrackGyroKd(self, kd):
        if not self.view['canSetTrackGyro']:
            return
        try:
            kd_m = scaled(str(kd).strip(), 1000, 0, 1000)
        except (DecimalException, ValueError):
            self.bad_input('陀螺阻尼须在 0.000～1.000 RPM/(°/s) 之间')
            return
        self.issue('SETTRKGYRO', (kd_m,))

    @Slot()
    def queueFeedforwardSync(self):
        """阶跃辨识结束后自动读取 Kv 与 Flash 状态；保活 PING 在途时排队等待。"""
        if not self.connected:
            return
        self.ff_sync_pending = True
        self.ff_sync_complete = False
        self._flushFeedforwardSync()

    def _flushFeedforwardSync(self):
        if not self.ff_sync_pending or not self.connected or self.worker._motor_ping:
            return
        self.ff_sync_pending = False
        if self.pending or self.flow:
            self.flow.extend([('GETFF', ()), ('GETSTORE', ())])
        else:
            self.flow = deque([('GETSTORE', ())])
            self.issue('GETFF')
        self.changed.emit()

    @Slot(int, int)
    @Slot(int, int, str)
    def startMoveDistance(self, distance_mm, speed_cms, target_yaw_text=""):
        if not self.view['canRunMotion']:
            return
        if (not -5000 <= distance_mm <= 5000 or distance_mm == 0 or
                not 5 <= speed_cms <= 120):
            self.bad_input()
            return
        yaw_text = str(target_yaw_text or "").strip()
        if yaw_text:
            try:
                target_yaw_cdeg = scaled(yaw_text, 100, -36000, 36000)
            except (DecimalException, ValueError):
                self.bad_input('目标航向范围 -360.00° ~ 360.00°')
                return
            self.moveIssued.emit(distance_mm, target_yaw_cdeg / 100.0)
            self.issue('MOVE', (distance_mm, speed_cms, target_yaw_cdeg))
            return
        self.moveIssued.emit(distance_mm, None)
        self.issue('MOVE', (distance_mm, speed_cms))

    @Slot(float, int)
    def startTurnAngle(self, delta_deg, max_rpm):
        if not self.view['canRunMotion']:
            return
        try:
            delta_cdeg = scaled(str(delta_deg), 100, -36000, 36000)
            if abs(delta_cdeg) < 100 or not 10 <= max_rpm <= 150:
                raise ValueError('turn range')
        except (DecimalException, ValueError):
            self.bad_input()
            return
        self.issue('TURN', (delta_cdeg, max_rpm))

    @Slot(int, float, int)
    def startArc(self, radius_mm, delta_deg, speed_cms):
        if not self.view['canRunMotion']:
            return
        try:
            radius = int(radius_mm)
            delta_cdeg = scaled(str(delta_deg), 100, -36000, 36000)
            speed = int(speed_cms)
            if not 150 <= radius <= 5000 or abs(delta_cdeg) < 100 or not 5 <= speed <= 100:
                raise ValueError('arc range')
        except (DecimalException, ValueError):
            self.bad_input('圆弧参数范围：半径 150～5000 mm，转角 ±1.00°～±360.00°，速度 5～100 cm/s')
            return
        self.issue('ARC', (radius, delta_cdeg, speed))

    @Slot(int, float, float, bool, bool, int, int)
    @Slot(int, float, float, bool, bool, int, int, bool)
    @Slot(int, float, float, bool, bool, int, int, bool, bool)
    @Slot(int, float, float, bool, bool, int, int, bool, bool, int)
    @Slot(int, float, float, bool, bool, int, int, bool, bool, int, int)
    def startLineTrack(self, speed_cms, kp, kd, active_high, invert_steer,
                       lost_ms, stop_junctions, adaptive=False, reset_before_start=False,
                       track_mode=0, corner_advance_mm=70):
        board = self.board or {}
        queued_ball_only = bool((self.pending and self.pending[1].startswith('BALL')) or
                                (self.flow and all(a.startswith('BALL') for a, _ in self.flow)))
        if not self.view['canRunMotion'] and not (
            queued_ball_only and self.connected and board.get('ready') and
            not board.get('run') and board.get('enc') == 1 and not self.motion_active
        ):
            return
        try:
            if not 3 <= speed_cms <= 100 or not 100 <= lost_ms <= 3000 or \
                    not 0 <= stop_junctions <= 20:
                raise ValueError('track range')
            if int(track_mode) not in (0, 1, 2):
                raise ValueError('track mode')
            adv = int(corner_advance_mm)
            if not 0 <= adv <= 200:
                raise ValueError('corner advance')
            kp_c = scaled(str(kp), 100, 0, 5000)
            kd_c = scaled(str(kd), 100, 0, 2000)
        except (DecimalException, ValueError):
            self.bad_input('循迹参数超出范围：速度 3～100 cm/s、丢线超时 100～3000 ms、停车路口 0～20、直角前移 0～200 mm')
            return
        mode_flag = 16 if int(track_mode) == 1 else (8 if int(track_mode) == 2 else 0)
        flags = ((1 if active_high else 0) | (2 if invert_steer else 0) |
                 (4 if adaptive else 0) | mode_flag)
        self.last_track_params = (float(speed_cms), float(kp), float(kd))
        if adv == 70:
            track_args = (speed_cms, kp_c, kd_c, flags, lost_ms, stop_junctions)
        else:
            track_args = (speed_cms, kp_c, kd_c, flags, lost_ms, stop_junctions, adv)
        if reset_before_start:
            if self.pending or self.flow:
                self.flow.append(('ODOMRESET', ()))
                self.flow.append(('TRACK', track_args))
            else:
                self.flow.append(('TRACK', track_args))
                self.issue('ODOMRESET')
        else:
            self._enqueue_or_issue('TRACK', track_args)

    @Slot('QVariantList')
    @Slot('QVariantList', bool)
    def runSequence(self, steps, reset_odom=False):
        if not self.view['canRunMotion'] or not self.board or self.board.get('enc') != 1:
            return
        try:
            if not isinstance(steps, (list, tuple)) or not 1 <= len(steps) <= 16:
                raise ValueError('sequence length')

            def integer(value, minimum, maximum):
                if isinstance(value, bool):
                    raise ValueError('integer')
                number = int(value)
                if number != value or not minimum <= number <= maximum:
                    raise ValueError('integer range')
                return number

            commands = []
            for item in steps:
                if not isinstance(item, dict):
                    raise ValueError('sequence step')
                kind = item.get('type')
                if kind == 'MOVE':
                    distance = integer(item.get('distanceMm'), -5000, 5000)
                    speed = integer(item.get('speedCms'), 5, 120)
                    if distance == 0:
                        raise ValueError('zero move')
                    args = ('MOVE', distance, speed)
                elif kind == 'TURN':
                    delta = scaled(str(item.get('deltaDeg')), 100, -36000, 36000)
                    speed = integer(item.get('maxRpm'), 10, 150)
                    if abs(delta) < 100:
                        raise ValueError('zero turn')
                    args = ('TURN', delta, speed)
                elif kind == 'ARC':
                    radius = integer(item.get('radiusMm'), 150, 5000)
                    delta = scaled(str(item.get('deltaDeg')), 100, -36000, 36000)
                    speed = integer(item.get('speedCms'), 5, 100)
                    if abs(delta) < 100:
                        raise ValueError('zero arc')
                    args = ('ARC', radius, delta, speed)
                elif kind == 'WAIT':
                    args = ('WAIT', integer(item.get('durationMs'), 50, 3000))
                elif kind == 'TRACK':
                    try:
                        speed = integer(item.get('speedCms'), 3, 100)
                    except ValueError as exc:
                        if str(exc) == 'integer range':
                            raise ValueError('track speed range') from exc
                        raise
                    kp = scaled(str(item.get('kp')), 100, 0, 5000)
                    kd = scaled(str(item.get('kd')), 100, 0, 2000)
                    active_high = item.get('activeHigh')
                    invert_steer = item.get('invertSteer')
                    adaptive = item.get('adaptive', False)
                    track_mode = integer(item.get('trackMode', 0), 0, 2)
                    if (not isinstance(active_high, bool) or not isinstance(invert_steer, bool) or
                            not isinstance(adaptive, bool)):
                        raise ValueError('track polarity')
                    mode_flag = 16 if track_mode == 1 else (8 if track_mode == 2 else 0)
                    flags = ((1 if active_high else 0) | (2 if invert_steer else 0) |
                             (4 if adaptive else 0) | mode_flag)
                    lost_ms = integer(item.get('lostMs'), 100, 3000)
                    junctions = integer(item.get('stopJunctions'), 0, 20)
                    adv = integer(item.get('cornerAdvanceMm', 70), 0, 200)
                    if adv == 70:
                        args = ('TRACK', speed, kp, kd, flags, lost_ms, junctions)
                    else:
                        args = ('TRACK', speed, kp, kd, flags, lost_ms, junctions, adv)
                else:
                    raise ValueError('sequence type')
                commands.append(('SEQADD', args))
        except (DecimalException, TypeError, ValueError, OverflowError) as exc:
            if str(exc) == 'track speed range':
                self.bad_input('组合任务循迹速度超出范围：3～100 cm/s')
            else:
                self.bad_input()
            return

        if reset_odom:
            self.flow = deque([('SEQCLEAR', ()), *commands, ('SEQSTART', ())])
            self.issue('ODOMRESET')
        else:
            self.flow = deque([*commands, ('SEQSTART', ())])
            self.issue('SEQCLEAR')

    @Slot('QVariantList', result=str)
    def exportCustomSequenceJson(self, steps):
        if not isinstance(steps, (list, tuple)) or len(steps) > 16:
            return ''
        return json.dumps({'version': 1, 'steps': list(steps)}, ensure_ascii=False, indent=2)

    @Slot(str, result='QVariantList')
    def importCustomSequenceJson(self, text):
        try:
            payload = json.loads(str(text or ''))
            raw_steps = payload.get('steps') if isinstance(payload, dict) else payload
            if not isinstance(raw_steps, list) or not 1 <= len(raw_steps) <= 16:
                raise ValueError('steps length')
            result = []
            for item in raw_steps:
                if not isinstance(item, dict):
                    raise ValueError('step dict')
                kind = str(item.get('type', '')).upper()
                if kind == 'MOVE':
                    if 'distanceCm' in item and 'distanceMm' not in item:
                        dist_mm = int(round(float(item['distanceCm']) * 10))
                    else:
                        dist_mm = int(item['distanceMm'])
                    speed = int(item['speedCms'])
                    if not -5000 <= dist_mm <= 5000 or dist_mm == 0 or not 5 <= speed <= 120:
                        raise ValueError('move range')
                    result.append({'type': 'MOVE', 'distanceMm': dist_mm, 'speedCms': speed})
                elif kind == 'TURN':
                    if 'deltaCdeg' in item and 'deltaDeg' not in item:
                        delta_deg = float(item['deltaCdeg']) / 100.0
                    else:
                        delta_deg = float(item['deltaDeg'])
                    max_rpm = int(item['maxRpm'])
                    if abs(delta_deg) < 1.0 or abs(delta_deg) > 360.0 or not 10 <= max_rpm <= 150:
                        raise ValueError('turn range')
                    result.append({'type': 'TURN', 'deltaDeg': delta_deg, 'maxRpm': max_rpm})
                elif kind == 'ARC':
                    if 'radiusCm' in item and 'radiusMm' not in item:
                        radius_mm = int(round(float(item['radiusCm']) * 10))
                    else:
                        radius_mm = int(item['radiusMm'])
                    if 'deltaCdeg' in item and 'deltaDeg' not in item:
                        delta_deg = float(item['deltaCdeg']) / 100.0
                    else:
                        delta_deg = float(item['deltaDeg'])
                    speed = int(item['speedCms'])
                    if (not 150 <= radius_mm <= 5000 or abs(delta_deg) < 1.0 or
                            abs(delta_deg) > 360.0 or not 5 <= speed <= 100):
                        raise ValueError('arc range')
                    result.append({'type': 'ARC', 'radiusMm': radius_mm, 'deltaDeg': delta_deg, 'speedCms': speed})
                elif kind == 'WAIT':
                    dur = int(item['durationMs'])
                    if not 50 <= dur <= 3000:
                        raise ValueError('wait range')
                    result.append({'type': 'WAIT', 'durationMs': dur})
                elif kind == 'TRACK':
                    result.append({
                        'type': 'TRACK',
                        'speedCms': int(item.get('speedCms', 25)),
                        'kp': float(item.get('kp', 10.0)),
                        'kd': float(item.get('kd', 0.0)),
                        'activeHigh': bool(item.get('activeHigh', True)),
                        'invertSteer': bool(item.get('invertSteer', False)),
                        'adaptive': bool(item.get('adaptive', True)),
                        'trackMode': int(item.get('trackMode', 0)),
                        'lostMs': int(item.get('lostMs', 600)),
                        'stopJunctions': int(item.get('stopJunctions', 1)),
                    })
                else:
                    raise ValueError('unknown step')
            return result
        except (ValueError, TypeError, KeyError, json.JSONDecodeError):
            self.bad_input('JSON 预设格式或参数范围无效')
            return []

    @Slot()
    def resetOdometry(self):
        if self.view['canEdit']:
            self.issue('ODOMRESET')

    def _enqueue_or_issue(self, action, params=()):
        if self.pending or self.flow:
            self.flow.append((action, tuple(params)))
            self.changed.emit()
        else:
            self.issue(action, tuple(params))

    @Slot()
    def saveBallZero(self):
        if self.connected:
            self._enqueue_or_issue('BALLZERO')

    @Slot()
    def homeBallBeam(self):
        if self.connected:
            self._enqueue_or_issue('BALLHOME')

    @Slot(bool)
    def setBallEnabled(self, enabled):
        if self.connected:
            self._enqueue_or_issue('BALLEN', (1 if enabled else 0,))

    @Slot(float)
    def setBallTargetMm(self, target_mm):
        if not self.connected:
            return
        try:
            target_01mm = int(round(float(target_mm) * 10.0))
            if not -1200 <= target_01mm <= 1200:
                raise ValueError('target range')
        except (TypeError, ValueError):
            self.bad_input('目标球位须在 -120.0～+120.0 mm 之间')
            return
        self._enqueue_or_issue('BALLSET', (target_01mm,))

    @Slot(float, float, float, float, int, int, int)
    def setBallPid(self, kp, kd, kff, ktilt, limit_cdeg, axis, sign):
        if not self.connected:
            return
        try:
            kp_m = int(round(float(kp) * 1000.0))
            kd_m = int(round(float(kd) * 1000.0))
            kff_m = int(round(float(kff) * 1000.0))
            ktilt_m = int(round(float(ktilt) * 1000.0))
            lim = int(limit_cdeg)
            ax = int(axis)
            sg = int(sign)
            if (kp_m < 0 or kd_m < 0 or kff_m < 0 or ktilt_m < 0 or
                    not 100 <= lim <= 2500 or ax not in (0, 1) or sg not in (-1, 1)):
                raise ValueError('ball pid range')
        except (TypeError, ValueError):
            self.bad_input('控球参数超出范围')
            return
        self._enqueue_or_issue('BALLPID', (kp_m, kd_m, kff_m, ktilt_m, lim, ax, sg))

    @Slot(int)
    def setBallAngleCdeg(self, angle_cdeg):
        if not self.connected:
            return
        try:
            ang = int(angle_cdeg)
            if not -2500 <= ang <= 2500:
                raise ValueError('ball angle range')
        except (TypeError, ValueError):
            self.bad_input('摆杆手动角须在 -2500～+2500 cdeg 之间')
            return
        self._enqueue_or_issue('BALLANG', (ang,))

    @Property(str, notify=changed)
    def h24Status(self):
        return self.h24_status

    @Property(str, notify=changed)
    def h24Receipt(self):
        return self.h24_receipt

    @Property(bool, notify=changed)
    def h24Running(self):
        return self.h24_running

    @Property(bool, notify=changed)
    def h24Error(self):
        return self.h24_error

    @Slot(int, int)
    def startH24(self, task_id, speed_cms=32):
        if not self.connected:
            self.h24_status = '未连接串口'
            self.changed.emit()
            return
        try:
            task = int(task_id)
            speed = int(speed_cms)
            if not (1 <= task <= 4 and 15 <= speed <= 45):
                raise ValueError('range')
        except (TypeError, ValueError):
            self.h24_error = True
            self.h24_status = '参数无效：任务 1~4，速度 15~45 cm/s'
            self.bad_input(self.h24_status)
            return
        cmd = f'H24,{task},{speed}\n'
        self.h24_error = False
        self.h24_status = f'已发送任务 {task}（{speed} cm/s）'
        self.h24_receipt = cmd.strip()
        self.worker.request_motor(cmd.encode('ascii'), False)
        self.changed.emit()

    @Property(str, notify=changed)
    def wizardState(self):
        return self.wizard_state

    @Property(int, notify=changed)
    def wizardStep(self):
        return self.wizard_step

    @Property(str, notify=changed)
    def wizardMessage(self):
        return self.wizard_message

    def _wizard_enqueue(self, action, args=()):
        self._wizard_cmd_action = action
        self._wizard_cmd_sent_at = 0.0
        if self.pending or self.flow:
            self.flow.append((action, args))
        else:
            self.issue(action, args)

    @Slot(bool, int, int)
    @Slot()
    def startMotorCalibrationWizard(self, pause_before_step_id=True, base_delta=40, step_delta=160):
        if not self.connected:
            self.wizard_state = 'failed'
            self.wizard_step = 0
            self.wizard_message = '串口未连接，无法启动一键标定'
            self.changed.emit()
            return
        self._wizard_generation += 1
        self._wizard_seen_active = False
        self._wizard_step_started_at = time.monotonic()
        self._apply_verify_expected.clear()
        self._apply_awaiting_getstore = False
        self.wizardStarted.emit()
        self._wizard_pause_before_step_id = bool(pause_before_step_id)
        self._wizard_base_delta = int(base_delta)
        self._wizard_step_delta = int(step_delta)
        self.wizard_state = 'running'
        self.wizard_step = 1
        self.wizard_message = '步骤 1/4：正在探测死区...'
        self._wizard_enqueue('PROBEDZ')
        self.changed.emit()

    @Slot()
    def continueCalibrationWizard(self):
        if self.wizard_state != 'paused' or self.wizard_step != 3:
            return
        self._wizard_seen_active = False
        self._wizard_step_started_at = time.monotonic()
        self.wizard_state = 'running'
        self.wizard_message = '步骤 3/4：正在执行阶跃辨识 (STEPID)...'
        self._wizard_enqueue('STEPID', (self._wizard_base_delta, self._wizard_step_delta))
        self.changed.emit()

    @Slot()
    def cancelCalibrationWizard(self):
        if self.connected and self.wizard_state == 'running':
            self.stop()
        self._wizard_cmd_action = ''
        self._wizard_cmd_sent_at = 0.0
        self._wizard_step_started_at = 0.0
        self._wizard_seen_active = False
        self._apply_verify_expected.clear()
        self._apply_awaiting_getstore = False
        self.wizard_state = 'idle'
        self.wizard_step = 0
        self.wizard_message = '已取消一键标定'
        self.changed.emit()

    @Slot(float, float, float, float, float, float, float)
    @Slot(float, float, float, float, float, float, float, int, int, int, int)
    def applyAllAndSave(self, kp, ki, kd, duty_limit, speed_limit_cm_s, ff_a, ff_b,
                        dz_af=-1, dz_ar=-1, dz_bf=-1, dz_br=-1):
        if not self.connected:
            self.wizard_state = 'failed'
            self.wizard_message = '串口未连接，无法应用并保存'
            self.bad_input('串口未连接')
            return
        if self.motion_active or (self.board and self.board.get('run')):
            self.wizard_state = 'failed'
            self.wizard_message = '电机正在运行，请先停止后再应用参数'
            self.bad_input(self.wizard_message)
            return
        if not self.view['canEdit']:
            self.wizard_state = 'failed'
            self.wizard_message = '当前板端状态不可编辑（等待空闲或查询完成后重试）'
            self.bad_input(self.wizard_message)
            return
        try:
            kp_f, ki_f, kd_f = float(kp), float(ki), float(kd)
            duty_f, speed_f = float(duty_limit), float(speed_limit_cm_s)
            ff_a_f, ff_b_f = float(ff_a), float(ff_b)
            if not all(math.isfinite(v) for v in (kp_f, ki_f, kd_f, duty_f, speed_f, ff_a_f, ff_b_f)):
                raise ValueError('non-finite')
            kp_i = int(round(kp_f * 1000.0))
            ki_i = int(round(ki_f * 1000.0))
            kd_i = int(round(kd_f * 1000.0))
            duty_i = int(round(duty_f))
            if speed_f <= 0.0:
                raise ValueError('speed range')
            rpm_limit_i = max(100, int(round(speed_f * 100.0 / (math.pi * 6.5) * 60.0)))
            if (not 0 <= kp_i <= 20000 or not 0 <= ki_i <= 50000 or not 0 <= kd_i <= 1000
                    or (kp_i == 0 and ki_i == 0)
                    or not 1 <= duty_i <= 1000
                    or not 100 <= rpm_limit_i <= 65535):
                raise ValueError('pid range')
            if not (0.3 <= ff_a_f <= 8.0 and 0.3 <= ff_b_f <= 8.0):
                self.wizard_state = 'failed'
                self.wizard_message = f'前馈 Kv 超出 0.30～8.00 范围（A={ff_a_f:.3f}, B={ff_b_f:.3f}），已拒绝下发'
                self.bad_input(self.wizard_message)
                return
            ff_a_i = int(round(ff_a_f * 1000.0))
            ff_b_i = int(round(ff_b_f * 1000.0))
        except (TypeError, ValueError):
            self.wizard_state = 'failed'
            self.wizard_message = '参数格式或范围无效，请检查输入'
            self.bad_input(self.wizard_message)
            return
        with_dz = dz_af >= 0 and dz_ar >= 0 and dz_bf >= 0 and dz_br >= 0
        if with_dz:
            dz_args = tuple(int(v) for v in (dz_af, dz_ar, dz_bf, dz_br))
            if any(not 0 <= v < duty_i for v in dz_args):
                self.wizard_state = 'failed'
                self.wizard_message = f'死区须小于 PWM 上限 {duty_i} ‰'
                self.bad_input(self.wizard_message)
                return
        elif self.deadzone and max(self.deadzone) >= duty_i:
            self.wizard_state = 'failed'
            self.wizard_message = '当前板端死区大于或等于新 PWM 上限，请先调低死区'
            self.bad_input(self.wizard_message)
            return
        self.pending = None
        self.flow.clear()
        pid_args = ('AB', kp_i, ki_i, kd_i, duty_i, rpm_limit_i)
        self._apply_verify_expected = {
            'SETPID': [kp_i, ki_i, kd_i, duty_i, rpm_limit_i],
            'SETFF': [ff_a_i, ff_b_i],
        }
        if with_dz:
            self._apply_verify_expected['SETDZ'] = list(dz_args)
        self._apply_awaiting_getstore = True
        steps = []
        if self.board and max(abs(self.board.get('a', 0)), abs(self.board.get('b', 0))) > rpm_limit_i:
            steps.append(('TARGET', (0, 0)))
        if with_dz:
            cur_duty = self.pid['A'][3] if (self.pid and 'A' in self.pid) else 1000
            if max(dz_args) < cur_duty:
                steps.extend([('SETDZ', dz_args), ('SETPID', pid_args)])
                self.wizard_message = '步骤 4/4：正在串行下发 SETDZ → SETPID → SETFF → SAVE → GETSTORE...'
            else:
                steps.extend([('SETPID', pid_args), ('SETDZ', dz_args)])
                self.wizard_message = '步骤 4/4：正在串行下发 SETPID → SETDZ → SETFF → SAVE → GETSTORE...'
        else:
            steps.append(('SETPID', pid_args))
            self.wizard_message = '步骤 4/4：正在串行下发 SETPID → SETFF → SAVE → GETSTORE...'
        steps.extend([('SETFF', (ff_a_i, ff_b_i)), ('SAVE', ())])
        self.save_status = '正在应用 PID + 前馈并保存到 Flash...'
        self.wizard_state = 'running'
        self.wizard_step = 4
        first_action, first_args = steps[0]
        self.flow.extend(steps[1:])
        self.issue(first_action, first_args)
        self.changed.emit()

    @Slot()
    def stop(self):
        if not self.connected:
            return
        self.heartbeat = False
        self.worker.set_motor_ping(False)
        self.flow.clear()
        self.restoring = False
        self.h24_running = False
        self.h24_error = False
        self.h24_status = '已急停'
        if self.wizard_state in ('running', 'paused'):
            self.wizard_state = 'failed'
            self.wizard_message = f'已在步骤 {self.wizard_step}/4 中止'
        if self.pending and self.pending[1] == 'SAVE':
            self.save_status = '保存结果待查询'
        self.stopIssued.emit()
        self.issue('STOP')

    @Slot()
    def decelerate(self):
        if self.view['canDecelerate']:
            self.issue('TARGET', (0, 0))

    def config_snapshot(self):
        if self.pid and self.pid['A'] == self.pid['B'] and self.deadzone and self.encoder:
            return tuple((*self.pid['A'], *self.deadzone, *self.encoder[:4]))
        return None

    @Slot()
    def saveBoard(self):
        if self.view['canSave']:
            self.issue('SAVE')

    def apply_config(self, action, values, save):
        if save and not self.view['canSave']:
            return
        if save:
            self.flow.append(('SAVE', ()))
            self.save_status = '等待参数应用成功后保存'
        else:
            self.save_status = ''
        self.issue(action, values)

    @Slot()
    @Slot(str)
    def bad_input(self, message='输入超出范围或精度不符，请核对参数'):
        self.message = message
        self.changed.emit()

    @Property(int, constant=True)
    def wheelDiameterMm(self):
        return WHEEL_DIAMETER_MM

    @Slot(int, result=str)
    def speedText(self, centi_rpm):
        # 三位小数足以让回显值重新提交时还原为相同的 0.01 RPM。
        return f'{rpm_to_cm_s(centi_rpm / 100):.3f}'

    @Slot(str, str)
    @Slot(str, str, bool)
    def target(self, a, b, linear=False):
        if not self.view['canTarget']:
            return
        try:
            values = []
            for channel, text in zip(('A', 'B'), (a, b)):
                limit = self.pid[channel][4]
                values.append(cm_s_to_centi_rpm(text, -limit, limit) if linear
                              else scaled(text, 100, -limit, limit))
        except (DecimalException, ValueError):
            self.bad_input()
            return
        self.issue('TARGET', values)

    @Slot(str, str, str, str, str, bool)
    @Slot(str, str, str, str, str, bool, bool)
    def setPid(self, kp, ki, kd, duty, speed_limit, save=False, linear=False):
        if not self.view['canTune']:
            return
        try:
            limit = (cm_s_to_centi_rpm(speed_limit, 100, 65535) if linear
                     else scaled(speed_limit, 100, 100, 65535))
            values = (scaled(kp, 1000, 0, 20000), scaled(ki, 1000, 0, 50000),
                      scaled(kd, 1000, 0, 1000), scaled(duty, 1, 1, 1000), limit)
            if values[0] == values[1] == 0:
                raise ValueError('Kp/Ki')
        except (DecimalException, ValueError):
            self.bad_input()
            return
        if max(self.deadzone) >= values[3]:
            self.message = '请先把四项死区降到新 PWM 上限以下'
            self.changed.emit()
            return
        if max(abs(self.board['a']), abs(self.board['b'])) > values[4]:
            self.message = '请先将双路目标归零，再降低速度上限'
            self.changed.emit()
            return
        self.apply_config('SETPID', ('AB', *values), save)

    @Slot(str, str, str, str, bool)
    def setDeadzone(self, a_forward, a_reverse, b_forward, b_reverse, save=False):
        if not self.view['canTune']:
            return
        try:
            values = tuple(scaled(value, 1, 0, self.pid['A'][3] - 1)
                           for value in (a_forward, a_reverse, b_forward, b_reverse))
        except (DecimalException, ValueError):
            self.message = f'每项死区须为 0～{self.pid["A"][3] - 1} ‰ 的整数'
            self.changed.emit()
            return
        self.apply_config('SETDZ', values, save)

    @Slot(str, str, bool, bool, bool)
    def setEncoder(self, a, b, invert_a, invert_b, save=False):
        if not self.view['canEdit']:
            return
        try:
            values = (scaled(a, 1, 100, 10000), scaled(b, 1, 100, 10000), int(invert_a), int(invert_b))
        except (DecimalException, ValueError):
            self.bad_input()
            return
        self.apply_config('SETENC', values, save)

    @Slot(float, float)
    def calibrateEncoderByDistance(self, odom_dist_mm, actual_dist_cm):
        if not self.view['canEdit'] or not self.encoder:
            self.bad_input('需要电机待机且已读取编码器参数')
            return
        if not self.view['canSave']:
            self.bad_input('当前板端不支持保存编码器参数')
            return
        if (not math.isfinite(odom_dist_mm) or not math.isfinite(actual_dist_cm) or
                abs(odom_dist_mm) < 50.0 or not 5.0 <= actual_dist_cm <= 1000.0):
            self.bad_input('里程脉冲须至少 50 mm，实测距离须为 5～1000 cm')
            return
        scale = abs(odom_dist_mm / 10.0) / actual_dist_cm
        new_a = int(self.encoder[0] * scale + 0.5)
        new_b = int(self.encoder[1] * scale + 0.5)
        if not 100 <= new_a <= 10000 or not 100 <= new_b <= 10000:
            self.bad_input('校准后的编码器 CPR 须为 100～10000')
            return
        self.apply_config('SETENC', (new_a, new_b, *self.encoder[2:4]), True)
        self.flow.append(('ODOMRESET', ()))
        self.message = (f'已按实测距离校准编码器：A={new_a}, B={new_b} 脉冲/圈，正在写入 Flash')
        self.changed.emit()

    @Slot(str)
    def restore(self, legacy_channel=''):
        if not self.view['canRestore']:
            return
        config = self.local_config()
        pid = config.get('shared_pid')
        legacy = config.get('pid')
        if pid is None and legacy:
            if legacy.get('A') == legacy.get('B'):
                pid = legacy['A']
            elif legacy_channel in ('A', 'B'):
                pid = legacy[legacy_channel]
            else:
                self.message = '请先选择旧 A 路或 B 路参数作为共享参数'
                self.changed.emit()
                return

        targets = config.get('targets', [self.board['a'], self.board['b']])
        final_pid = pid or self.pid['A']
        final_deadzone = config.get('deadzone', self.deadzone)
        if max(final_deadzone) >= final_pid[3] or max(map(abs, targets)) > final_pid[4]:
            self.message = '恢复未执行：死区或目标与共享限幅冲突，请先调整对应数值'
            self.changed.emit()
            return
        steps = []
        if pid is not None:
            steps.append(('TARGET', (0, 0)))
            if max(self.deadzone) >= final_pid[3]:
                # 当前限幅和新限幅都能接受这组中间死区。
                temporary = tuple(min(value, final_pid[3] - 1) for value in self.deadzone)
                steps.append(('SETDZ', temporary))
            steps.append(('SETPID', ('AB', *pid)))
        if 'deadzone' in config:
            steps.append(('SETDZ', final_deadzone))
        if 'encoder' in config:
            steps.append(('SETENC', config['encoder']))
        if 'feedforward' in config and self.ff_supported is not False:
            steps.append(('SETFF', tuple(config['feedforward'])))
        steps.append(('TARGET', targets))
        self.restoring = True
        self.save_status = ''
        self.flow = deque(steps)
        self.advance()

    def advance(self):
        if self.flow:
            self.issue(*self.flow.popleft())
        elif self.restoring:
            self.restoring = False
            self.message = '本机配置已恢复至板端 RAM'
            config = self.local_config()
            if 'pid' in config:
                config.pop('pid')
                config['shared_pid'] = self.pid['A']
                self.save_config(config, migration=True)
        self.changed.emit()

    def save_config(self, config, migration=False):
        self.settings.setValue(self.key('config'), json.dumps(config))
        self.settings.sync()
        if self.settings.status() != QSettings.Status.NoError:
            self.message += ' · 本机保存失败'
        else:
            self.message += ' · 旧 PID 已合并' if migration else ' · 本机已保存'

    def observe(self, telemetry, motion_active=None, received_at: float | None = None):
        if received_at is not None and self.last_stop_at is not None and received_at <= self.last_stop_at:
            telemetry = None
        motion_changed = motion_active is not None and self.motion_active != bool(motion_active)
        if motion_active is not None:
            self.motion_active = bool(motion_active)
        if telemetry is not None and self.heartbeat:
            sample_at = time.monotonic() if received_at is None else received_at
            if received_at is not None and sample_at < self.last_feedback_at:
                telemetry = None
            else:
                self.last_feedback_at = sample_at
        # MPID 的 GUI 批次可能残留 START 前的待机帧，给回包后留出采样切换时间。
        if (self.heartbeat and not self.motion_active and telemetry and not telemetry['run']
                and self.last_feedback_at - self.start_ack_at > .15):
            self.heartbeat = False
            self.worker.set_motor_ping(False)
            if self.board:
                self.board.update(run=0, enc=telemetry['enc'], fault=telemetry['fault'],
                                  duty_a=0, duty_b=0)
            self.message = '遥测报告电机已停止，保活已结束'
            self.changed.emit()
        elif self.board and telemetry and not self.pending:
            enc = telemetry['enc']
            run = telemetry['run']
            if self.heartbeat and not run and self.motion_active:
                return
            if self.board['enc'] != enc or self.board['run'] != run:
                self.board.update(enc=enc, run=run)
                self.changed.emit()
        if self.wizard_state == 'running' and telemetry:
            self._advance_wizard_from_telemetry(telemetry)
        if motion_changed:
            self.changed.emit()

    def observeProbes(self, deadzone_probe, turn_probe, step_id, step_id_analysis_final=True):
        if self.wizard_state != 'running':
            return
        self._advance_wizard_from_telemetry({
            'deadzone_probe': deadzone_probe,
            'turn_probe': turn_probe,
            'step_id': step_id,
            'step_id_analysis_final': step_id_analysis_final,
        })

    def _advance_wizard_from_telemetry(self, telemetry):
        if self.wizard_step == 1:
            dz = telemetry.get('deadzone_probe') if isinstance(telemetry, dict) else None
            if dz:
                if dz.get('state') == 1:
                    self._wizard_seen_active = True
                    if self._wizard_cmd_action == 'PROBEDZ':
                        self._wizard_cmd_action = ''
                if dz.get('state') == 2 and self._wizard_seen_active and dz.get('recommended'):
                    self.wizard_step = 2
                    self._wizard_seen_active = False
                    self._wizard_step_started_at = time.monotonic()
                    self.wizard_message = '步骤 2/4：正在下发推荐死区并探测左右转向...'
                    self._wizard_enqueue('SETDZ', tuple(int(v) for v in dz['recommended']))
                    self._wizard_enqueue('PROBETURN')
                    self.changed.emit()
                elif dz.get('state') in (3, 4):
                    code = dz.get('failReason', dz.get('fail_reason'))
                    desc = (DZ_PROBE_FAILURES[code]
                            if isinstance(code, int) and 0 <= code < len(DZ_PROBE_FAILURES) and DZ_PROBE_FAILURES[code]
                            else f'原因码 {code}')
                    self.wizard_state = 'failed'
                    self._wizard_cmd_action = ''
                    self._wizard_step_started_at = 0.0
                    self.wizard_message = f'步骤 1/4 死区探测失败：{desc}（{code}）'
                    self.changed.emit()
        elif self.wizard_step == 2:
            tp = telemetry.get('turn_probe') if isinstance(telemetry, dict) else None
            if tp:
                if tp.get('state') == 1:
                    self._wizard_seen_active = True
                    if self._wizard_cmd_action == 'PROBETURN':
                        self._wizard_cmd_action = ''
                if tp.get('state') == 2 and self._wizard_seen_active:
                    self.wizard_step = 3
                    self._wizard_seen_active = False
                    self._wizard_step_started_at = time.monotonic()
                    if self._wizard_pause_before_step_id:
                        self.wizard_state = 'paused'
                        self.wizard_message = '请确认前方空间或托起车轮后点击「继续 STEPID」'
                    else:
                        self.wizard_message = '步骤 3/4：正在执行阶跃辨识 (STEPID)...'
                        self._wizard_enqueue('STEPID', (self._wizard_base_delta, self._wizard_step_delta))
                    self.changed.emit()
                elif tp.get('state') in (3, 4):
                    code = tp.get('failReason', tp.get('fail_reason'))
                    desc = (TURN_PROBE_FAILURES[code]
                            if isinstance(code, int) and 0 <= code < len(TURN_PROBE_FAILURES) and TURN_PROBE_FAILURES[code]
                            else f'原因码 {code}')
                    self.wizard_state = 'failed'
                    self._wizard_cmd_action = ''
                    self._wizard_step_started_at = 0.0
                    self.wizard_message = f'步骤 2/4 转向探测失败：{desc}（{code}）'
                    self.changed.emit()
        elif self.wizard_step == 3:
            sid = telemetry.get('step_id') if isinstance(telemetry, dict) else None
            final = telemetry.get('step_id_analysis_final', True) if isinstance(telemetry, dict) else True
            if sid:
                if sid.get('state') == 1:
                    self._wizard_seen_active = True
                    if self._wizard_cmd_action == 'STEPID':
                        self._wizard_cmd_action = ''
                if sid.get('state') == 2 and self._wizard_seen_active and final:
                    self.wizard_step = 4
                    self._wizard_seen_active = False
                    self._wizard_step_started_at = 0.0
                    self.wizard_state = 'done'
                    self.wizard_message = '步骤 3/4 完成，请确认推荐参数后点击「一键应用全部并保存」'
                    self.changed.emit()
                elif sid.get('state') in (3, 4):
                    code = sid.get('failReason', sid.get('fail_reason'))
                    desc = (STEP_ID_FAILURES[code]
                            if isinstance(code, int) and 0 <= code < len(STEP_ID_FAILURES) and STEP_ID_FAILURES[code]
                            else f'原因码 {code}')
                    self.wizard_state = 'failed'
                    self._wizard_cmd_action = ''
                    self._wizard_step_started_at = 0.0
                    self.wizard_message = f'步骤 3/4 STEPID 失败：{desc}（{code}）'
                    self.changed.emit()

    def _stop_on_feedback_loss(self, now: float) -> bool:
        # 单向断流时继续 PING 会使板端看门狗失效。只对本机已启动的任务触发一次。
        if not self.heartbeat or now - self.last_feedback_at < MOTOR_FEEDBACK_TIMEOUT_S:
            return False
        self.board = None
        self.stop()
        self.message = '电机反馈超时，已撤销保活并请求停止，等待板端确认'
        self.feedbackLost.emit(self.message)
        self.changed.emit()
        return True

    def tick(self):
        now = time.monotonic()
        if self._stop_on_feedback_loss(now):
            return
        if self.heartbeat and now >= self.next_ping:
            self.worker.set_motor_ping(True)
            self.next_ping = now + .1
        if self.ff_sync_pending:
            self._flushFeedforwardSync()
        if (self.wizard_state == 'running' and self._wizard_cmd_action
                and self._wizard_cmd_sent_at > 0.0
                and now - self._wizard_cmd_sent_at >= 3.0):
            failed_cmd = self._wizard_cmd_action
            failed_step = self.wizard_step
            self._wizard_cmd_action = ''
            self._wizard_cmd_sent_at = 0.0
            self._wizard_step_started_at = 0.0
            self.stop()
            self.wizard_state = 'failed'
            self.wizard_message = f'步骤 {failed_step}/4 超时：{failed_cmd} 未在 3 s 内启动，已发送 STOP'
            self.changed.emit()
            return
        if self.wizard_state == 'running' and self._wizard_step_started_at > 0.0:
            step_timeout = (25.0 if self.wizard_step == 1
                            else (10.0 if self.wizard_step == 2
                                  else (6.0 if self.wizard_step == 3 else 0.0)))
            if step_timeout > 0.0 and now - self._wizard_step_started_at >= step_timeout:
                failed_step = self.wizard_step
                step_name = 'PROBEDZ' if failed_step == 1 else ('PROBETURN' if failed_step == 2 else 'STEPID')
                self._wizard_cmd_action = ''
                self._wizard_cmd_sent_at = 0.0
                self._wizard_step_started_at = 0.0
                self.stop()
                self.wizard_state = 'failed'
                self.wizard_message = f'步骤 {failed_step}/4 整步超时：{step_name} 超过 {step_timeout:.0f} s，已发送 STOP'
                self.changed.emit()
                return
        if not self.pending:
            return
        _, action, started = self.pending
        if action != 'SAVE' and now - started >= .05 and not self.late:
            self.late = True
            self.latency = '超过 50 ms，等待完成回包'
            self.changed.emit()
        if now - started >= (1.0 if action == 'SAVE' else .35):
            self.pending = None
            if action not in ('GETFF', 'GETTRKGYRO'):
                self.flow.clear()
            self.restoring = False
            if action in ('GETFF', 'GETTRKGYRO'):
                if action == 'GETTRKGYRO':
                    self.track_gyro_supported = False
                self.message = f'{action} 查询超时'
                if self.flow:
                    next_action, next_args = self.flow.popleft()
                    self.issue(next_action, next_args)
                else:
                    self.changed.emit()
                return
            if action == 'SAVE':
                self.save_status = '保存应答超时，正在核对板端记录'
                self.issue('GETSTORE')
                return
            if action == 'GETSTORE':
                self.store = None
                if self.save_attempt:
                    self.save_status = '保存结果未知，请重新查询板端配置'
                self.message = 'GETSTORE 查询超时'
                if self.wizard_state == 'running' and self.wizard_step == 4:
                    self._apply_awaiting_getstore = False
                    self._apply_verify_expected.clear()
                    self.stop()
                    self.wizard_state = 'failed'
                    self.wizard_message = '步骤 4/4 超时 (GETSTORE)，已发送 STOP'
                self.changed.emit()
                return
            if action == 'GETSPEED':
                self.speed_status = '轮速查询超时，请重新读取'
                self.message = self.speed_status
                self.changed.emit()
                return
            if self.save_status == '等待参数应用成功后保存':
                self.save_status = '参数应用结果未知，保存请求未发送'
            self.board = None
            self.message = f'{action} 超时，结果未知'
            if action != 'STATUS':
                self.issue('STATUS')
                self.message = f'{action} 超时，正在查询实际状态'
            if self.wizard_state in ('running', 'paused'):
                failed_step = self.wizard_step
                self._wizard_cmd_action = ''
                self._wizard_cmd_sent_at = 0.0
                self._wizard_step_started_at = 0.0
                self.stop()
                self.wizard_state = 'failed'
                self.wizard_message = f'步骤 {failed_step}/4 超时 ({action})，已发送 STOP'
            self.changed.emit()

    def confirm_store(self, values):
        self.store = values
        self.store_supported = True
        if self.ff_sync_awaiting_store:
            self.ff_sync_awaiting_store = False
            self.ff_sync_complete = True
            ram_state = '已存 Flash' if values[1] == 1 else 'RAM 未保存，可保存至 Flash'
            self.ff_sync_message = f'板端 Kv 已刷新 · {ram_state}'
            self.message = self.ff_sync_message
        if not self.save_attempt:
            return
        source, matches, sequence, state, error, last_id = values
        _, request_id, snapshot, interrupted = self.save_attempt
        self.save_attempt = None
        if interrupted:
            if source == 1 and matches and sequence and snapshot and self.config_snapshot() == snapshot:
                self.save_status = f'重连后读回参数与待保存值一致 · Flash 记录 {sequence}'
            else:
                self.save_status = '连接中断前的保存结果无法确认'
        elif last_id == request_id and matches and sequence and state in (1, 2) and error == 0:
            self.save_status = f'已核实板端保存成功 · Flash 记录 {sequence}'
        elif last_id == request_id and state == 3:
            self.save_status = f'保存失败 · {ERRORS.get(error, "未知错误")}（{error}）'
        else:
            self.save_status = '板端记录未能确认本次保存'

    @Slot(str, float, float)
    def receive(self, line, received_at, sent_at=0.0):
        if not self.connected:
            return
        if line.startswith('BOOT IMU_CAL_V1'):
            self.link(True, self.port)
            return
        if line.startswith(('H24,', 'H24 ')):
            self.h24_receipt = line.strip()
            if line.startswith('H24,OK,'):
                self.h24_running = True
                self.h24_error = False
                self.h24_status = '运行中：' + line.strip()
            elif line.startswith('H24,ERR,'):
                self.h24_running = False
                self.h24_error = True
                self.h24_status = '启动被拒绝：' + line.strip()
            elif line.startswith('H24,STOP,'):
                self.h24_running = False
                self.h24_error = False
                self.h24_status = '已急停：' + line.strip()
            else:
                self.h24_status = '运行回执：' + line.strip()
            self.changed.emit()
            return
        fields = line.split(',')
        if len(fields) < 6 or fields[:2] != ['MCTL', '1'] or not self.pending:
            return
        rid, action, started = self.pending
        if fields[2:4] != [str(rid), action]:
            return
        try:
            if fields[4] not in ('OK', 'ERR'):
                return
            if action in ('GETPID', 'SETPID') and fields[4] == 'OK':
                if len(fields) != 17 or fields[5] != 'A' or fields[11] != 'B':
                    return
                pid = dict(A=list(map(int, fields[6:11])), B=list(map(int, fields[12:17])))
                if action == 'SETPID' and pid['A'] != pid['B']:
                    return
                self.pid = pid
            else:
                values = list(map(int, fields[5:]))
                if fields[4] == 'ERR':
                    if len(values) != 1:
                        return
                elif action == 'SAVE':
                    if len(values) != 2 or not 1 <= values[0] <= MAX_ID or values[1] not in (1, 2):
                        return
                elif action == 'GETSTORE':
                    if (len(values) != 6 or values[0] not in STORE_SOURCES or values[1] not in (0, 1)
                            or values[3] not in (0, 1, 2, 3)
                            or any(not 0 <= values[i] <= MAX_ID for i in (2, 4, 5))):
                        return
                elif action in ('GETFF', 'SETFF'):
                    if (len(values) != 2
                            or any(not 300 <= value <= 8000 for value in values)):
                        return
                    self.ff = values
                    self.ff_supported = True
                    if action == 'GETFF' and any(item[0] == 'GETSTORE' for item in self.flow):
                        self.ff_sync_awaiting_store = True
                elif action in ('GETTRKGYRO', 'SETTRKGYRO'):
                    if len(values) != 1 or not 0 <= values[0] <= 1000:
                        return
                    self.track_gyro_kd_m = values[0]
                    self.track_gyro_supported = True
                elif action == 'GETSPEED':
                    if len(values) != 10:
                        return
                    sample_us, interval_us, encoder, wheel_mm, *speeds = values
                    if (not all(0 <= n <= MAX_ID for n in (sample_us, interval_us))
                            or not 0 <= encoder <= 3 or not 1 <= wheel_mm <= 500
                            or not all(-(2**31) <= n < 2**31 for n in speeds)):
                        return
                elif action in ('GETDZ', 'SETDZ'):
                    if len(values) != 4 or any(not 0 <= value <= 999 for value in values):
                        return
                    self.deadzone = values
                elif action in ('GETENC', 'SETENC'):
                    if len(values) != 8 or any(v not in (0, 1) for v in values[2:4]):
                        return
                    self.encoder = values
                else:
                    if (len(values) != 9 or any(v not in (0, 1) for v in values[:2])
                            or not 0 <= values[2] <= 3):
                        return
                    self.board = dict(zip(('ready', 'run', 'enc', 'fault', 'a', 'b',
                                           'duty_a', 'duty_b', 'timeout'), values))
        except ValueError:
            return
        self.pending = None
        elapsed = max(0., received_at - started) * 1000
        self.late = action != 'SAVE' and elapsed >= 50.
        if sent_at and started <= sent_at <= received_at:
            host_ms = (sent_at - started) * 1000
            round_trip_ms = (received_at - sent_at) * 1000
            breakdown = f'（主机 {host_ms:.2f} ms + 链路/板端 {round_trip_ms:.2f} ms）'
        else:
            breakdown = '（发送时间戳不可用）'
        self.latency = (f'{action} · 总 {elapsed:.2f} ms{breakdown}'
                        + (' · 超过 50 ms' if self.late else ''))
        if fields[4] == 'ERR':
            code = values[0]
            legacy_ff = action == 'GETFF' and code == 4
            legacy_gyro = action == 'GETTRKGYRO' and code == 4
            if not legacy_ff and not legacy_gyro:
                self.flow.clear()
            self.restoring = False
            self.message = f'{action} · {ERRORS.get(code, "未知错误")}（{code}）'
            if self.wizard_state == 'running' and action in (
                'PROBEDZ', 'SETDZ', 'PROBETURN', 'STEPID', 'SETPID', 'SETFF', 'SAVE',
                'GETSTORE', 'TARGET'
            ):
                self._wizard_cmd_action = ''
                self._apply_awaiting_getstore = False
                self._apply_verify_expected.clear()
                if self.wizard_step == 4 and action in ('GETSTORE', 'TARGET'):
                    self.stop()
                self.wizard_state = 'failed'
                self.wizard_message = f'步骤 {self.wizard_step}/4 失败：{self.message}'
            if legacy_ff:
                self.ff_supported = False
                self.ff = None
                self.message = '前馈接口不可用，已沿用当前板端参数'
                if self.flow:
                    next_action, next_args = self.flow.popleft()
                    self.issue(next_action, next_args)
                    return
            if legacy_gyro:
                self.track_gyro_supported = False
                self.track_gyro_kd_m = None
                self.message = '板端未提供陀螺阻尼读写接口，沿用默认值'
                if self.flow:
                    next_action, next_args = self.flow.popleft()
                    self.issue(next_action, next_args)
                    return
            if action == 'SETTRKGYRO' and code == 4:
                self.track_gyro_supported = False
                self.message = '板端未提供陀螺阻尼写入接口'
            if action == 'GETSPEED':
                self.speed_status = ('当前板端固件不支持读取轮速快照（4）'
                                     if code == 4 else self.message)
            if action == 'SAVE':
                self.save_attempt = None
                self.store = None
                self.save_status = f'板端保存失败 · {ERRORS.get(code, "未知错误")}（{code}）'
            elif self.save_status == '等待参数应用成功后保存':
                self.save_status = '参数应用被拒绝，保存请求未发送'
            if action in ('GETSTORE', 'SAVE') and code == 4:
                self.store_supported = False
                if self.save_attempt:
                    self.save_status = '板端不支持查询保存结果'
                    self.save_attempt = None
            if action == 'GETDZ' and code == 4:
                self.deadzone = None
                self.message = '板端尚未提供共享 PID / 死区接口'
            if action in ('START', 'STOP', 'PROBEDZ', 'STEPID', 'PROBETURN',
                          'MOVE', 'TURN', 'ARC', 'TRACK', 'SEQCLEAR', 'SEQADD', 'SEQSTART'):
                self.board = None
            self.changed.emit()
            return
        if action in ('ODOMRESET', 'SETENC'):
            self.odometryReset.emit(received_at)
        if action == 'GETSTORE':
            self.config_revision += 1
        elif action == 'TARGET':
            self.target_revision += 1
        if action == 'GETSPEED':
            # 单位 µm/s，直接换算为 cm/s，不用轮径重新计算。
            target_a, raw_a, filtered_a, target_b, raw_b, filtered_b = (
                f'{value / 10000:.4f}' for value in speeds
            )
            self.speed_snapshot = dict(
                sampleUs=str(sample_us), intervalUs=str(interval_us), encoder=encoder, wheelMm=wheel_mm,
                targetA=target_a if encoder else '—', targetB=target_b if encoder else '—',
                rawA=raw_a if encoder == 1 else '—', rawB=raw_b if encoder == 1 else '—',
                filteredA=filtered_a if encoder == 1 else '—', filteredB=filtered_b if encoder == 1 else '—',
            )
            self.speed_status = '板端轮速快照 · ' + (
                '等待首次采样', '反馈有效', '反馈采样过期', '编码器非法跳变'
            )[encoder]
            if wheel_mm != WHEEL_DIAMETER_MM:
                self.speed_status += (f' · 注意：板端轮径 {wheel_mm} mm 与上位机默认 '
                                      f'{WHEEL_DIAMETER_MM} mm 不一致')
        elif action == 'GETSTORE':
            self.confirm_store(values)
            if self._apply_awaiting_getstore and self.wizard_state == 'running' and self.wizard_step == 4:
                self._apply_awaiting_getstore = False
                self._apply_verify_expected.clear()
                self._wizard_cmd_action = ''
                self._wizard_cmd_sent_at = 0.0
                self._wizard_step_started_at = 0.0
                if values[1] == 1 and values[4] == 0:
                    self.wizard_state = 'done'
                    self.wizard_message = f'步骤 4/4 完成：{self.save_status}（GETSTORE 已核对一致）'
                else:
                    self.wizard_state = 'failed'
                    self.wizard_message = '步骤 4/4 核对失败：GETSTORE 未确认参数已一致保存'
        elif action == 'SAVE':
            sequence, state = values
            source = self.store[0] if self.store else None
            self.store = [source, 1, sequence, state, 0, rid]
            self.save_attempt = None
            self.save_status = f'已保存到板端 · Flash 记录 {sequence}'
            if state == 2:
                self.save_status += ' · 已核对相同记录'
            if self.wizard_state == 'running' and self.wizard_step == 4:
                if self._apply_awaiting_getstore:
                    self.wizard_message = '步骤 4/4：正在通过 GETSTORE 核对已保存参数...'
                    self.flow.append(('GETSTORE', ()))
                else:
                    self._wizard_cmd_action = ''
                    self.wizard_state = 'done'
                    self.wizard_message = f'步骤 4/4 完成：{self.save_status}'
        elif action in ('SETPID', 'SETDZ', 'SETENC', 'SETFF') and self.store:
            self.store[1] = None
        if action in self._apply_verify_expected and self.wizard_state == 'running' and self.wizard_step == 4:
            expected = self._apply_verify_expected.pop(action)
            actual = (self.pid['A'] if action == 'SETPID' and self.pid
                      else (self.deadzone if action == 'SETDZ'
                            else (list(self.ff) if action == 'SETFF' and self.ff else None)))
            if actual != expected:
                self.flow.clear()
                self._apply_verify_expected.clear()
                self._apply_awaiting_getstore = False
                self._wizard_cmd_action = ''
                self.wizard_state = 'failed'
                self.wizard_message = f'步骤 4/4 回包核对失败：{action} 期望 {expected}，实际 {actual}'
                self.changed.emit()
                return
        if action == 'STOP' and (self.board['run'] or self.board['duty_a'] or self.board['duty_b']):
            self.board = None
            self.message = '停止回包未确认待机与零输出，请查询设备状态'
            self.changed.emit()
            return
        if action in ('START', 'PROBEDZ', 'STEPID', 'PROBETURN',
                      'MOVE', 'TURN', 'ARC', 'TRACK', 'SEQSTART') and self.board['run']:
            self.heartbeat = True
            self.start_ack_at = self.last_feedback_at = received_at
            if self._stop_on_feedback_loss(time.monotonic()):
                return
            self.next_ping = self.start_ack_at + .1
            self.worker.set_motor_ping(True)
        elif action == 'START':
            self.message = '启动回包未确认驱动已使能，请查询设备状态'
            self.changed.emit()
            return
        elif self.board and not self.board['run']:
            self.heartbeat = False
            self.worker.set_motor_ping(False)
        self.message = f'{action} 完成'
        if action == 'TARGET':
            if not self.board['run']:
                self.message = '最终目标已设定 · 待机'
            elif self.board['a'] == 0 and self.board['b'] == 0:
                self.message = '零速目标已接受 · 板端按斜坡减速，驱动仍使能'
            else:
                self.message = '最终目标已接受 · 实际轮速见反馈'
        elif action == 'START':
            self.message = '驱动已使能 · 板端从零起步'
        elif action == 'STEPID':
            self.message = '开环阶跃辨识进行中 · 保活已开启'
        elif action == 'PROBEDZ':
            self.message = '四向死区标定进行中 · 保活已开启'
        elif action in ('MOVE', 'TURN'):
            self.message = ('运动任务已启动 · 保活已开启' if self.board['run'] else
                            '运动任务回包未确认驱动已使能，请查询设备状态')
        elif action == 'TRACK':
            self.message = ('灰度循迹已启动 · 保活已开启' if self.board['run'] else
                            '循迹回包未确认驱动已使能，请查询设备状态')
        elif action == 'SEQSTART':
            self.message = ('组合任务已启动 · 保活已开启' if self.board['run'] else
                            '组合任务回包未确认驱动已使能，请查询设备状态')
        elif action == 'PROBETURN':
            self.message = '航向极性探测进行中 · 保活已开启'
        elif action == 'STOP':
            self.last_stop_at = received_at
            self.motion_active = False
            self.stopConfirmed.emit(received_at)
            self.message = '驱动已关闭 · 车轮可能继续滑行'
        if self.ff_sync_complete:
            self.message = self.ff_sync_message
            self.ff_sync_complete = False
        if action in ('SETPID', 'SETENC', 'SETDZ', 'SETFF', 'TARGET') and not self.restoring:
            config = self.local_config()
            if action == 'SETPID':
                config.pop('pid', None)
                config['shared_pid'] = self.pid['A']
            elif action == 'SETENC':
                config['encoder'] = self.encoder[:4]
            elif action == 'SETDZ':
                config['deadzone'] = self.deadzone
            elif action == 'SETFF' and self.ff:
                config['feedforward'] = list(self.ff)
            else:
                config['targets'] = [self.board['a'], self.board['b']]
            self.save_config(config)
        self.advance()
