"""MPID v1 流式解析、时间轴和波形快照。"""
import csv
import math
import time
from bisect import bisect_left
from collections import deque
from dataclasses import asdict
from operator import itemgetter

from PySide6.QtCore import QObject, Property, QUrl, Signal, Slot
from backend.plot_buckets import MAX_PLOT_BUCKETS, PlotBuckets
from backend.pid_autotune import STYLE_NAMES, compute_imc_pi, evaluate_closed_loop_step, identify_fopdt
from backend.wheel_speed import DEFAULT_ENCODER_CPR, rpm_to_cm_s

MASK = 0xffffffff
HALF = 0x80000000
# 固件持续发送 MPID，MODOM 周期为 100 ms。按串口接收时刻判定反馈时效。
MOTOR_FEEDBACK_TIMEOUT_S = 0.5
FIELDS = ('seq', 't_us', 'dt_us', 'run', 'enc', 'fault', 'target_a', 'raw_a',
          'filtered_a', 'duty_a', 'target_b', 'raw_b', 'filtered_b', 'duty_b')
ENC = ('等待反馈', '反馈有效', '采样间隔超限', '编码器非法跳变')
FAULT = (
    '无速度环故障', '上位机保活超时，请检查串口与保活',
    '采样过期，请检查主循环阻塞', '编码器跳变，请检查两相信号',
    'A 路反馈超时或方向相反，请检查接线、方向和堵转',
    'B 路反馈超时或方向相反，请检查接线、方向和堵转',
    'PID 数值异常，请检查参数和反馈',
)
HEADING = ('航向保持关闭', '航向保持中', 'IMU 不可用', '航向失锁已停机')
TRACK_SEGMENTS = ('直线', '左弯', '右弯')
DZ_PROBE_STATES = ('空闲', '标定进行中', '标定完成', '标定失败', '已中止')
DZ_PROBE_STAGES = ('A 正转', 'A 反转', 'B 正转', 'B 反转')
DZ_PROBE_FAILURES = (
    '', '达到安全 PWM 上限仍未起转', '编码器检测到反方向位移',
    '上位机保活超时', '编码器故障', '被停止命令打断',
)
DZ_PROBE_WHEELS = ('A 正', 'A 反', 'B 正', 'B 反')
STEP_ID_STATES = ('空闲', '阶跃辨识进行中', '阶跃采样完成', '辨识动作失败', '已中止')
STEP_ID_FAILURES = (
    '', '编码器方向与前进定义相反', '上位机保活超时', '编码器故障',
    '被停止命令打断', '超过四圈安全行程', '参数或安全 PWM 限幅不满足',
)
STEP_ID_PHASES = ('', '低速基线阶段', '高 PWM 阶跃响应阶段')
TURN_PROBE_STATES = ('空闲', '转向探测中', '方向已标定', '转向探测失败', '已中止')
TURN_PROBE_FAILURES = ('', 'IMU 姿态失效或数据过期', '安全时间内转角不足 8°',
                       '上位机保活超时', '编码器故障', '被停止命令打断')
MOTION_MODES = ('空闲', '定距直行', '定角转向', '灰度循迹', '静止等待', '圆弧')
MOTION_STATES = ('待机', '执行中', '已完成', '失败', '已中止')
MOTION_FAILURES = ('无', 'IMU 姿态不可用或已失锁', '运动任务超时', '上位机保活超时',
                   '编码器反馈故障', '被停止命令打断', '速度环故障', '循迹丢线或全路命中超时',
                   '灰度传感器不可用或数据过期')
SEQUENCE_STATES = ('待机', '执行中', '已完成', '失败', '已中止')


def uint(value):
    if not value.isdigit() or len(value) > 10 or int(value) > MASK:
        raise ValueError('uint32')
    return int(value)


def parse_sample(fields):
    if len(fields) != 16 or fields[1] != b'1':
        raise ValueError('MPID v1')
    values = [uint(v) for v in fields[2:8]]
    if values[3] not in (0, 1):
        raise ValueError('run')
    for start in (8, 12):
        rpm = [float(v) for v in fields[start:start+3]]
        duty = int(fields[start+3])
        if any(not math.isfinite(v) or abs(v) > 100000 for v in rpm) or abs(duty) > 1000:
            raise ValueError('range')
        values.extend((*rpm, duty))
    return dict(zip(FIELDS, values))


class MotorModel(QObject):
    changed = Signal()
    stepDone = Signal()
    plotDataChanged = Signal()
    plotRateChanged = Signal()
    exportMessage = Signal(str)

    def __init__(self):
        super().__init__()
        self.rows = deque(maxlen=12000)
        self._plot = dict(xStart=0., xEnd=10., yMin=-1., yMax=1., curves={},
                          lanes=[], notice='等待 MPID v1 遥测')
        self._pwm_plot = self._plot
        self._plot_ticks = 0
        self._plot_rate = '0.0'
        self._plot_rate_started = time.monotonic()
        self.reset()

    def reset(self):
        self.rows.clear()
        self.session_rows = deque(maxlen=12000)
        self.buffer = b''
        self.discard = False
        self.gap = True
        self.new_session = False
        self.lost = self.invalid = self.received = 0
        self.stats = None
        self.heading = None
        self.heading_history = deque(maxlen=12000)
        self.pending_headings = {}
        self.deadzone_probe = None
        self.session_revision = 0
        self.probe_done_revision = 0
        self.turn_probe = None
        self.turn_probe_done_revision = 0
        self.odometry = None
        self._odom_received_at = None
        self._odom_reset_at = None
        self._stop_at = None
        self.motion = None
        self.sequence = None
        self.track = None
        self.ball = None
        self._track_seq = 0
        self.last_move_review = {}
        self._move_session = None
        self._pending_move_target = None
        self.step_id = None
        self.step_id_models = None
        self.step_id_style_results = {}
        self.step_id_analysis_error = ''
        self.step_id_analysis_final = False
        self._step_id_fit_sig = None
        self.pid_tune_style = 'balanced'
        self._closed_loop_samples = {channel: deque(maxlen=2000) for channel in ('a', 'b')}
        self._closed_loop_targets = {'a': None, 'b': None}
        self.closed_loop_eval = {'a': None, 'b': None}
        self.closed_loop_history = deque(maxlen=5)
        self.step_pid_a = None
        self.step_done_revision = 0
        self.host_times = deque(maxlen=201)
        self.scale = '默认 1768 CPR（13线 34:1 四倍频），待读取板端参数'
        self.stale = False
        self._last_emit_at = 0.0
        self.plot_key = None
        self._frozen_rows = None
        self._frozen_heading_history = None
        self._display_rows = []
        self._plot_buckets = PlotBuckets(itemgetter('seconds'), itemgetter('break_before'))
        self._pwm_buckets = PlotBuckets(itemgetter('seconds'), itemgetter('break_before'))
        self.changed.emit()

    def stream_gap(self):
        self.buffer = b''
        self.discard = True
        self.gap = True

    def disconnected(self) -> None:
        self.stream_gap()
        self.stale = bool(self.rows)
        self.host_times.clear()
        self._odom_received_at = None
        self.track = None
        self.step_id_models = None
        self.step_id_style_results = {}
        self.step_id_analysis_error = ''
        self.step_id_analysis_final = False
        self._step_id_fit_sig = None
        self.closed_loop_history.clear()
        self.step_pid_a = None
        self.changed.emit()

    @Slot()
    def clearWizardState(self) -> None:
        """启动新一轮一键标定时清空旧探测与推荐结果。"""
        self.deadzone_probe = None
        self.turn_probe = None
        self.step_id = None
        self.step_id_models = None
        self.step_id_style_results = {}
        self.step_id_analysis_error = ''
        self.step_id_analysis_final = False
        self._step_id_fit_sig = None
        self.changed.emit()

    @Slot('QVariantList')
    def note_step_id(self, pid_a) -> None:
        """记录下发阶跃时板端实际生效的共享 PID（仅 A 路共享值有意义）。"""
        self.step_pid_a = list(pid_a) if pid_a else None

    @Slot(int, object)
    def note_move_command(self, target_mm, target_yaw_deg) -> None:
        """记录最近一次 MOVE 指令目标，用于 7 字段绝对航向复盘。"""
        self._pending_move_target = (
            int(target_mm),
            None if target_yaw_deg is None else float(target_yaw_deg),
        )

    @Slot(float)
    def confirm_stopped(self, received_at: float) -> None:
        # STOP 已确认零输出。若最后一条 MMOT/MSEQ 丢失，旧任务不能继续占用控制入口。
        self._stop_at = received_at
        if self.motion and self.motion['state'] == 1:
            self.motion = None
        if self.sequence and self.sequence['state'] == 1:
            self.sequence = None
        self.changed.emit()

    @Slot(float)
    def invalidate_odometry(self, received_at: float) -> None:
        # 控制回包和显示队列分别投递，清零前的里程可能仍在排队。
        self._odom_reset_at = received_at
        if self._odom_received_at is None or self._odom_received_at <= received_at:
            self.odometry = None
            self._odom_received_at = None
            self.changed.emit()

    def _reset_session_analysis(self):
        self.session_rows.clear()
        self.step_id = None
        self.step_id_models = None
        self.step_id_style_results = {}
        self.step_id_analysis_error = ''
        self.step_id_analysis_final = False
        self._step_id_fit_sig = None
        for channel in ('a', 'b'):
            self._closed_loop_samples[channel].clear()
            self._closed_loop_targets[channel] = None
            self.closed_loop_eval[channel] = None
        self.closed_loop_history.clear()
        self.step_pid_a = None
        self.step_done_revision = 0

    def _try_identify_step(self):
        if (not self.step_id or self.step_id['state'] != 2 or self.step_id_analysis_final
                or not self.session_rows):
            return
        last = self.session_rows[-1]
        if last['run']:
            return
        relative_us = (last['t_us'] - self.step_id['step_t_us']) & MASK
        if relative_us >= HALF or relative_us < 500000:
            return
        step_t_us = self.step_id['step_t_us']
        resp_count = 0
        resp_last_us = 0
        for row in self.session_rows:
            rel = (row['t_us'] - step_t_us) & MASK
            if rel < HALF and rel <= 800000:
                resp_count += 1
                resp_last_us = row['t_us']
        fit_sig = (resp_count, resp_last_us, step_t_us)
        if getattr(self, '_step_id_fit_sig', None) == fit_sig:
            return
        self._step_id_fit_sig = fit_sig

        try:
            samples = tuple(self.session_rows)
            rec_dz = (self.deadzone_probe or {}).get('recommended') or []
            dz_a = rec_dz[0] if len(rec_dz) >= 1 and rec_dz[0] > 0 else None
            dz_b = rec_dz[2] if len(rec_dz) >= 3 and rec_dz[2] > 0 else None
            models = {
                'a': identify_fopdt(samples, self.step_id['step_t_us'],
                                    self.step_id['lowA'], self.step_id['highA'], 'a',
                                    deadzone_permille=dz_a),
                'b': identify_fopdt(samples, self.step_id['step_t_us'],
                                    self.step_id['lowB'], self.step_id['highB'], 'b',
                                    deadzone_permille=dz_b),
            }
            styles = {'balanced': compute_imc_pi(models['a'], models['b'], 'balanced')}
        except ValueError as exc:
            self.step_id_analysis_error = str(exc)
            return
        self.step_id_models = {channel: asdict(model) for channel, model in models.items()}
        self.step_id_style_results = styles
        self.step_id_analysis_error = ''
        self.step_id_analysis_final = True

    @Slot(str)
    def setPidTuneStyle(self, style):
        if style != 'balanced' or style == self.pid_tune_style:
            return
        self.pid_tune_style = 'balanced'
        self.changed.emit()

    def feed(self, data: bytes) -> None:
        self.feed_timed([(data, time.monotonic())])

    def feed_timed(self, chunks: list[tuple[bytes, float]]) -> None:
        prev_stale = self.stale
        prev_motion = self.motion
        prev_probe = self.deadzone_probe
        prev_turn_probe = self.turn_probe
        prev_step_id = self.step_id
        updated = False
        for data, received_at in chunks:
            updated |= self._feed_chunk(data, received_at)
        now = time.monotonic()
        expired = self._expire_feedback(now)
        state_changed = (
            expired
            or self.stale != prev_stale
            or self.motion is not prev_motion
            or self.deadzone_probe is not prev_probe
            or self.turn_probe is not prev_turn_probe
            or self.step_id is not prev_step_id
        )
        if state_changed:
            self._last_emit_at = now
            self.changed.emit()
        elif updated and (now - self._last_emit_at >= 0.033):
            self._last_emit_at = now
            self.changed.emit()

    def _expire_feedback(self, now: float) -> bool:
        expired = False
        if (self._odom_received_at is not None
                and now - self._odom_received_at >= MOTOR_FEEDBACK_TIMEOUT_S):
            self._odom_received_at = None
            expired = True
        if (not self.stale and self.host_times
                and now - self.host_times[-1] >= MOTOR_FEEDBACK_TIMEOUT_S):
            self.stale = True
            expired = True
        return expired

    def _feed_chunk(self, data: bytes, received_at: float) -> bool:
        # 以行帧分派并保留设备时间戳；图表快照由解析后的样本统一构建。
        parts = data.split(b'\n')
        parts[0] = self.buffer + parts[0]
        updated = False
        for raw in parts[:-1]:
            if self.discard:
                self.discard = False
                continue
            raw = raw.removesuffix(b'\r')
            try:
                if raw.startswith(b'MPID,'):
                    if len(raw) > 123:
                        raise ValueError('line length')
                    row = parse_sample(raw.split(b','))
                    self.append(row, received_at)
                    updated = True
                elif raw.startswith(b'MPIDSTAT,'):
                    fields = raw.split(b',')
                    if len(fields) != 6 or fields[1] != b'1':
                        raise ValueError('MPIDSTAT v1')
                    self.stats = tuple(map(uint, fields[2:]))
                    updated = True
                elif raw.startswith(b'MHD,'):
                    fields = raw.split(b',')
                    if len(fields) != 8 or fields[1] != b'1':
                        raise ValueError('MHD v1')
                    sequence, time_us, sample_us, mode = map(uint, fields[2:6])
                    error_cdeg, trim_crpm = map(int, fields[6:8])
                    if mode > 3 or not all(-(2**31) <= value < 2**31
                                           for value in (error_cdeg, trim_crpm)):
                        raise ValueError('MHD range')
                    heading = dict(sequence=sequence, timeUs=time_us, sampleUs=sample_us,
                                   mode=mode, errorCdeg=error_cdeg, trimCrpm=trim_crpm)
                    match = next((row for row in reversed(self.rows)
                                  if row['seq'] == sequence), None)
                    if match is not None:
                        self._record_heading(heading, match)
                    else:
                        self.pending_headings[sequence] = heading
                        if len(self.pending_headings) > 128:
                            self.pending_headings.pop(next(iter(self.pending_headings)))
                    self.heading = heading
                    updated = True
                elif raw.startswith(b'MDZ,'):
                    fields = raw.split(b',')
                    if len(fields) not in (13, 14) or fields[1] != b'1':
                        raise ValueError('MDZ v1')
                    values = list(map(uint, fields[2:]))
                    state, stage, fail_reason = values[:3]
                    deadzone = values[3:7]
                    breakaway = values[7:11]
                    flipped_mask = values[11] if len(values) == 12 else 0
                    if (state > 4 or stage > 4 or fail_reason > 5
                            or flipped_mask > 3
                            or any(value > 999 for value in deadzone)
                            or any(value > 300 for value in breakaway)
                            or (state == 1 and stage > 3)
                            or (state == 2 and stage != 4)):
                        raise ValueError('MDZ range')
                    previous_state = self.deadzone_probe['state'] if self.deadzone_probe else -1
                    self.deadzone_probe = dict(
                        state=state, stage=stage, failReason=fail_reason,
                        deadzone=deadzone, breakaway=breakaway,
                        flippedMask=flipped_mask,
                        recommended=[value - 10 if value > 10 else 0 for value in breakaway],
                    )
                    if state == 2 and previous_state != 2 and flipped_mask:
                        self.probe_done_revision += 1
                    updated = True
                elif raw.startswith(b'MHT,'):
                    fields = raw.split(b',')
                    if len(fields) != 6 or fields[1] != b'1':
                        raise ValueError('MHT v1')
                    state, fail_reason, heading_invert = map(uint, fields[2:5])
                    delta_yaw_cdeg = int(fields[5])
                    if (state > 4 or fail_reason > 5 or heading_invert > 1
                            or not -(2**31) <= delta_yaw_cdeg < 2**31):
                        raise ValueError('MHT range')
                    previous_state = self.turn_probe['state'] if self.turn_probe else -1
                    self.turn_probe = dict(state=state, failReason=fail_reason,
                                           headingInvert=bool(heading_invert),
                                           deltaYawCdeg=delta_yaw_cdeg)
                    if state == 2 and previous_state != 2:
                        self.turn_probe_done_revision += 1
                    updated = True
                elif raw.startswith(b'MSID,'):
                    fields = raw.split(b',')
                    if len(fields) != 10 or fields[1] != b'1':
                        raise ValueError('MSID v1')
                    values = list(map(uint, fields[2:]))
                    state, phase, fail_reason, low_a, high_a, low_b, high_b, step_t_us = values
                    if (state > 4 or phase > 2 or fail_reason > 6
                            or any(value > 600 for value in (low_a, high_a, low_b, high_b))
                            or (state == 1 and phase not in (1, 2))
                            or (state == 2 and phase != 2)):
                        raise ValueError('MSID range')
                    previous_state = self.step_id['state'] if self.step_id else -1
                    if state == 1 and previous_state != 1:
                        self.step_id_models = None
                        self.step_id_style_results = {}
                        self.step_id_analysis_error = ''
                        self.step_id_analysis_final = False
                    self.step_id = dict(
                        state=state, phase=phase, failReason=fail_reason,
                        lowA=low_a, highA=high_a, lowB=low_b, highB=high_b,
                        step_t_us=step_t_us,
                    )
                    if state == 2:
                        self._try_identify_step()
                        if previous_state != 2:
                            self.step_done_revision += 1
                            self.stepDone.emit()
                    updated = True
                elif raw.startswith(b'MODOM,'):
                    fields = raw.split(b',')
                    if len(fields) != 10 or fields[1] != b'1':
                        raise ValueError('MODOM v1')
                    time_us = uint(fields[2])
                    values = list(map(int, fields[3:9]))
                    valid = uint(fields[9])
                    if (valid not in (0, 1) or
                            any(not -(2**31) <= value < 2**31 for value in values)):
                        raise ValueError('MODOM range')
                    if self._odom_reset_at is not None and received_at <= self._odom_reset_at:
                        continue
                    if self.odometry is not None:
                        advance = (time_us - self.odometry['timeUs']) & MASK
                        if not 0 < advance < HALF:
                            continue
                    self.odometry = dict(
                        timeUs=time_us, xMm=values[0], yMm=values[1], distMm=values[2],
                        distAMm=values[3], distBMm=values[4], yawCdeg=values[5], valid=bool(valid),
                    )
                    if self._move_session is not None and valid:
                        self._move_session['hasValidImu'] = True
                        dx = values[0] - self._move_session['xMm']
                        dy = values[1] - self._move_session['yMm']
                        yaw0 = math.radians(self._move_session['yawDeg'])
                        cte = abs(-dx * math.sin(yaw0) + dy * math.cos(yaw0))
                        if cte > self._move_session['maxCteMm']:
                            self._move_session['maxCteMm'] = cte
                    self._odom_received_at = received_at
                    updated = True
                elif raw.startswith(b'MMOT,'):
                    fields = raw.split(b',')
                    if len(fields) != 8 or fields[1] != b'1':
                        raise ValueError('MMOT v1')
                    mode, state, reason = map(uint, fields[2:5])
                    target, progress, error = map(int, fields[5:8])
                    if (mode > 5 or state > 4 or reason > 8 or
                            any(not -(2**31) <= value < 2**31
                                for value in (target, progress, error))):
                        raise ValueError('MMOT range')
                    if state == 1 and self._stop_at is not None and received_at <= self._stop_at:
                        continue
                    self.motion = dict(mode=mode, state=state, reason=reason,
                                       target=target, progress=progress, error=error)
                    if mode == 1 and state == 1:
                        if self._move_session is None or self._move_session.get('target') != target:
                            odom = self.odometry or {}
                            base_yaw = odom.get('yawCdeg', 0) / 100.0
                            if (self._pending_move_target is not None
                                    and self._pending_move_target[0] == target):
                                if self._pending_move_target[1] is not None:
                                    base_yaw = self._pending_move_target[1]
                                self._pending_move_target = None
                            self._move_session = {
                                'target': target,
                                'xMm': odom.get('xMm', 0),
                                'yMm': odom.get('yMm', 0),
                                'yawDeg': base_yaw,
                                'hasValidImu': bool(odom.get('valid', False)),
                                'maxCteMm': 0.0,
                            }
                    elif mode == 1 and state in (2, 3, 4) and self._move_session is not None:
                        odom = self.odometry or {}
                        curr_yaw = odom.get('yawCdeg', 0) / 100.0
                        yaw_err = ((curr_yaw - self._move_session['yawDeg'] + 180.0) % 360.0) - 180.0
                        imu_valid = bool(self._move_session.get('hasValidImu') and odom.get('valid', False))
                        self.last_move_review = {
                            'valid': True,
                            'imuValid': imu_valid,
                            'distErrorMm': error,
                            'maxCteMm': round(self._move_session['maxCteMm'], 1),
                            'yawErrorDeg': round(yaw_err, 2),
                            'stateText': MOTION_STATES[state] if 0 <= state < len(MOTION_STATES) else '未知状态',
                        }
                        self._move_session = None
                    updated = True
                elif raw.startswith(b'MSEQ,'):
                    fields = raw.split(b',')
                    if len(fields) != 7 or fields[1] != b'1':
                        raise ValueError('MSEQ v1')
                    state, reason, current, total, mode = map(uint, fields[2:])
                    if (state > 4 or reason > 8 or current > 16 or total > 16 or mode > 5
                            or current > total
                            or (state == 0 and (current != 0 or mode != 0))
                            or (state == 1 and not 1 <= current <= total)
                            or (state == 1 and mode == 0)
                            or (state == 2 and (total == 0 or current != total or mode == 0))
                            or (state in (3, 4) and
                                (total == 0 or not 1 <= current <= total or mode == 0))):
                        raise ValueError('MSEQ range')
                    if state == 1 and self._stop_at is not None and received_at <= self._stop_at:
                        continue
                    self.sequence = dict(state=state, reason=reason, currentStep=current,
                                         totalSteps=total, stepMode=mode)
                    updated = True
                elif raw.startswith(b'MTRK,'):
                    fields = raw.split(b',')
                    if len(fields) not in (8, 9) or fields[1] != b'1':
                        raise ValueError('MTRK v1')
                    bits_mask, active_count = map(uint, fields[2:4])
                    position_c, diff_crpm = map(int, fields[4:6])
                    lost_ms, junctions = map(uint, fields[6:8])
                    segment = uint(fields[8]) if len(fields) == 9 else 0
                    if (bits_mask > 0xFF or active_count > 8 or segment > 2 or
                            not -(2**31) <= position_c < 2**31 or
                            not -(2**31) <= diff_crpm < 2**31):
                        raise ValueError('MTRK range')
                    self.track = dict(bitsMask=bits_mask, activeCount=active_count,
                                      positionC=position_c, diffCrpm=diff_crpm,
                                      lostMs=lost_ms, junctions=junctions,
                                      segment=segment)
                    self._track_seq += 1
                    updated = True
                elif raw.startswith(b'MBAL,'):
                    fields = raw.split(b',')
                    if len(fields) != 8 or fields[1] != b'1':
                        raise ValueError('MBAL v1')
                    pos_01mm, target_01mm = int(fields[2]), int(fields[3])
                    vis_valid, cmd_cdeg, enabled = int(fields[4]), int(fields[5]), int(fields[6])
                    frames = uint(fields[7])
                    if vis_valid not in (0, 1) or enabled not in (0, 1):
                        raise ValueError('MBAL flags')
                    self.ball = dict(posMm=pos_01mm * 0.1, targetMm=target_01mm * 0.1,
                                     valid=bool(vis_valid), cmdDeg=cmd_cdeg * 0.01,
                                     enabled=bool(enabled), frames=frames)
                    updated = True
                elif raw.startswith(b'BOOT IMU_CAL_V1'):
                    self.new_session = True
                    self.session_revision += 1
                    self.stats = None
                    self.heading = None
                    self.heading_history.clear()
                    self._frozen_heading_history = None
                    self.pending_headings.clear()
                    self.deadzone_probe = None
                    self.turn_probe = None
                    self.odometry = None
                    self._odom_received_at = None
                    self.motion = None
                    self.sequence = None
                    self.track = None
                    self.ball = None
                    self.probe_done_revision = 0
                    self.turn_probe_done_revision = 0
                    self.host_times.clear()
                    self.plot_key = None
                    self._reset_session_analysis()
                    updated = True
                elif raw.startswith(b'LOG MPID_V1 '):
                    if b'init=0' in raw:
                        self.scale = '电机初始化失败'
                    else:
                        fields = {}
                        for token in raw.decode('ascii', 'ignore').split():
                            if '=' in token:
                                k, v = token.split('=', 1)
                                fields[k] = v
                        try:
                            cpr_a = int(fields['counts_per_rev_a'])
                            cpr_b = int(fields['counts_per_rev_b'])
                        except (KeyError, ValueError):
                            self.scale = f'默认 {DEFAULT_ENCODER_CPR} CPR，板端启动参数待查询'
                        else:
                            if cpr_a == DEFAULT_ENCODER_CPR and cpr_b == DEFAULT_ENCODER_CPR:
                                self.scale = f'开机 CPR A {cpr_a} / B {cpr_b}（与默认 {DEFAULT_ENCODER_CPR} 一致）'
                            else:
                                da, db = cpr_a - DEFAULT_ENCODER_CPR, cpr_b - DEFAULT_ENCODER_CPR
                                self.scale = (f'开机 CPR A {cpr_a} / B {cpr_b}'
                                              f'（较默认 {DEFAULT_ENCODER_CPR} 差异 {da:+d} / {db:+d}）')
                    updated = True
            except ValueError:
                self.invalid += 1
                updated = True
        tail = parts[-1]
        if len(tail) > 1024:
            self.discard = True
        self.buffer = b'' if self.discard else tail
        return updated

    def append(self, row, now):
        previous = self.rows[-1] if self.rows else None
        session_restart = self.new_session
        seconds, gap = 0., self.gap
        if previous:
            seq_delta = (row['seq'] - previous['seq']) & MASK
            time_delta = (row['t_us'] - previous['t_us']) & MASK
            if self.new_session or (seq_delta >= HALF and time_delta >= HALF):
                session_restart = True
                self.host_times.clear()
                self.stats = None
                seconds = previous['seconds'] + 0.01
                gap = True
            elif not 0 < seq_delta < HALF or not 0 < time_delta < HALF:
                return
            else:
                self.lost += seq_delta - 1
                seconds = previous['seconds'] + time_delta / 1e6
                gap |= seq_delta != 1 or time_delta > 50000
        if session_restart:
            self._reset_session_analysis()
        heading = self.heading or {}
        row.update(seconds=seconds, break_before=int(gap),
                   heading_mode=heading.get('mode', ''),
                   heading_error_cdeg=heading.get('errorCdeg', ''),
                   heading_trim_crpm=heading.get('trimCrpm', ''))
        self.new_session = False
        self.stale = False
        self.gap = False
        self.rows.append(row)
        self.session_rows.append(row)
        self.received += 1
        self.host_times.append(now)
        for channel in ('a', 'b'):
            target = row[f'target_{channel}']
            old_target = self._closed_loop_targets[channel]
            target_changed = old_target is not None and abs(target - old_target) > 0.005
            samples = self._closed_loop_samples[channel]
            if target_changed:
                samples.clear()
                if previous is not None and not session_restart:
                    samples.append(previous)
            self._closed_loop_targets[channel] = target
            samples.append(row)
            if target_changed or self.received % 10 == 0:
                try:
                    metrics = evaluate_closed_loop_step(samples, target, channel)
                except ValueError:
                    metrics = None
                self.closed_loop_eval[channel] = metrics
                self._record_closed_loop(channel, target, metrics)
        self._try_identify_step()
        pending_heading = self.pending_headings.pop(row['seq'], None)
        if pending_heading:
            self._record_heading(pending_heading, row)

    def _record_closed_loop(self, channel, target, metrics):
        if not metrics:
            return
        key = (channel, round(target, 3), metrics['sample_count'])
        entry = dict(
            key=key,
            channel=channel.upper(),
            targetRpm=target,
            pidA=list(self.step_pid_a) if self.step_pid_a else [],
            metrics=dict(metrics),
        )
        if self.closed_loop_history and self.closed_loop_history[-1]['key'] == key:
            self.closed_loop_history[-1] = entry
        else:
            self.closed_loop_history.append(entry)

    def _record_heading(self, heading, row):
        previous = self.heading_history[-1] if self.heading_history else None
        seconds = row['seconds']
        heading.update(
            seconds=seconds,
            break_before=int(previous is None or heading['mode'] not in (1, 3)
                            or previous['mode'] not in (1, 3)
                            or seconds - previous['seconds'] > 0.15),
        )
        self.heading_history.append(heading)

    @Property('QVariantMap', notify=changed)
    def summary(self):
        row = self.rows[-1] if self.rows else None
        heading_mode = self.heading['mode'] if self.heading else -1
        heading_error = self.heading['errorCdeg'] if self.heading else None
        heading_trim = self.heading['trimCrpm'] if self.heading else None
        heading_adjustment_visible = heading_mode in (1, 3) and heading_error is not None
        heading_adjustment_text = (
            f"偏差 {heading_error / 100:+.2f}° · 纠偏 {heading_trim / 100:+.2f} RPM"
            f"（{rpm_to_cm_s(heading_trim / 100):+.2f} cm/s）"
            if heading_adjustment_visible and heading_trim is not None else ''
        )
        probe = self.deadzone_probe
        probe_state = probe['state'] if probe else -1
        probe_stage = probe['stage'] if probe else -1
        probe_failure = probe['failReason'] if probe else 0
        probe_breakaway = probe['breakaway'] if probe else []
        probe_recommended = probe['recommended'] if probe else []
        probe_flipped_mask = probe['flippedMask'] if probe else 0
        flipped_wheels = [name for bit, name in ((1, 'A 路'), (2, 'B 路'))
                          if probe_flipped_mask & bit]
        probe_flipped_text = ('自动翻转编码器方向：' + '、'.join(flipped_wheels)
                              if flipped_wheels else '未自动翻转编码器方向')
        probe_stage_text = (
            f'正在测 {DZ_PROBE_STAGES[probe_stage]}…'
            if probe_state == 1 and 0 <= probe_stage < 4 else
            '四向测量完成' if probe_state == 2 else
            DZ_PROBE_STATES[probe_state] if 0 <= probe_state < len(DZ_PROBE_STATES) else ''
        )
        probe_failure_text = (DZ_PROBE_FAILURES[probe_failure]
                              if 0 <= probe_failure < len(DZ_PROBE_FAILURES) else '未知失败原因')
        probe_breakaway_text = ' · '.join(
            f'{name} {value}‰' if value else f'{name} —'
            for name, value in zip(DZ_PROBE_WHEELS, probe_breakaway)
        ) if probe_breakaway else '尚无起转数据'
        probe_recommended_text = ' · '.join(
            f'{name} {value}‰' if probe_breakaway[index] else f'{name} —'
            for index, (name, value) in enumerate(zip(DZ_PROBE_WHEELS, probe_recommended))
        ) if probe_recommended else '尚无推荐值'
        step = self.step_id
        step_state = step['state'] if step else -1
        step_phase = step['phase'] if step else 0
        step_failure = step['failReason'] if step else 0
        step_failure_text = (STEP_ID_FAILURES[step_failure]
                             if 0 <= step_failure < len(STEP_ID_FAILURES) else '未知失败原因')
        step_phase_text = STEP_ID_PHASES[step_phase] if 0 <= step_phase < len(STEP_ID_PHASES) else ''
        model_text = ''
        if self.step_id_models:
            model_text = '\n'.join(
                (f"{channel.upper()}：K {model['K']:.4f} RPM/‰ · Kv {model.get('kv', 0.0):.3f} "
                 f"· 摩擦截距 {model.get('coulomb', 0.0):.1f}‰ ({model.get('coulomb_ratio', 0.0) * 100:.0f}%，仅诊断参考/未下发) "
                 f"· τ {model['tau']:.3f} s · L {model['L']:.3f} s · R² {model.get('r2', 0.0):.3f} "
                 f"· RMSE {model.get('rmse', 0.0):.2f} RPM · "
                 f"实测 {model.get('y0_cm_s', 0.0):.1f}~{model.get('y_inf_cm_s', 0.0):.1f} cm/s")
                + (f" · {model['fit_warning']}" if model.get('fit_warning') else '')
                + (f" · {model['coverage_warning']}" if model.get('coverage_warning') else '')
                for channel, model in self.step_id_models.items()
            )
        recommendation = self.step_id_style_results.get(self.pid_tune_style, {})
        recommendation_text = (
            f"Kp {recommendation['kp']:.3f} · Ki {recommendation['ki']:.3f} · Kd {recommendation['kd']:.3f}"
            if recommendation else ''
        )

        def closed_loop_text(channel):
            metrics = self.closed_loop_eval[channel]
            if not metrics:
                return '等待该轮最近一次闭环目标阶跃'
            rise = metrics['rise_time_s']
            settling = metrics['settling_time_s']
            error_rpm = metrics['steady_error_rpm']
            error_cm_s = metrics['steady_error_cm_s']
            return (f"上升 {rise:.3f} s · 超调 {metrics['overshoot_pct']:.1f}% · "
                    f"调节 {'未进入 ±5% 带' if settling is None else f'{settling:.3f} s'} · "
                    f"稳态误差 {'—' if error_rpm is None else f'{error_rpm:+.2f} RPM（{error_cm_s:+.2f} cm/s）'}")

        def pid_a_text(values):
            if not values or len(values) < 3:
                return '未记录'
            return '/'.join(f'{value / 1000:.2f}' for value in values[:3])

        closed_loop_history = [
            dict(
                channel=entry['channel'],
                targetRpm=entry['targetRpm'],
                pidA=pid_a_text(entry['pidA']),
                diagnosis=entry['metrics'].get('diagnosis', ''),
                riseText=f"{entry['metrics']['rise_time_ex_ramp_s']:.3f} s",
                settlingText=('—' if entry['metrics']['settling_time_ex_ramp_s'] is None
                              else f"{entry['metrics']['settling_time_ex_ramp_s']:.3f} s"),
            )
            for entry in self.closed_loop_history
        ]

        step_result_text = (
            f'辨识失败：{self.step_id_analysis_error}' if self.step_id_analysis_error else
            '左右轮 FOPDT 模型已完成' if self.step_id_models else
            '等待阶跃结束后的完整 MPID 采样' if step_state == 2 else ''
        )
        turn = self.turn_probe
        turn_state = turn['state'] if turn else -1
        turn_failure = turn['failReason'] if turn else 0
        turn_delta = turn['deltaYawCdeg'] if turn else None
        turn_invert = turn['headingInvert'] if turn else False
        turn_failure_text = (TURN_PROBE_FAILURES[turn_failure]
                             if 0 <= turn_failure < len(TURN_PROBE_FAILURES) else '未知失败原因')
        turn_delta_text = '—' if turn_delta is None else f'{turn_delta / 100:+.2f}°'
        odometry = self.odometry if self._odom_received_at is not None else {}
        motion = self.motion or {}
        motion_mode = motion.get('mode', 0)
        motion_state = motion.get('state', 0)
        motion_reason = motion.get('reason', 0)
        sequence = self.sequence or {}
        sequence_state = sequence.get('state', 0)
        sequence_reason = sequence.get('reason', 0)
        sequence_current = sequence.get('currentStep', 0)
        sequence_total = sequence.get('totalSteps', 0)
        sequence_mode = sequence.get('stepMode', 0)
        sequence_active = sequence_state == 1
        sequence_mode_text = (MOTION_MODES[sequence_mode]
                              if 0 <= sequence_mode < len(MOTION_MODES) else '未知步骤')
        if sequence_state == 1:
            sequence_progress_text = f'步骤 {sequence_current}/{sequence_total} · {sequence_mode_text}'
        elif sequence_state == 2:
            sequence_progress_text = f'已完成 {sequence_total} 步'
        elif sequence_state in (3, 4):
            sequence_progress_text = f'第 {sequence_current}/{sequence_total} 步 · {sequence_mode_text}'
        else:
            sequence_progress_text = '等待组合任务'
        sequence_reason_text = (MOTION_FAILURES[sequence_reason]
                                if 0 <= sequence_reason < len(MOTION_FAILURES) else '未知原因')
        track = self.track or {}
        track_active_count = track.get('activeCount')
        track_position = track.get('positionC')
        if track_active_count is None:
            track_pos_text = '等待灰度遥测'
        elif track_active_count == 0:
            track_pos_text = f'丢线 · 记忆 {track_position / 100:+.2f}'
        elif track_active_count >= 6:
            track_pos_text = f'路口 · {track_position / 100:+.2f}'
        else:
            direction = '偏左' if track_position < -50 else '偏右' if track_position > 50 else '居中'
            track_pos_text = f'{track_position / 100:+.2f} · {direction}'
        track_diff = track.get('diffCrpm')
        track_segment = track.get('segment')
        track_segment_text = (TRACK_SEGMENTS[track_segment]
                              if track_segment is not None and 0 <= track_segment < len(TRACK_SEGMENTS)
                              else '—')

        def motion_value_text(value):
            if value is None:
                return '—'
            if motion_mode == 4:
                return f'{value} ms'
            if motion_mode == 1:
                return f'{value / 10:+.1f} cm'
            if motion_mode == 3:
                return f'{value} 路口'
            if motion_mode == 5:
                return f'{value} mm'
            return f'{value / 100:+.2f}°'

        ball = self.ball or {}
        ball_valid = bool(ball.get('valid', False))
        ball_pos_cm = (ball['posMm'] / 10.0) if ball else None
        ball_target_cm = (ball['targetMm'] / 10.0) if ball else None
        ball_err_cm = ((ball['targetMm'] - ball['posMm']) / 10.0) if (ball and ball_valid) else None
        data = dict(received=self.received, lost=self.lost, invalid=self.invalid,
                    hasPlotData=bool(self.rows),
                    ballValid=ball_valid,
                    ballEnabled=bool(ball.get('enabled', False)),
                    ballPosCm=ball_pos_cm,
                    ballTargetCm=ball_target_cm,
                    ballErrorCm=ball_err_cm,
                    ballAngleDeg=ball.get('cmdDeg'),
                    ballFrames=ball.get('frames', 0),
                    boardDropped=str(self.stats[3]) if self.stats else '—', scale=self.scale,
                    headingMode=heading_mode,
                    headingState=HEADING[heading_mode] if heading_mode >= 0 else '等待航向状态',
                    headingLost=heading_mode == 3,
                    headingErrorCdeg=heading_error,
                    headingTrimCrpm=heading_trim,
                    headingSampleUs=self.heading['sampleUs'] if self.heading else None,
                    headingAdjustmentVisible=heading_adjustment_visible,
                    headingAdjustmentText=heading_adjustment_text,
                    odomFresh=self._odom_received_at is not None,
                    odomValid=bool(odometry.get('valid', False)),
                    odomXMm=odometry.get('xMm'), odomYMm=odometry.get('yMm'),
                    odomDistMm=odometry.get('distMm'), odomDistAMm=odometry.get('distAMm'),
                    odomDistBMm=odometry.get('distBMm'),
                    odomWheelDiffMm=(odometry['distAMm'] - odometry['distBMm']
                                     if odometry.get('distAMm') is not None and odometry.get('distBMm') is not None
                                     else None),
                    odomYawDeg=(odometry['yawCdeg'] / 100.0 if odometry else None),
                    motionActive=motion_state == 1,
                    motionMode=motion_mode,
                    motionModeText=(MOTION_MODES[motion_mode]
                                    if 0 <= motion_mode < len(MOTION_MODES) else '未知任务'),
                    motionState=motion_state,
                    motionStateText=(MOTION_STATES[motion_state]
                                     if 0 <= motion_state < len(MOTION_STATES) else '未知状态'),
                    motionReasonText=(MOTION_FAILURES[motion_reason]
                                      if 0 <= motion_reason < len(MOTION_FAILURES) else '未知原因'),
                    motionTargetText=motion_value_text(motion.get('target')),
                    motionProgressText=motion_value_text(motion.get('progress')),
                    motionErrorText=motion_value_text(motion.get('error')),
                    seqActive=sequence_active,
                    seqState=sequence_state,
                    seqStateText=(SEQUENCE_STATES[sequence_state]
                                  if 0 <= sequence_state < len(SEQUENCE_STATES) else '未知状态'),
                    seqProgressText=sequence_progress_text,
                    seqReasonText=sequence_reason_text,
                    trackBitsMask=track.get('bitsMask'),
                    trackPosText=track_pos_text,
                    trackDiffText='—' if track_diff is None else f'{track_diff / 100:+.2f} RPM',
                    trackLostMs=track.get('lostMs'),
                    trackJunctions=track.get('junctions'),
                    trackActiveCount=track_active_count,
                    trackSegment=track_segment,
                    trackSegmentText=track_segment_text,
                    probeState=probe_state,
                    probeStateText=(DZ_PROBE_STATES[probe_state]
                                    if 0 <= probe_state < len(DZ_PROBE_STATES) else '等待死区标定'),
                    probeStage=probe_stage,
                    probeStageText=probe_stage_text,
                    probeActive=probe_state == 1,
                    probeFailureText=probe_failure_text,
                    probeBreakaway=probe_breakaway,
                    probeRecommended=probe_recommended,
                    probeBreakawayText=probe_breakaway_text,
                    probeRecommendedText=probe_recommended_text,
                    probeFlippedMask=probe_flipped_mask,
                    probeFlippedText=probe_flipped_text,
                    probeDoneRevision=self.probe_done_revision,
                    turnProbeState=turn_state,
                    turnProbeStateText=(TURN_PROBE_STATES[turn_state]
                                        if 0 <= turn_state < len(TURN_PROBE_STATES)
                                        else '等待转向校准'),
                    turnProbeActive=turn_state == 1,
                    turnProbeFailureText=turn_failure_text,
                    turnProbeHeadingInvert=turn_invert,
                    turnProbeHeadingInvertText=('已反向' if turn_invert else '正常'),
                    turnProbeDeltaYawCdeg=turn_delta,
                    turnProbeDeltaText=turn_delta_text,
                    turnProbeDoneRevision=self.turn_probe_done_revision,
                    stepIdState=step_state,
                    stepIdStateText=(STEP_ID_STATES[step_state]
                                     if 0 <= step_state < len(STEP_ID_STATES) else '等待开环辨识'),
                    stepIdPhase=step_phase,
                    stepIdPhaseText=step_phase_text,
                    stepIdActive=step_state == 1,
                    stepIdFailureText=step_failure_text,
                    stepIdModels=self.step_id_models or {},
                    stepIdModelText=model_text,
                    stepIdResultText=step_result_text,
                    pidTuneStyle=self.pid_tune_style,
                    pidTuneStyleText=STYLE_NAMES[self.pid_tune_style],
                    pidTuneReady=bool(recommendation),
                    pidTuneApplicable=bool(recommendation.get('applicable', False)),
                    pidTuneRejectReasons=list(recommendation.get('reject_reasons', [])),
                    pidTuneRejectText=recommendation.get('reject_reason_text', ''),
                    pidTuneRecommendation=recommendation,
                    pidTuneRecommendationText=recommendation_text,
                    pidTuneWarningText=recommendation.get('warning', ''),
                    closedLoopReadyA=self.closed_loop_eval['a'] is not None,
                    closedLoopReadyB=self.closed_loop_eval['b'] is not None,
                    closedLoopTextA=closed_loop_text('a'),
                    closedLoopTextB=closed_loop_text('b'),
                    closedLoopHistory=closed_loop_history,
                    lastMoveReview=self.last_move_review)
        if not row:
            return dict(data, state='等待电机数据', encoder='—', fault='—', a='—', b='—',
                        targetA='—', targetB='—', dutyA='—', dutyB='—',
                        targetRpmA='—', targetRpmB='—', filteredRpmA='—', filteredRpmB='—',
                        dt='—', rate='0.0')
        times = self.host_times
        rate = (len(times)-1)/(times[-1]-times[0]) if times and times[-1] > times[0] else 0.
        fault, enc = row['fault'], row['enc']
        state = '等待新会话数据' if self.new_session else '运行' if row['run'] else '待机'
        return dict(data, state='数据已停止更新' if self.stale else state,
                    encoder=ENC[enc] if enc < len(ENC) else f'未知状态 {enc}',
                    fault=f'{fault} · ' + (FAULT[fault] if fault < len(FAULT) else '未知故障'),
                    a=f"{rpm_to_cm_s(row['filtered_a']):.2f}" if enc == 1 and not self.stale else '—',
                    b=f"{rpm_to_cm_s(row['filtered_b']):.2f}" if enc == 1 and not self.stale else '—',
                    targetA=f"{rpm_to_cm_s(row['target_a']):.2f}" if not self.stale else '—',
                    targetB=f"{rpm_to_cm_s(row['target_b']):.2f}" if not self.stale else '—',
                    dutyA=row['duty_a'] if not self.stale else '—',
                    dutyB=row['duty_b'] if not self.stale else '—',
                    targetRpmA=f"{row['target_a']:.1f}" if not self.stale else '—',
                    targetRpmB=f"{row['target_b']:.1f}" if not self.stale else '—',
                    filteredRpmA=f"{row['filtered_a']:.1f}" if enc == 1 and not self.stale else '—',
                    filteredRpmB=f"{row['filtered_b']:.1f}" if enc == 1 and not self.stale else '—',
                    dt=str(row['dt_us']), rate=f'{rate if not self.stale else 0.:.1f}')

    @Property('QVariantMap', notify=plotDataChanged)
    def plotData(self):
        return self._plot

    @Property('QVariantMap', notify=plotDataChanged)
    def pwmPlotData(self):
        return self._pwm_plot

    @Property('QVariantMap', notify=plotDataChanged)
    def plotAxes(self):
        return {key: self._plot[key] for key in ('xStart', 'xEnd', 'yMin', 'yMax', 'notice', 'lanes')}

    @Property('QVariantMap', notify=plotDataChanged)
    def pwmPlotAxes(self):
        return {key: self._pwm_plot[key] for key in ('xStart', 'xEnd', 'yMin', 'yMax', 'notice', 'lanes')}

    @Property(str, notify=plotRateChanged)
    def plotRate(self):
        return self._plot_rate

    def record_plot_paint(self) -> None:
        self._plot_ticks += 1

    @Slot()
    def refreshPlotRate(self) -> None:
        now = time.monotonic()
        elapsed = now - self._plot_rate_started
        if elapsed >= 1.0:
            rate = f'{self._plot_ticks / elapsed:.1f}'
            self._plot_ticks = 0
            self._plot_rate_started = now
            if rate != self._plot_rate:
                self._plot_rate = rate
                self.plotRateChanged.emit()

    @Property(bool, notify=changed)
    def frozen(self):
        return self._frozen_rows is not None

    @Slot()
    def toggleFreeze(self):
        self._frozen_rows = tuple(self.rows) if not self.frozen else None
        self._frozen_heading_history = (tuple(self.heading_history)
                                        if self._frozen_rows is not None else None)
        self.plot_key = None
        self.changed.emit()

    @Slot(float, str, str, result=str)
    def inspectPlot(self, ratio, channel, mode='PID 对照'):
        if mode == '航向偏差':
            if not 0 <= ratio <= 1:
                return ''
            start, end = self._plot['xStart'], self._plot['xEnd']
            seconds = start + (end - start) * ratio
            heading_rows = (self._frozen_heading_history if self.frozen
                            else self.heading_history)
            samples = sorted(heading_rows, key=itemgetter('seconds'))
            if not samples:
                return '等待 MHD 航向保持遥测'
            index = bisect_left(samples, seconds, key=lambda sample: sample['seconds'])
            candidates = samples[max(0, index - 1):index + 1]
            heading = min(candidates, key=lambda sample: abs(sample['seconds'] - seconds))
            if abs(heading['seconds'] - seconds) > .1 or heading['mode'] not in (1, 3):
                return '此时刻无有效航向保持采样'
            return (f"{heading['seconds']:.3f} s · {HEADING[heading['mode']]} · "
                    f"偏差 {heading['errorCdeg'] / 100:+.2f}° · "
                    f"纠偏 {rpm_to_cm_s(heading['trimCrpm'] / 100):+.2f} cm/s")
        rows = self._display_rows
        if not rows or not 0 <= ratio <= 1 or channel not in ('a', 'b', 'ab'):
            return ''
        start, end = self._plot['xStart'], self._plot['xEnd']
        seconds = start + (end - start) * ratio
        index = bisect_left(rows, seconds, key=lambda row: row['seconds'])
        candidates = rows[max(0, index-1):index+1]
        row = min(candidates, key=lambda sample: abs(sample['seconds'] - seconds))
        if abs(row['seconds'] - seconds) > .05:
            return '此时刻无电机采样'
        if mode == 'PWM':
            return (f"{row['seconds']:.3f} s · A 路 PWM {row['duty_a']} ‰"
                    f"   B 路 PWM {row['duty_b']} ‰")
        if mode == '目标差值':
            if row['enc'] != 1:
                return f"{row['seconds']:.3f} s · A / B 目标差值 —（编码器反馈无效）"
            error_a = rpm_to_cm_s(row['target_a'] - row['filtered_a'])
            error_b = rpm_to_cm_s(row['target_b'] - row['filtered_b'])
            return (f"{row['seconds']:.3f} s · A 路目标差值 {error_a:.2f} cm/s"
                    f"   B 路目标差值 {error_b:.2f} cm/s")
        if mode == '双轮对比':
            if row['enc'] != 1:
                return f"{row['seconds']:.3f} s · A / B 速度 —（编码器反馈无效）"
            speed_a = rpm_to_cm_s(row['filtered_a'])
            speed_b = rpm_to_cm_s(row['filtered_b'])
            target = rpm_to_cm_s((row['target_a'] + row['target_b']) / 2)
            return (f"{row['seconds']:.3f} s · A {speed_a:.2f} cm/s · B {speed_b:.2f} cm/s · "
                    f"差值 {speed_a - speed_b:+.2f} cm/s · 目标 {target:.2f} cm/s")
        if channel == 'ab' and mode in ('速度', 'PID 对照'):
            feedback_a = f"{rpm_to_cm_s(row['filtered_a']):.2f}" if row['enc'] == 1 else '—'
            feedback_b = f"{rpm_to_cm_s(row['filtered_b']):.2f}" if row['enc'] == 1 else '—'
            return (f"{row['seconds']:.3f} s · A 目标 {rpm_to_cm_s(row['target_a']):.2f} / "
                    f"反馈 {feedback_a} / PWM {row['duty_a']} ‰   "
                    f"B 目标 {rpm_to_cm_s(row['target_b']):.2f} / "
                    f"反馈 {feedback_b} / PWM {row['duty_b']} ‰")
        if channel == 'ab':
            return ''
        target = rpm_to_cm_s(row[f'target_{channel}'])
        feedback = f"{rpm_to_cm_s(row[f'filtered_{channel}']):.2f}" if row['enc'] == 1 else '—'
        return (f"{row['seconds']:.3f} s · {channel.upper()} 路   最终目标 {target:.2f} cm/s"
                f"   滤波反馈 {feedback} cm/s   PWM {row[f'duty_{channel}']} ‰")

    @Slot(float, float, str, str, bool)
    @Slot(float, float, str, str, bool, str)
    def refreshPlot(self, pixels, duration, channel, mode, raw, axis_scale='自动'):
        if self._expire_feedback(time.monotonic()):
            self.changed.emit()
        rows = self._frozen_rows if self.frozen else self.rows
        duration = max(0.2, duration)
        pixels = min(MAX_PLOT_BUCKETS, max(1, int(pixels)))
        heading_rows = (self._frozen_heading_history if self.frozen
                        else self.heading_history)
        plot_key = (len(rows) if self.frozen else self.received, pixels, duration,
                    channel, mode, raw, axis_scale, len(heading_rows),
                    self.heading.get('sequence') if self.heading else None)
        if self.plot_key == plot_key:
            return
        self.plot_key = plot_key
        end = max(duration, rows[-1]['seconds'] if rows else 0.)
        start = end - duration
        visible = []
        for row in reversed(rows):
            if row['seconds'] < start:
                break
            visible.append(row)
        visible.reverse()
        self._display_rows = visible
        heading_visible = sorted((sample for sample in heading_rows
                                  if start <= sample['seconds'] <= end),
                                 key=itemgetter('seconds'))
        span = duration / pixels
        if mode == '航向偏差':
            self._plot = self._build_heading_plot(heading_visible, start, end, span)
        else:
            self._plot = self._build_plot(self._plot_buckets, visible, start, end,
                                          span, channel, mode, raw, axis_scale)
        if mode == 'PID 对照':
            self._pwm_plot = self._build_plot(self._pwm_buckets, visible, start, end, span, channel, 'PWM', False)
        self.plotDataChanged.emit()

    def _build_heading_plot(self, visible, start, end, span):
        keys = ['heading_error', 'heading_trim']

        def plot_value(row, key):
            if row['mode'] not in (1, 3):
                return None
            if key == 'heading_error':
                return row['errorCdeg'] / 100.0
            return rpm_to_cm_s(row['trimCrpm'] / 100.0)

        curves = self._plot_buckets.curves(visible, span, tuple(keys), plot_value,
                                           view_options=('heading',))
        lanes = []
        for key, label in (('heading_error', '航向偏差'), ('heading_trim', '纠偏 cm/s')):
            values = [value for segment in curves[key] for _, value in segment]
            extent = max((abs(value) for value in values), default=1.0)
            extent = max(0.1, extent * 1.15)
            lanes.append(dict(channel=key, yMin=-extent, yMax=extent))
        has_data = any(any(segment for segment in series) for series in curves.values())
        return dict(xStart=start, xEnd=end, yMin=-1., yMax=1., seriesOrder=keys,
                    curves=curves, lanes=lanes,
                    notice='等待 MHD 航向保持遥测' if not has_data else '')

    def _build_plot(self, buckets, visible, start, end, span, channel, mode, raw,
                    axis_scale='自动'):
        lanes = []
        if mode == '双轮对比':
            keys = ['filtered_a', 'filtered_b', 'target_avg']
        elif mode in ('速度', 'PID 对照') and channel == 'ab':
            keys = ['filtered_a', 'filtered_b', 'target_a', 'target_b']
            if raw:
                keys.extend(('raw_a', 'raw_b'))
        elif mode in ('速度', 'PID 对照'):
            keys = [f'target_{channel}', f'filtered_{channel}']
            if raw:
                keys.append(f'raw_{channel}')
        else:
            prefix = 'duty' if mode == 'PWM' else 'error'
            keys = [f'{prefix}_a', f'{prefix}_b']

        def plot_value(row: dict, key: str) -> float | None:
            if row['enc'] != 1 and key.startswith(('raw_', 'filtered_', 'error_')):
                return None
            if key == 'target_avg':
                value = (row['target_a'] + row['target_b']) / 2
            elif key.startswith('error_'):
                axis = key[-1]
                value = row[f'target_{axis}'] - row[f'filtered_{axis}']
            else:
                value = row[key]
            return value if mode == 'PWM' else rpm_to_cm_s(value)

        curves = buckets.curves(visible, span, tuple(keys), plot_value, view_options=(mode,))
        has_curve_data = any(any(segment for segment in series) for series in curves.values())
        # 每个桶保留极值，纵轴继续覆盖零点。
        values = [0.0]
        values.extend(value for segments in curves.values() for segment in segments for _, value in segment)
        low, high = min(values), max(values)
        padding = max(1., (high-low)*0.1)
        scale = {'±20': 20., '±50': 50., '±100': 100., '±200': 200.}.get(axis_scale)
        if scale is not None and mode in ('速度', 'PID 对照', '双轮对比', '目标差值'):
            low, high = -scale, scale
        return dict(xStart=start, xEnd=end, yMin=low-padding if scale is None else low,
                    yMax=high+padding if scale is None else high, lanes=lanes,
                    seriesOrder=keys, curves=curves,
                    notice=('等待 MPID v1 遥测' if not self.received else
                            '当前时间窗无 MPID v1 遥测' if not visible else
                            '当前 MPID v1 遥测无可绘制数据') if not has_curve_data else '')

    @Slot(QUrl)
    def exportCsv(self, url):
        rows = self._frozen_rows if self.frozen else self.rows
        if not rows:
            self.exportMessage.emit('没有可导出的电机数据')
            return
        try:
            with open(url.toLocalFile(), 'w', encoding='utf-8-sig', newline='') as stream:
                writer = csv.DictWriter(stream, ('seconds', *FIELDS, 'heading_mode',
                                                 'heading_error_cdeg', 'heading_trim_crpm',
                                                 'break_before'))
                writer.writeheader()
                writer.writerows(rows)
        except OSError as exc:
            self.exportMessage.emit(f'导出失败：{exc}')
        else:
            self.exportMessage.emit('已导出电机采样 CSV')
