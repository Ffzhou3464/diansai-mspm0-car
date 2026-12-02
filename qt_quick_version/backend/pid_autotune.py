"""Offline FOPDT identification, IMC PI tuning, and closed-loop step metrics."""

from dataclasses import dataclass
from math import isfinite
from statistics import fmean

from backend.wheel_speed import rpm_to_cm_s

MASK = 0xFFFFFFFF
HALF = 0x80000000
STEP_RESPONSE_END_S = 0.8
STEADY_WINDOW_S = 0.2


@dataclass(frozen=True)
class FopdtModel:
    channel: str
    K: float
    tau: float
    L: float
    y0: float
    y_inf: float
    low_duty: int
    high_duty: int


STYLE_NAMES = {
    'conservative': '保守',
    'balanced': '均衡',
    'aggressive': '灵敏',
}


def _channel_key(channel):
    channel = str(channel).lower()
    if channel not in ('a', 'b'):
        raise ValueError('通道必须是 a 或 b')
    return channel


def _relative_us(timestamp, reference):
    timestamp = int(timestamp)
    reference = int(reference)
    if not 0 <= timestamp <= MASK or not 0 <= reference <= MASK:
        raise ValueError('时间戳必须是 uint32')
    forward = (timestamp - reference) & MASK
    if forward < HALF:
        return forward
    return -((reference - timestamp) & MASK)


def _valid_sample_value(sample, key):
    if sample.get('enc', 1) != 1:
        return None
    try:
        value = float(sample[key])
    except (KeyError, TypeError, ValueError):
        return None
    return value if isfinite(value) else None


def _crossing_time(points, threshold):
    for (t0, y0), (t1, y1) in zip(points, points[1:]):
        if y0 < threshold <= y1 and y1 != y0:
            ratio = (threshold - y0) / (y1 - y0)
            return t0 + ratio * (t1 - t0)
    raise ValueError('采样没有越过所需响应阈值')


def identify_fopdt(samples, step_t_us, low_duty, high_duty, channel):
    """Fit a first-order-plus-dead-time model from a recorded open-loop step.

    Samples are MPID dictionaries. The filtered RPM fields are used so the fitted
    model includes the firmware's feedback filter delay.
    """
    channel = _channel_key(channel)
    low_duty, high_duty = int(low_duty), int(high_duty)
    if not 0 <= low_duty < high_duty <= 400:
        raise ValueError('开环阶跃占空比范围无效')
    delta_u = high_duty - low_duty
    rpm_key = f'filtered_{channel}'
    points = []
    for sample in samples:
        try:
            relative_s = _relative_us(sample['t_us'], step_t_us) / 1_000_000.0
        except (KeyError, TypeError, ValueError):
            continue
        value = _valid_sample_value(sample, rpm_key)
        if value is not None:
            points.append((relative_s, value))
    points.sort(key=lambda point: point[0])

    baseline = [value for t, value in points if -0.150 <= t < 0.0]
    response_points = [(t, value) for t, value in points
                       if 0.0 <= t <= STEP_RESPONSE_END_S]
    max_t = max((t for t, _ in response_points), default=0.0)
    end_t = min(STEP_RESPONSE_END_S, max_t)
    if end_t < 0.45:
        raise ValueError('阶跃后有效响应不足 450 ms')
    steady_start = end_t - STEADY_WINDOW_S
    steady = [value for t, value in response_points
              if steady_start - 1e-9 <= t <= end_t + 1e-9]
    if len(baseline) < 5:
        raise ValueError('阶跃前有效基线样本不足 150 ms')
    if len(steady) < 5:
        raise ValueError('阶跃后稳态样本不足最后 200 ms')
    y0, y_inf = fmean(baseline), fmean(steady)
    delta_y = y_inf - y0
    if delta_y < 5.0:
        raise ValueError(f'稳态转速变化不足 5 RPM（当前 {delta_y:.2f} RPM）')

    response = [(0.0, y0)]
    response.extend(response_points)
    response.sort(key=lambda point: point[0])
    t28 = _crossing_time(response, y0 + 0.283 * delta_y)
    t63 = _crossing_time(response, y0 + 0.632 * delta_y)
    tau = max(0.02, 1.5 * (t63 - t28))
    delay = max(0.01, t63 - tau)
    return FopdtModel(
        channel=channel,
        K=delta_y / delta_u,
        tau=tau,
        L=delay,
        y0=y0,
        y_inf=y_inf,
        low_duty=low_duty,
        high_duty=high_duty,
    )


def _lambda(model, style):
    if style == 'conservative':
        return max(1.2 * model.tau, 3.0 * model.L)
    if style == 'balanced':
        return max(0.8 * model.tau, 2.5 * model.L)
    if style == 'aggressive':
        return max(0.5 * model.tau, 2.0 * model.L)
    raise ValueError(f'未知整定风格：{style}')


def _bounded(value, low, high):
    return round(min(high, max(low, value)), 3)


def compute_imc_pi(model_a, model_b, style='balanced'):
    """Calculate per-wheel IMC PI gains and merge them conservatively."""
    if style not in STYLE_NAMES:
        raise ValueError(f'未知整定风格：{style}')
    if model_a.K <= 0.0 or model_b.K <= 0.0:
        raise ValueError('FOPDT 增益必须为正')

    values = {}
    for channel, model in (('a', model_a), ('b', model_b)):
        lam = _lambda(model, style)
        denominator = model.K * (lam + model.L)
        kp = model.tau / denominator
        ki = 1.0 / denominator
        values[f'lambda_{channel}'] = lam
        values[f'kp_{channel}'] = kp
        values[f'ki_{channel}'] = ki

    mean_gain = (model_a.K + model_b.K) / 2.0
    warning = ''
    if abs(model_a.K - model_b.K) / mean_gain > 0.25:
        warning = '左右轮增益差异超过 25%，请检查机械阻力、轮胎接触和编码器方向。'
    values.update(
        style=style,
        kp=_bounded(min(values['kp_a'], values['kp_b']), 0.001, 20.0),
        ki=_bounded(min(values['ki_a'], values['ki_b']), 0.0, 50.0),
        kd=0.0,
        warning=warning,
    )
    for key in ('kp_a', 'ki_a', 'kp_b', 'ki_b'):
        values[key] = round(values[key], 6)
    return values


def _ordered_valid_rows(samples, channel):
    channel = _channel_key(channel)
    rpm_key, target_key = f'filtered_{channel}', f'target_{channel}'
    rows = []
    elapsed_us = 0
    previous_us = None
    for sample in samples:
        try:
            timestamp = int(sample['t_us'])
            target = float(sample[target_key])
            run = int(sample.get('run', 1))
        except (KeyError, TypeError, ValueError):
            continue
        value = _valid_sample_value(sample, rpm_key)
        if value is None or not isfinite(target):
            continue
        if sample.get('break_before'):
            rows.clear()
            elapsed_us = 0
            previous_us = None
        if previous_us is not None:
            delta = (timestamp - previous_us) & MASK
            if delta == 0 or delta >= HALF:
                continue
            elapsed_us += delta
        rows.append((elapsed_us / 1_000_000.0, target, value, run))
        previous_us = timestamp
    return rows


def _crossing_progress(points, level):
    return _crossing_time(points, level)


def evaluate_closed_loop_step(samples, target_rpm, channel):
    """Return standard tracking metrics for the most recent target step."""
    channel = _channel_key(channel)
    try:
        target_rpm = float(target_rpm)
    except (TypeError, ValueError) as exc:
        raise ValueError('目标转速无效') from exc
    if not isfinite(target_rpm):
        raise ValueError('目标转速无效')
    rows = _ordered_valid_rows(samples, channel)
    target_step_index = None
    for index in range(1, len(rows)):
        _, current_target, _, current_run = rows[index]
        _, previous_target, _, previous_run = rows[index - 1]
        target_changed = (abs(current_target - target_rpm) <= 0.005
                          and abs(previous_target - target_rpm) > 0.005)
        started_at_target = (previous_run == 0 and current_run == 1
                             and abs(current_target - target_rpm) <= 0.005)
        if target_changed or started_at_target:
            target_step_index = index
    if target_step_index is None:
        raise ValueError('没有找到最近一次目标转速阶跃')

    start_time, _, y_start, _ = rows[target_step_index]
    y_before = rows[target_step_index - 1][2]
    delta = target_rpm - y_before
    if abs(delta) < 0.1:
        raise ValueError('闭环阶跃幅度过小')
    response = [(0.0, 0.0)]
    post = []
    for timestamp, target, value, _ in rows[target_step_index:]:
        if abs(target - target_rpm) > 0.005:
            continue
        relative = timestamp - start_time
        progress = (value - y_before) / delta
        response.append((relative, progress))
        post.append((relative, value))
    response.sort(key=lambda point: point[0])
    t10 = _crossing_progress(response, 0.10)
    t90 = _crossing_progress(response, 0.90)
    overshoot = max(0.0, (max(value for _, value in response) - 1.0) * 100.0)
    tolerance = 0.05 * abs(delta)
    settling = None
    for candidate_index, (relative, _) in enumerate(post):
        if all(abs(value - target_rpm) <= tolerance for _, value in post[candidate_index:]):
            settling = relative
            break
    if post:
        steady_start = post[-1][0] - STEADY_WINDOW_S
        steady_values = [value for relative, value in post if relative >= steady_start]
        steady_error = target_rpm - fmean(steady_values)
    else:
        steady_error = None
    return {
        'channel': channel,
        'target_rpm': target_rpm,
        'rise_time_s': max(0.0, t90 - t10),
        'overshoot_pct': overshoot,
        'settling_time_s': settling,
        'steady_error_rpm': steady_error,
        'steady_error_cm_s': rpm_to_cm_s(steady_error) if steady_error is not None else None,
        'sample_count': len(post),
        'start_rpm': y_start,
    }
