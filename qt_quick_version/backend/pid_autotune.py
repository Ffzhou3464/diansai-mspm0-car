"""Offline FOPDT identification, SIMC PI tuning, and closed-loop step metrics."""

from dataclasses import dataclass, field
from math import exp, isfinite, sqrt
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
    kv: float = field(default=0.0)
    r2: float = field(default=0.0)
    rmse: float = field(default=0.0)
    y0_cm_s: float = field(default=0.0)
    y_inf_cm_s: float = field(default=0.0)
    fit_warning: str = field(default='')
    coverage_warning: str = field(default='')
    outlier_count: int = field(default=0)
    sample_count: int = field(default=0)
    max_gap_s: float = field(default=0.0)
    coulomb: float = field(default=0.0)
    coulomb_ratio: float = field(default=0.0)


STYLE_NAMES = {
    'balanced': '均衡',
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


def _solve3(matrix, vector):
    """Solve a 3x3 linear system with partial pivoting (no external deps)."""
    rows = [list(matrix[i]) + [vector[i]] for i in range(3)]
    for column in range(3):
        pivot = max(range(column, 3), key=lambda row: abs(rows[row][column]))
        if abs(rows[pivot][column]) < 1e-18:
            return None
        rows[column], rows[pivot] = rows[pivot], rows[column]
        divisor = rows[column][column]
        for index in range(column, 4):
            rows[column][index] /= divisor
        for row in range(3):
            if row == column:
                continue
            factor = rows[row][column]
            for index in range(column, 4):
                rows[row][index] -= factor * rows[column][index]
    return [rows[row][3] for row in range(3)]


def _fopdt_response(t, y0, K, tau, L, delta_u):
    if t <= L:
        return y0
    return y0 + K * delta_u * (1.0 - exp(-min(60.0, (t - L) / tau)))


def _fit_fopdt_lm(points, y0, delta_u, init_params, weights=None):
    """Weighted Levenberg-Marquardt fit of (K, tau, L) with piecewise analytic Jacobian."""
    params = [max(init_params[0], 1e-4), max(init_params[1], 0.02), max(init_params[2], 0.0)]
    damping = 1e-3
    if weights is None:
        weights = [1.0] * len(points)

    def weighted_sse(current):
        total = 0.0
        for (t, value), w in zip(points, weights):
            residual = _fopdt_response(t, y0, current[0], current[1], current[2], delta_u) - value
            total += w * residual * residual
        return total

    best = weighted_sse(params)
    for _ in range(80):
        normal = [[0.0] * 3 for _ in range(3)]
        gradient = [0.0] * 3
        K, tau, L = params
        for (t, value), w in zip(points, weights):
            prediction = _fopdt_response(t, y0, K, tau, L, delta_u)
            error = prediction - value
            if t <= L:
                row = (0.0, 0.0, 0.0)
            else:
                dt = t - L
                e = exp(-min(60.0, dt / tau))
                row = (
                    delta_u * (1.0 - e),
                    -K * delta_u * e * dt / (tau * tau),
                    -K * delta_u * e / tau,
                )
            for i in range(3):
                gradient[i] -= w * row[i] * error
                for j in range(3):
                    normal[i][j] += w * row[i] * row[j]
        for i in range(3):
            normal[i][i] += damping * max(normal[i][i], 1e-6)
        delta = _solve3(normal, gradient)
        if delta is None:
            break
        candidate = [
            params[0] + delta[0],
            params[1] + delta[1],
            params[2] + delta[2],
        ]
        if not (0.0 < candidate[0] < 10.0 and 0.01 <= candidate[1] <= 10.0
                and 0.0 <= candidate[2] <= STEP_RESPONSE_END_S):
            damping *= 10.0
            continue
        candidate_sse = weighted_sse(candidate)
        if candidate_sse < best:
            params, best = candidate, candidate_sse
            damping = max(damping / 4.0, 1e-12)
        else:
            damping *= 10.0
        if damping > 1e8:
            break
    return params, best


def _fit_fopdt(points, y0, delta_u, initial_K, initial_tau, initial_L):
    """Coarse L grid search + Huber IRLS LM fit of (K, tau, L)."""
    best_L = max(0.0, initial_L)
    best_grid_sse = float('inf')
    k0 = max(initial_K, 1e-4)
    tau0 = max(initial_tau, 0.02)
    candidates_L = [best_L] + [i * 0.01 for i in range(16)]
    for cand_L in candidates_L:
        total = 0.0
        for t, value in points:
            r = _fopdt_response(t, y0, k0, tau0, cand_L, delta_u) - value
            total += r * r
        if total < best_grid_sse:
            best_grid_sse = total
            best_L = cand_L

    params, _ = _fit_fopdt_lm(points, y0, delta_u, (k0, tau0, best_L))
    residuals = [
        abs(_fopdt_response(t, y0, params[0], params[1], params[2], delta_u) - value)
        for t, value in points
    ]
    rmse = sqrt(fmean(r * r for r in residuals)) if residuals else 0.0
    threshold = max(1.5, 2.0 * rmse)
    weights = [1.0 if r <= threshold else threshold / r for r in residuals]
    outlier_count = sum(1 for w in weights if w < 1.0)
    if outlier_count > 0:
        params, _ = _fit_fopdt_lm(points, y0, delta_u, params, weights=weights)

    unweighted_sse = sum(
        (_fopdt_response(t, y0, params[0], params[1], params[2], delta_u) - value) ** 2
        for t, value in points
    )
    return params, unweighted_sse, outlier_count


def identify_fopdt(samples, step_t_us, low_duty, high_duty, channel, deadzone_permille=None):
    """Fit a first-order-plus-dead-time model from a recorded open-loop step.

    Samples are MPID dictionaries. The filtered RPM fields are used so the fitted
    model includes the firmware's feedback filter delay.
    """
    channel = _channel_key(channel)
    low_duty, high_duty = int(low_duty), int(high_duty)
    if not 0 <= low_duty < high_duty <= 600:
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
    sample_count = len(response_points)
    max_gap_s = max((t1 - t0 for (t0, _), (t1, _) in zip(response, response[1:])), default=0.0)
    t28 = _crossing_time(response, y0 + 0.283 * delta_y)
    t63 = _crossing_time(response, y0 + 0.632 * delta_y)
    initial_tau = max(0.02, 1.5 * (t63 - t28))
    initial_L = max(0.01, t63 - initial_tau)

    # 两点法提供初值，随后用全段阶跃点做 (K, tau, L) 非线性最小二乘。
    fitted, error, outlier_count = _fit_fopdt(response, y0, delta_u,
                                              delta_y / delta_u, initial_tau, initial_L)
    K, tau, delay = fitted
    mean_y = fmean(value for _, value in response)
    sst = sum((value - mean_y) ** 2 for _, value in response)
    r2 = 1.0 - error / sst if sst > 0.0 else 0.0
    rmse = sqrt(error / len(response))
    y0_cm_s, y_inf_cm_s = rpm_to_cm_s(y0), rpm_to_cm_s(y_inf)
    fit_warning = (f'FOPDT 拟合 R²={r2:.3f} < 0.90，阶跃数据可能含扰动或饱和，请复测'
                   if r2 < 0.90 else '')
    coverage_warning = ''
    if y_inf_cm_s < 20.0 or y0_cm_s > 40.0:
        coverage_warning = ('实测转速区间 '
                            f'{min(y0_cm_s, y_inf_cm_s):.1f}~{max(y0_cm_s, y_inf_cm_s):.1f} cm/s '
                            '未覆盖 20~40 cm/s 巡航工作段，建议在该工作段复测')
    elif y0_cm_s > 20.0 or y_inf_cm_s < 40.0:
        coverage_warning = ('实测转速区间 '
                            f'{min(y0_cm_s, y_inf_cm_s):.1f}~{max(y0_cm_s, y_inf_cm_s):.1f} cm/s '
                            '未完整覆盖 20~40 cm/s 巡航工作段')
    kv = 1.0 / K
    coulomb_raw = low_duty - kv * y0
    if deadzone_permille is not None and float(deadzone_permille) > 0.0:
        dz = float(deadzone_permille)
        coulomb = max(0.0, min(0.9 * dz, coulomb_raw))
        coulomb_ratio = coulomb / dz
    else:
        coulomb = max(0.0, coulomb_raw)
        coulomb_ratio = 0.0
    return FopdtModel(
        channel=channel,
        K=K,
        tau=tau,
        L=delay,
        y0=y0,
        y_inf=y_inf,
        low_duty=low_duty,
        high_duty=high_duty,
        kv=kv,
        r2=r2,
        rmse=rmse,
        y0_cm_s=y0_cm_s,
        y_inf_cm_s=y_inf_cm_s,
        fit_warning=fit_warning,
        coverage_warning=coverage_warning,
        outlier_count=outlier_count,
        sample_count=sample_count,
        max_gap_s=max_gap_s,
        coulomb=coulomb,
        coulomb_ratio=coulomb_ratio,
    )


def _lambda(model, style):
    if style == 'balanced':
        return max(0.08, 2.0 * model.L, 0.25 * model.tau)
    raise ValueError(f'仅支持 balanced 整定档位，收到：{style}')


def _bounded(value, low, high):
    return round(min(high, max(low, value)), 3)


def compute_imc_pi(model_a, model_b, style='balanced'):
    """Calculate per-wheel SIMC PI gains (balanced only) with hard quality gates."""
    if style != 'balanced':
        raise ValueError(f'仅支持 balanced 整定档位，收到：{style}')
    if model_a.K <= 0.0 or model_b.K <= 0.0:
        raise ValueError('FOPDT 增益必须为正')

    values = {}
    for channel, model in (('a', model_a), ('b', model_b)):
        lam = _lambda(model, style)
        denominator = model.K * (lam + model.L)
        kp = model.tau / denominator
        # SIMC: Ti = max(0.12, min(tau, 4(lambda + L)))，防止低 tau 时 Ki 过激。
        ti_simc = 4.0 * (lam + model.L)
        if ti_simc < model.tau:
            ti = ti_simc
            ti_mode = '4(lam+L)'
        else:
            ti = model.tau
            ti_mode = 'tau'
        if ti < 0.12:
            ti = 0.12
            ti_mode = 'min0.12'
        values[f'lambda_{channel}'] = lam
        values[f'ti_{channel}'] = ti
        values[f'ti_mode_{channel}'] = ti_mode
        values[f'kp_{channel}'] = kp
        values[f'ki_{channel}'] = kp / ti

    reject_reasons = []
    coverage_notes = []
    for label, model in (('左轮', model_a), ('右轮', model_b)):
        if model.r2 < 0.90:
            reject_reasons.append(f'{label} R²={model.r2:.3f} < 0.90')
        delta_y = abs(model.y_inf - model.y0)
        rmse_limit = max(2.0, 0.04 * delta_y)
        if model.rmse > rmse_limit:
            reject_reasons.append(f'{label} RMSE={model.rmse:.2f} > {rmse_limit:.2f} RPM')
        low_cm = min(model.y0_cm_s, model.y_inf_cm_s)
        high_cm = max(model.y0_cm_s, model.y_inf_cm_s)
        if model.y0_cm_s != 0.0 or model.y_inf_cm_s != 0.0:
            span_cm = high_cm - low_cm
            if span_cm < 13.0 or high_cm < 25.0:
                reject_reasons.append(f'{label} 跨度或上限不足（实测 {low_cm:.1f}~{high_cm:.1f} cm/s，需跨度>=13且上限>=25 cm/s）')
            elif high_cm < 40.0:
                coverage_notes.append(f'{label} 未达 40 cm/s（实测 {low_cm:.1f}~{high_cm:.1f} cm/s）')
        if model.sample_count < 35:
            reject_reasons.append(f'{label} 响应段样本 {model.sample_count} < 35')
        if model.max_gap_s > 0.055:
            reject_reasons.append(f'{label} 最大时间间隙 {model.max_gap_s * 1000.0:.1f} ms > 55 ms')
        if not (0.015 <= model.tau <= 0.6):
            reject_reasons.append(f'{label} τ={model.tau:.3f} s 超出 [0.015, 0.6] s')
        if not (0.0 <= model.L <= 0.08):
            reject_reasons.append(f'{label} L={model.L:.3f} s 超出 [0.0, 0.08] s')

    tau_min = min(model_a.tau, model_b.tau)
    tau_max = max(model_a.tau, model_b.tau)
    if tau_min > 0.0 and tau_max / tau_min > 2.5:
        reject_reasons.append(f'左右轮 τ 比值 {tau_max / tau_min:.2f} > 2.5')

    mean_gain = (model_a.K + model_b.K) / 2.0
    k_diff_ratio = abs(model_a.K - model_b.K) / mean_gain
    if k_diff_ratio > 0.25:
        reject_reasons.append(f'左右轮 K 差异 {k_diff_ratio * 100.0:.1f}% > 25%')
    raw_kp = min(values['kp_a'], values['kp_b'])
    max_ti = max(values['ti_a'], values['ti_b'])
    raw_ki = raw_kp / max_ti
    if raw_kp >= 20.0:
        reject_reasons.append('Kp 触及限幅 20.0')
    if raw_ki >= 50.0:
        reject_reasons.append('Ki 触及限幅 50.0')
    warn_parts = list(reject_reasons) + coverage_notes
    warning = '；'.join(warn_parts) + '。' if warn_parts else ''
    values.update(
        style=style,
        method='SIMC',
        ti_mode=(values['ti_mode_a'] if values['ti_mode_a'] == values['ti_mode_b']
                 else f"{values['ti_mode_a']}/{values['ti_mode_b']}"),
        pwm_rise_limit=2000.0,
        feedforward_assumed=True,
        kp=_bounded(raw_kp, 0.001, 20.0),
        ki=_bounded(raw_ki, 0.0, 50.0),
        kd=0.0,
        warning=warning,
        applicable=not bool(reject_reasons),
        reject_reasons=reject_reasons,
        reject_reason_text='；'.join(reject_reasons),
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
    # 固件斜坡的保守下限：升速 120 RPM/s、降速 180 RPM/s。
    accelerating = abs(target_rpm) > abs(y_before)
    ramp_time_s = abs(delta) / (120.0 if accelerating else 180.0)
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
    rise_time = max(0.0, t90 - t10)
    net_rise = max(0.0, rise_time - ramp_time_s)
    net_settling = None if settling is None else max(0.0, settling - ramp_time_s)
    steady_cm_s = rpm_to_cm_s(steady_error) if steady_error is not None else None
    diagnosis = (
        f"{'升速' if accelerating else '降速'} {abs(delta):.1f} RPM · "
        f"固件斜坡下限 {ramp_time_s:.3f} s · 净上升 {net_rise:.3f} s · "
        f"净调节 {'未进入 ±5% 带' if net_settling is None else f'{net_settling:.3f} s'} · "
        f"超调 {overshoot:.1f}% · 稳态误差 "
        f"{'—' if steady_cm_s is None else f'{steady_cm_s:+.2f} cm/s'}"
    )
    advice_items = []
    if overshoot > 15.0:
        advice_items.append('超调超过 15%，建议降低 Kp 或适当增大积分时间')
    if net_rise > 0.35 and overshoot < 3.0:
        advice_items.append('净上升偏慢且无超调，建议适当提高 Kp')
    if steady_cm_s is not None and abs(steady_cm_s) > 0.8 and net_settling is None:
        advice_items.append('稳态误差偏大且未进入 ±5% 带，建议检查前馈/死区补偿或适当提高 Ki')
    if net_settling is None and not advice_items:
        advice_items.append('系统未稳定收敛，建议降低 Ki 或 Kp')
    advice = '；'.join(advice_items) if advice_items else '闭环跟踪良好，可保持当前参数。'
    return {
        'channel': channel,
        'target_rpm': target_rpm,
        'rise_time_s': rise_time,
        'overshoot_pct': overshoot,
        'settling_time_s': settling,
        'steady_error_rpm': steady_error,
        'steady_error_cm_s': steady_cm_s,
        'sample_count': len(post),
        'start_rpm': y_start,
        'ramp_time_s': ramp_time_s,
        'ramp_direction': 'up' if accelerating else 'down',
        'rise_time_ex_ramp_s': net_rise,
        'settling_time_ex_ramp_s': net_settling,
        'diagnosis': diagnosis,
        'advice': advice,
    }
