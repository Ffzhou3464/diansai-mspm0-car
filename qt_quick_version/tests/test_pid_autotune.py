import math
import time
from pathlib import Path

import pytest
from PySide6.QtCore import QSettings

from backend.pid_autotune import FopdtModel, compute_imc_pi, evaluate_closed_loop_step, identify_fopdt
from backend.serial_worker import SerialWorker
from backend.wheel_speed import rpm_to_cm_s
from models.motor_control_model import MotorControlModel
from models.motor_model import MotorModel

MASK = 0xFFFFFFFF


def synthetic_open_loop_samples(step_t_us=0xFFFF0000):
    low, high, gain, tau, delay = 100, 260, 0.08, 0.25, 0.08
    samples = []
    sequence = 0
    for relative_us in range(-300_000, 810_000, 10_000):
        t = relative_us / 1_000_000
        y0 = 20.0
        response = 0.0 if t < delay else gain * (high - low) * (1.0 - math.exp(-(t - delay) / tau))
        value = y0 + response
        timestamp = (step_t_us + relative_us) & MASK
        samples.append({
            'seq': sequence, 't_us': timestamp, 'dt_us': 10_000,
            'run': 0 if relative_us >= 800_000 else 1, 'enc': 1,
            'filtered_a': value, 'filtered_b': value * 1.1,
        })
        sequence += 1
    return samples, low, high


def test_identify_fopdt_recovers_wrapped_filtered_response():
    samples, low, high = synthetic_open_loop_samples()
    model = identify_fopdt(samples, 0xFFFF0000, low, high, 'a')

    # 全段非线性拟合恢复真实 FOPDT 参数，而不是尾窗平均斜率。
    assert model.K == pytest.approx(0.08, abs=0.002)
    assert model.tau == pytest.approx(0.25, abs=0.02)
    assert model.L == pytest.approx(0.08, abs=0.025)
    assert model.kv == pytest.approx(12.5, abs=0.3)
    assert model.r2 > 0.95
    assert model.rmse < 0.5
    assert model.y0 == pytest.approx(20.0, abs=0.01)
    assert '未覆盖 20~40' in model.coverage_warning
    assert model.channel == 'a'


def test_identify_fopdt_uses_last_valid_window_when_safety_limit_ends_early():
    samples, low, high = synthetic_open_loop_samples()
    samples = [sample for sample in samples if sample['seq'] <= 85]

    model = identify_fopdt(samples, 0xFFFF0000, low, high, 'a')

    response = [sample['filtered_a'] for sample in samples
                if 65 <= sample['seq'] <= 85]
    assert len(response) >= 5
    assert model.y_inf == pytest.approx(sum(response) / len(response))
    assert model.K == pytest.approx(0.08, abs=0.003)
    assert model.r2 > 0.9


def test_identify_fopdt_rejects_insufficient_response_and_wrong_channels():
    samples, low, high = synthetic_open_loop_samples()
    with pytest.raises(ValueError, match='通道'):
        identify_fopdt(samples, 0xFFFF0000, low, high, 'left')
    with pytest.raises(ValueError, match='占空比'):
        identify_fopdt(samples, 0xFFFF0000, high, low, 'a')
    with pytest.raises(ValueError, match='占空比'):
        identify_fopdt(samples, 0xFFFF0000, low, 601, 'a')
    flat = [dict(sample, filtered_a=20.0) for sample in samples]
    with pytest.raises(ValueError, match='不足 5 RPM'):
        identify_fopdt(flat, 0xFFFF0000, low, high, 'a')


def test_imc_styles_are_monotonic_and_shared_gain_is_conservative():
    model_a = FopdtModel('a', 0.08, 0.25, 0.08, 20.0, 32.8, 100, 260, r2=0.98, rmse=0.5, y0_cm_s=15.0, y_inf_cm_s=45.0, sample_count=80)
    model_b = FopdtModel('b', 0.12, 0.30, 0.10, 18.0, 37.2, 100, 260, r2=0.98, rmse=0.5, y0_cm_s=15.0, y_inf_cm_s=45.0, sample_count=80)
    with pytest.raises(ValueError, match='balanced'):
        compute_imc_pi(model_a, model_b, 'conservative')
    with pytest.raises(ValueError, match='balanced'):
        compute_imc_pi(model_a, model_b, 'aggressive')

    result = compute_imc_pi(model_a, model_b, 'balanced')
    assert result['kp'] == round(min(result['kp_a'], result['kp_b']), 3)
    assert result['ki'] == round(min(result['ki_a'], result['ki_b']), 3)
    assert result['kd'] == 0.0
    assert result['applicable'] is False
    assert '差异' in result['reject_reason_text'] and '25%' in result['reject_reason_text']
    assert result['lambda_a'] == pytest.approx(max(0.08, 2.0 * model_a.L, 0.25 * model_a.tau))
    assert result['lambda_b'] == pytest.approx(max(0.08, 2.0 * model_b.L, 0.25 * model_b.tau))
    assert result['method'] == 'SIMC'
    assert result['ti_a'] == pytest.approx(max(0.12, min(model_a.tau, 4.0 * (result['lambda_a'] + model_a.L))))

    lag_dominant = FopdtModel('a', 0.20, 0.60, 0.02, 20.0, 52.0, 100, 260, r2=0.98, rmse=0.5, y0_cm_s=15.0, y_inf_cm_s=45.0, sample_count=80)
    lag_b = FopdtModel('b', 0.20, 0.60, 0.02, 20.0, 52.0, 100, 260, r2=0.98, rmse=0.5, y0_cm_s=15.0, y_inf_cm_s=45.0, sample_count=80)
    simc_lag = compute_imc_pi(lag_dominant, lag_b, 'balanced')
    assert simc_lag['ti_a'] == pytest.approx(max(0.12, min(lag_dominant.tau, 4.0 * (simc_lag['lambda_a'] + lag_dominant.L))))
    assert simc_lag['applicable'] is True

    capped = compute_imc_pi(
        FopdtModel('a', 0.001, 5.0, 1.0, 0, 1, 100, 260, r2=0.98, rmse=0.5, y0_cm_s=15.0, y_inf_cm_s=45.0, sample_count=80),
        FopdtModel('b', 0.001, 5.0, 1.0, 0, 1, 100, 260, r2=0.98, rmse=0.5, y0_cm_s=15.0, y_inf_cm_s=45.0, sample_count=80),
    )
    assert capped['kp'] == 20.0 and capped['ki'] == 50.0
    assert capped['applicable'] is False
    assert 'Kp 触及限幅 20.0' in capped['reject_reason_text']
    assert 'Ki 触及限幅 50.0' in capped['reject_reason_text']


def test_evaluate_closed_loop_step_metrics_are_accurate():
    times_and_values = [
        (-100_000, 0.0, 0.0),
        (0, 100.0, 0.0),
        (100_000, 100.0, 10.0),
        (200_000, 100.0, 50.0),
        (300_000, 100.0, 90.0),
        (400_000, 100.0, 110.0),
        (500_000, 100.0, 102.0),
        (600_000, 100.0, 98.0),
        (700_000, 100.0, 98.0),
        (800_000, 100.0, 98.0),
    ]
    samples = [
        dict(t_us=(2_000_000 + t) & MASK, target_a=target, filtered_a=value, enc=1)
        for t, target, value in times_and_values
    ]
    metrics = evaluate_closed_loop_step(samples, 100.0, 'a')

    assert metrics['rise_time_s'] == pytest.approx(0.2)
    assert metrics['overshoot_pct'] == pytest.approx(10.0)
    assert metrics['settling_time_s'] == pytest.approx(0.5)
    assert metrics['steady_error_rpm'] == pytest.approx(2.0)
    assert metrics['steady_error_cm_s'] == pytest.approx(rpm_to_cm_s(2.0))
    assert metrics['ramp_time_s'] == pytest.approx(100.0 / 120.0)
    assert metrics['rise_time_ex_ramp_s'] == 0.0
    assert '斜坡下限' in metrics['diagnosis']


def test_evaluate_closed_loop_step_starts_when_run_rises_after_target_is_staged():
    times_and_values = [
        (0, 0.0, 0.0, 0),
        (100_000, 100.0, 0.0, 0),
        (1_900_000, 100.0, 0.0, 0),
        (2_000_000, 100.0, 0.0, 1),
        (2_100_000, 100.0, 10.0, 1),
        (2_200_000, 100.0, 50.0, 1),
        (2_300_000, 100.0, 90.0, 1),
        (2_400_000, 100.0, 110.0, 1),
        (2_500_000, 100.0, 102.0, 1),
        (2_600_000, 100.0, 98.0, 1),
        (2_700_000, 100.0, 98.0, 1),
        (2_800_000, 100.0, 98.0, 1),
    ]
    samples = [
        dict(t_us=(2_000_000 + t) & MASK, target_a=target,
             filtered_a=value, run=run, enc=1)
        for t, target, value, run in times_and_values
    ]

    metrics = evaluate_closed_loop_step(samples, 100.0, 'a')

    assert metrics['rise_time_s'] == pytest.approx(0.2)
    assert metrics['settling_time_s'] == pytest.approx(0.5)


def mpid_line(sequence, time_us, filtered_a, filtered_b, run):
    return (f'MPID,1,{sequence},{time_us},10000,{run},1,0,0.00,{filtered_a:.3f},'
            f'{filtered_a:.3f},100,0.00,{filtered_b:.3f},{filtered_b:.3f},100\n').encode()


def test_msid_completion_waits_for_final_mpid_then_exposes_tuning(tmp_path):
    step_t_us = 0xFFFF0000
    samples, low, high = synthetic_open_loop_samples(step_t_us)
    motor = MotorModel()
    motor.feed(b'MSID,1,1,1,0,100,260,100,260,0\n')
    payload = bytearray()
    for sample in samples:
        relative_us = (sample['t_us'] - step_t_us) & MASK
        if relative_us >= 0x80000000:
            relative_us = -((step_t_us - sample['t_us']) & MASK)
        relative_s = relative_us / 1_000_000
        if relative_s < 0:
            value_a, value_b = 20.0, 22.0
        else:
            response_a = 0.0 if relative_s < 0.08 else 12.8 * (1.0 - math.exp(-(relative_s - 0.08) / 0.25))
            response_b = 0.0 if relative_s < 0.08 else 14.08 * (1.0 - math.exp(-(relative_s - 0.08) / 0.25))
            value_a, value_b = 20.0 + response_a, 22.0 + response_b
        payload.extend(mpid_line(sample['seq'], sample['t_us'], value_a, value_b,
                                 sample['run']))
    motor.feed(bytes(payload))
    motor.feed(b'MSID,1,1,2,0,100,260,100,260,4294901760\n')
    motor.feed(b'MSID,1,2,2,0,100,260,100,260,4294901760\n')

    summary = motor.summary
    assert summary['stepIdStateText'] == '阶跃采样完成'
    assert summary['pidTuneReady']
    assert summary['stepIdModels']['a']['K'] == pytest.approx(0.080, abs=0.002)
    assert summary['stepIdModels']['b']['K'] == pytest.approx(0.088, abs=0.002)
    assert summary['stepIdModels']['a']['kv'] == pytest.approx(12.5, abs=0.3)
    assert summary['stepIdModels']['a']['r2'] > 0.95
    assert 'R²' in summary['stepIdModelText']
    assert summary['pidTuneRecommendation']['kd'] == 0.0
    assert summary['pidTuneStyle'] == 'balanced'
    assert summary['closedLoopTextA']

    motor.feed(b'BOOT IMU_CAL_V1 init=1\n')
    assert motor.summary['stepIdState'] == -1
    assert not motor.summary['pidTuneReady']


def test_step_id_control_gate_heartbeat_and_qml_bindings(tmp_path):
    worker = SerialWorker(tmp_path)
    motor = MotorControlModel(worker)
    motor.settings = QSettings(str(tmp_path / 'step.ini'), QSettings.Format.IniFormat)
    motor.link(True, 'COM_TEST')
    for action, body in (
        ('STATUS', 'OK,1,0,3,0,0,0,0,0,500'),
        ('GETPID', 'OK,A,2000,6000,0,200,20000,B,2000,6000,0,200,20000'),
        ('GETENC', 'OK,1768,1768,0,0,0,0,0,0'),
        ('GETDZ', 'OK,50,50,50,50'),
        ('GETFF', 'OK,2800,2800'),
        ('GETSTORE', 'OK,2,0,0,0,0,0'),
    ):
        request, pending_action, started = motor.pending
        assert pending_action == action
        motor.receive(f'MCTL,1,{request},{action},{body}', started + .01)
    motor.board['enc'] = 3
    motor.startStepId()
    assert motor.pending is None

    motor.board['enc'] = 1
    motor.startStepId()
    assert motor.pending is not None and motor.pending[1] == 'STEPID'
    request, action, started = motor.pending
    motor.receive(f'MCTL,1,{request},STEPID,OK,1,1,1,0,0,0,70,100,500', started + .02)
    assert motor.view['heartbeat'] and worker._motor_ping
    motor.start_ack_at = time.monotonic() - .2
    motor.observe({'run': 0, 'enc': 1, 'fault': 0})
    assert not motor.view['heartbeat'] and not worker._motor_ping

    page = Path(__file__).resolve().parents[1] / 'qml' / 'motor' / 'MotorWizardPanel.qml'
    source = page.read_text(encoding='utf-8')
    assert 'pidTuneRecommendation' in source
    assert 'wizardStyleSegment' not in source
    assert 'pidTuneApplicable' in source


def test_fopdt_huber_rejects_single_outlier():
    samples, low, high = synthetic_open_loop_samples(1_000_000)
    # 注入单帧打滑/编码器毛刺离群点
    samples[30]['filtered_a'] += 35.0
    model = identify_fopdt(samples, 1_000_000, low, high, 'a')
    assert model.outlier_count >= 1
    assert model.K == pytest.approx(0.08, abs=0.005)
    assert model.tau == pytest.approx(0.25, abs=0.01)
    assert model.L == pytest.approx(0.08, abs=0.01)


def test_closed_loop_advice_branches():
    # 1. 超调 > 15%
    rows = [
        (0, 100.0, 0.0, 0),
        (100_000, 100.0, 0.0, 1),
        (200_000, 100.0, 60.0, 1),
        (300_000, 100.0, 125.0, 1),
        (400_000, 100.0, 101.0, 1),
        (500_000, 100.0, 100.0, 1),
    ]
    samples = [dict(t_us=t, target_a=tgt, filtered_a=v, run=r, enc=1) for t, tgt, v, r in rows]
    m1 = evaluate_closed_loop_step(samples, 100.0, 'a')
    assert '超调超过 15%' in m1['advice']

    # 2. 净上升 > 0.35 s 且超调 < 3%
    rows_slow = [(0, 100.0, 0.0, 0)] + [
        (100_000 + i * 100_000, 100.0, min(100.0, i * 6.0), 1) for i in range(1, 18)
    ]
    samples_slow = [dict(t_us=t, target_a=tgt, filtered_a=v, run=r, enc=1) for t, tgt, v, r in rows_slow]
    m2 = evaluate_closed_loop_step(samples_slow, 100.0, 'a')
    assert '提高 Kp' in m2['advice']


def test_msid_accepts_600_permille_and_conservative_ti_merge():
    motor = MotorModel()
    motor.feed(b'MSID,1,1,2,0,100,600,100,600,1000\n')
    assert motor.step_id is not None and motor.step_id['state'] == 1

    m_a = FopdtModel('a', 0.08, 0.25, 0.08, 20.0, 32.8, 100, 260)
    m_b = FopdtModel('b', 0.12, 0.40, 0.10, 18.0, 37.2, 100, 260)
    res = compute_imc_pi(m_a, m_b, 'balanced')
    expected_kp = min(res['kp_a'], res['kp_b'])
    expected_ki = expected_kp / max(res['ti_a'], res['ti_b'])
    assert res['kp'] == round(expected_kp, 3)
    assert res['ki'] == round(expected_ki, 3)


def test_small_tau_simc_ki_stays_below_50():
    m_a = FopdtModel('a', 0.3054, 0.032, 0.008, 20.0, 32.8, 100, 260)
    m_b = FopdtModel('b', 0.3054, 0.032, 0.008, 20.0, 32.8, 100, 260)
    res = compute_imc_pi(m_a, m_b, 'balanced')
    assert res['ti_a'] >= 0.12 and res['ti_b'] >= 0.12
    assert res['ki'] < 50.0


def test_hard_quality_gates_reject_bad_models():
    base = dict(channel='a', K=0.12, tau=0.25, L=0.08, y0=20.0, y_inf=140.0,
                low_duty=100, high_duty=260, r2=0.98, rmse=0.5,
                y0_cm_s=15.0, y_inf_cm_s=45.0, sample_count=80, max_gap_s=0.01)
    good_a = FopdtModel(**base)
    good_b = FopdtModel(**dict(base, channel='b'))
    assert compute_imc_pi(good_a, good_b)['applicable'] is True

    # R^2 < 0.90
    bad_r2 = FopdtModel(**dict(base, r2=0.85))
    r = compute_imc_pi(bad_r2, good_b)
    assert not r['applicable'] and 'R²' in r['reject_reason_text']

    # RMSE > max(2.0, 4% delta_y)
    bad_rmse = FopdtModel(**dict(base, rmse=10.0))
    r = compute_imc_pi(bad_rmse, good_b)
    assert not r['applicable'] and 'RMSE' in r['reject_reason_text']

    # 跨度或上限不足（high < 25 或 span < 13）
    bad_cov = FopdtModel(**dict(base, y0_cm_s=10.0, y_inf_cm_s=22.0))
    r = compute_imc_pi(bad_cov, good_b)
    assert not r['applicable'] and '跨度' in r['reject_reason_text']

    # 20 ms 周期约 40 个样本可以通过（sample_count >= 35, max_gap_s <= 0.055）
    ok_20ms = FopdtModel(**dict(base, sample_count=40, max_gap_s=0.02, y0_cm_s=10.0, y_inf_cm_s=32.0))
    r = compute_imc_pi(ok_20ms, FopdtModel(**dict(base, channel='b', sample_count=40, max_gap_s=0.02, y0_cm_s=10.0, y_inf_cm_s=32.0)))
    assert r['applicable'] is True and '未达 40' in r['warning']

    # sample_count == 0 或 < 35 均拒收
    bad_cnt0 = FopdtModel(**dict(base, sample_count=0))
    r = compute_imc_pi(bad_cnt0, good_b)
    assert not r['applicable'] and '样本' in r['reject_reason_text']

    # 最大时间间隙 > 55 ms
    bad_gap = FopdtModel(**dict(base, max_gap_s=0.060))
    r = compute_imc_pi(bad_gap, good_b)
    assert not r['applicable'] and '间隙' in r['reject_reason_text']

    # 物理门禁：tau / L / 左右 tau 比
    bad_tau = FopdtModel(**dict(base, tau=0.01))
    assert not compute_imc_pi(bad_tau, good_b)['applicable']
    bad_L = FopdtModel(**dict(base, L=0.15))
    assert not compute_imc_pi(bad_L, good_b)['applicable']
    bad_tau_ratio = FopdtModel(**dict(base, tau=0.70))
    assert not compute_imc_pi(bad_tau_ratio, good_b)['applicable']


def test_coulomb_intercept_and_ratio():
    samples, low, high = synthetic_open_loop_samples()
    model = identify_fopdt(samples, 0xFFFF0000, low, high, 'a', deadzone_permille=80)
    assert 0.0 <= model.coulomb <= 0.9 * 80.0
    assert 0.0 <= model.coulomb_ratio <= 0.9


def test_motor_model_caches_fit_signature_on_duplicate_data(monkeypatch):
    import models.motor_model as mm
    calls = {'n': 0}
    orig = mm.identify_fopdt
    def wrapped(*args, **kwargs):
        calls['n'] += 1
        return orig(*args, **kwargs)
    monkeypatch.setattr(mm, 'identify_fopdt', wrapped)

    step_t_us = 0xFFFF0000
    samples, _, _ = synthetic_open_loop_samples(step_t_us)
    motor = MotorModel()
    motor.feed(b'MSID,1,1,1,0,100,260,100,260,0\n')
    payload = bytearray()
    for s in samples:
        payload.extend(mpid_line(s['seq'], s['t_us'], s['filtered_a'], s['filtered_b'], s['run']))
    motor.feed(bytes(payload))
    motor.feed(b'MSID,1,2,2,0,100,260,100,260,4294901760\n')
    first_calls = calls['n']
    assert first_calls == 2
    # 再次触发同数据 _try_identify_step 不应重复调用 LM 拟合
    motor._try_identify_step()
    assert calls['n'] == first_calls
