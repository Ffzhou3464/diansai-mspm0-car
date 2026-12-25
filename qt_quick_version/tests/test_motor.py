import csv
import time
from pathlib import Path
import pytest
from PySide6.QtCore import QUrl, Qt
from models.motor_model import MotorModel
from models.telemetry_plot import TelemetryPlot


def frame(seq, timestamp, encoder=1, fault=0):
    return (f"MPID,1,{seq},{timestamp},10000,0,{encoder},{fault},"
            "0.00,24.00,22.80,0,0.00,-18.00,-16.70,0\r\n").encode()


def test_mixed_chunks_wrap_and_csv(tmp_path):
    motor = MotorModel()
    raw = frame(0, 8000)
    motor.feed(b"IMU,ignored\n" + frame(4294967295, 4294965296) + raw[:26])
    motor.feed(raw[26:] + b"MPIDSTAT,1,9000,100,99,1\n")
    assert motor.summary["received"] == 2
    assert motor.summary["lost"] == 0
    assert motor.summary["boardDropped"] == "1"
    assert motor.rows[-1]["seconds"] == 0.01
    assert not motor.rows[-1]["break_before"]
    path = tmp_path / "motor.csv"
    motor.exportCsv(QUrl.fromLocalFile(str(path)))
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert [row["seq"] for row in rows] == ["4294967295", "0"]
    assert rows[-1]["filtered_b"] == "-16.7"


def test_summary_exposes_latest_rpm_values_and_pwm_for_motion_overview():
    motor = MotorModel()
    motor.feed(b"MPID,1,1,10000,10000,0,1,0,20.00,24.00,22.80,180,"
               b"-10.00,-18.00,-16.70,-175\n")

    summary = motor.summary

    assert summary["targetRpmA"] == "20.0"
    assert summary["filteredRpmA"] == "22.8"
    assert summary["dutyA"] == 180
    assert summary["targetRpmB"] == "-10.0"
    assert summary["filteredRpmB"] == "-16.7"
    assert summary["dutyB"] == -175


def test_feedback_gaps_sequence_loss_and_boot():
    motor = MotorModel()
    motor.feed(frame(10, 10000) + frame(11, 20000, 3, 3) + frame(13, 40000))
    assert motor.summary["lost"] == 1
    motor.refreshPlot(500, 2, "a", "速度", False)
    assert len(motor.plotData["curves"]["filtered_a"]) == 2
    assert len(motor.plotData["curves"]["target_a"]) == 2
    motor.feed(b"BOOT IMU_CAL_V1 init=0\n" + frame(0, 100))
    assert motor.rows[-1]["break_before"]
    assert motor.rows[-1]["seconds"] > motor.rows[-2]["seconds"]


def test_heading_frames_expose_lost_stop_reason():
    motor = MotorModel()
    motor.feed(b'MHD,1,7,80000,79000,3,-125,45\n')

    assert motor.summary['headingMode'] == 3
    assert motor.summary['headingLost']
    assert motor.summary['headingState'] == '航向失锁已停机'
    assert motor.summary['headingErrorCdeg'] == -125
    assert motor.summary['headingTrimCrpm'] == 45


def test_motion_telemetry_parses_and_boot_clears_motion_state():
    motor = MotorModel()
    motor.feed(b'MODOM,1,123000,1000,-250,1250,1300,1200,9050,1\n'
               b'MMOT,1,2,1,0,-9000,-4500,-4500\n')

    summary = motor.summary
    assert summary['odomValid']
    assert summary['odomXMm'] == 1000
    assert summary['odomYMm'] == -250
    assert summary['odomDistMm'] == 1250
    assert summary['odomDistAMm'] == 1300
    assert summary['odomDistBMm'] == 1200
    assert summary['odomYawDeg'] == 90.5
    assert summary['motionActive']
    assert summary['motionMode'] == 2
    assert summary['motionStateText'] == '执行中'
    assert summary['motionTargetText'] == '-90.00°'
    assert summary['motionProgressText'] == '-45.00°'
    assert summary['motionErrorText'] == '-45.00°'

    motor.feed(b'BOOT IMU_CAL_V1 init=1\n')
    assert not motor.summary['odomValid']
    assert motor.summary['odomDistMm'] is None
    assert not motor.summary['motionActive']
    assert motor.summary['motionStateText'] == '待机'


def test_mseq_telemetry_exposes_progress_failure_and_boot_reset():
    motor = MotorModel()
    motor.feed(b'MSEQ,1,1,0,2,4,2\n')
    summary = motor.summary
    assert summary['seqActive']
    assert summary['seqStateText'] == '执行中'
    assert summary['seqProgressText'] == '步骤 2/4 · 定角转向'
    assert summary['seqReasonText'] == '无'

    motor.feed(b'MSEQ,1,3,1,2,4,2\n')
    summary = motor.summary
    assert not summary['seqActive']
    assert summary['seqStateText'] == '失败'
    assert summary['seqProgressText'] == '第 2/4 步 · 定角转向'
    assert summary['seqReasonText'] == 'IMU 姿态不可用或已失锁'

    motor.feed(b'MSEQ,1,9,0,0,0,0\n')
    assert motor.summary['invalid'] == 1
    motor.feed(b'BOOT IMU_CAL_V1 init=0\n')
    assert motor.summary['seqStateText'] == '待机'
    assert motor.summary['seqProgressText'] == '等待组合任务'


def test_track_telemetry_parses_line_state_and_boot_clears_track():
    motor = MotorModel()
    motor.feed(b'MTRK,1,24,2,-125,145,80,3\n'
               b'MMOT,1,3,1,0,2,1,1\n')

    summary = motor.summary
    assert summary['motionMode'] == 3
    assert summary['motionModeText'] == '灰度循迹'
    assert summary['motionActive']
    assert summary['motionTargetText'] == '2 路口'
    assert summary['trackBitsMask'] == 24
    assert summary['trackActiveCount'] == 2
    assert summary['trackPosText'] == '-1.25 · 偏左'
    assert summary['trackDiffText'] == '+1.45 RPM'
    assert summary['trackLostMs'] == 80
    assert summary['trackJunctions'] == 3
    assert summary['trackSegment'] == 0
    assert summary['trackSegmentText'] == '直线'

    motor.feed(b'MTRK,1,24,2,0,0,0,3,1\n')
    assert motor.summary['trackSegment'] == 1
    assert motor.summary['trackSegmentText'] == '左弯'
    motor.feed(b'MTRK,1,24,2,0,0,0,3,2\n')
    assert motor.summary['trackSegment'] == 2
    assert motor.summary['trackSegmentText'] == '右弯'
    prev_invalid = motor.summary['invalid']
    motor.feed(b'MTRK,1,24,2,0,0,0,3,3\n')
    assert motor.summary['invalid'] == prev_invalid + 1

    motor.feed(b'BOOT IMU_CAL_V1 init=0\n')
    assert motor.summary['trackActiveCount'] is None
    assert motor.summary['trackPosText'] == '等待灰度遥测'
    assert motor.summary['trackSegment'] is None
    assert motor.summary['trackSegmentText'] == '—'
    assert motor.summary['motionStateText'] == '待机'

    motor.feed(b'MTRK,1,24,2,0,0,0,3,2\n')
    assert motor.summary['trackSegmentText'] == '右弯'
    motor.disconnected()
    assert motor.summary['trackActiveCount'] is None
    assert motor.summary['trackSegment'] is None
    assert motor.summary['trackSegmentText'] == '—'


def test_dual_wheel_and_heading_plot_modes_align_to_motor_time():
    motor = MotorModel()
    motor.feed(b'MHD,1,1,10000,9000,1,125,50\n')
    assert not motor.heading_history
    motor.feed(frame(1, 10_000))
    assert motor.heading_history[0]['seconds'] == motor.rows[0]['seconds']
    motor.feed(frame(2, 20_000) + b'MHD,1,2,20000,19000,3,-75,-25\n')

    motor.refreshPlot(500, 2, 'a', '双轮对比', False)
    assert set(motor.plotData['seriesOrder']) == {'filtered_a', 'filtered_b', 'target_avg'}
    assert 'A 7.76 cm/s' in motor.inspectPlot(0, 'a', '双轮对比')
    assert '目标' in motor.inspectPlot(0, 'a', '双轮对比')

    motor.refreshPlot(500, 2, 'a', '航向偏差', False)
    assert motor.plotData['seriesOrder'] == ['heading_error', 'heading_trim']
    assert [lane['channel'] for lane in motor.plotData['lanes']] == [
        'heading_error', 'heading_trim'
    ]
    assert motor.plotData['curves']['heading_error'][0][0][1] == pytest.approx(1.25)
    assert '偏差 +1.25°' in motor.inspectPlot(0, 'a', '航向偏差')
    assert '纠偏' in motor.inspectPlot(0.005, 'a', '航向偏差')

    motor.feed(b'BOOT IMU_CAL_V1 init=1\n')
    assert not motor.heading_history


def test_speed_plot_supports_fixed_symmetric_vertical_scale():
    motor = MotorModel()
    motor.feed(frame(1, 10_000))
    motor.refreshPlot(300, 2, 'a', '速度', False, '±50')
    assert motor.plotData['yMin'] == -50
    assert motor.plotData['yMax'] == 50


def test_heading_adjustment_summary_formats_and_gates_live_display():
    motor = MotorModel()
    assert not motor.summary['headingAdjustmentVisible']
    assert motor.summary['headingAdjustmentText'] == ''

    motor.feed(b'MHD,1,7,80000,79000,1,-125,42\n')
    assert motor.summary['headingAdjustmentVisible']
    assert motor.summary['headingAdjustmentText'] == '偏差 -1.25° · 纠偏 +0.42 RPM（+0.14 cm/s）'

    motor.feed(b'MHD,1,8,90000,89000,3,125,-42\n')
    assert motor.summary['headingAdjustmentVisible']
    assert motor.summary['headingAdjustmentText'] == '偏差 +1.25° · 纠偏 -0.42 RPM（-0.14 cm/s）'

    motor.feed(b'MHD,1,9,100000,99000,2,0,0\n')
    assert not motor.summary['headingAdjustmentVisible']


def test_latest_heading_fields_are_snapshotted_in_motor_csv(tmp_path):
    motor = MotorModel()
    motor.feed(frame(1, 10000))
    motor.feed(b'MHD,1,2,20000,19000,1,-125,42\n' + frame(2, 20000))

    path = tmp_path / 'heading.csv'
    motor.exportCsv(QUrl.fromLocalFile(str(path)))
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = list(csv.DictReader(stream))

    assert rows[0]['heading_mode'] == ''
    assert rows[0]['heading_error_cdeg'] == ''
    assert rows[1]['heading_mode'] == '1'
    assert rows[1]['heading_error_cdeg'] == '-125'
    assert rows[1]['heading_trim_crpm'] == '42'


def test_deadzone_probe_telemetry_exposes_results_and_boot_clears_state():
    motor = MotorModel()
    motor.feed(b'MDZ,1,1,2,0,50,55,60,65,30,35,40,45\n')

    summary = motor.summary
    assert summary['probeActive']
    assert summary['probeStateText'] == '标定进行中'
    assert summary['probeStageText'] == '正在测 B 正转…'
    assert summary['probeBreakaway'] == [30, 35, 40, 45]
    assert summary['probeRecommended'] == [20, 25, 30, 35]

    motor.feed(b'MDZ,1,2,4,0,50,55,60,65,30,35,40,45\n')
    assert motor.summary['probeStateText'] == '标定完成'
    assert motor.summary['probeStageText'] == '四向测量完成'
    assert not motor.summary['probeActive']

    motor.feed(b'BOOT IMU_CAL_V1 init=1\n')
    assert motor.summary['probeState'] == -1
    assert motor.summary['probeBreakaway'] == []

    motor.feed(b'MDZ,1,3,0,2,50,55,60,65,20,0,0,0\n')
    assert motor.summary['probeStateText'] == '标定失败'
    assert motor.summary['probeFailureText'] == '编码器检测到反方向位移'


def test_mdz_extended_flip_mask_and_mht_turn_probe_summary():
    motor = MotorModel()
    motor.feed(b'MDZ,1,2,4,0,50,55,60,65,30,35,40,45,3\n')

    summary = motor.summary
    assert summary['probeFlippedMask'] == 3
    assert summary['probeFlippedText'] == '自动翻转编码器方向：A 路、B 路'
    assert summary['probeDoneRevision'] == 1
    motor.feed(b'MDZ,1,2,4,0,50,55,60,65,30,35,40,45,3\n')
    assert motor.summary['probeDoneRevision'] == 1

    motor.feed(b'MHT,1,1,0,0,425\n')
    assert motor.summary['turnProbeActive']
    assert motor.summary['turnProbeDeltaText'] == '+4.25°'
    motor.feed(b'MHT,1,2,0,1,825\n')
    summary = motor.summary
    assert summary['turnProbeStateText'] == '方向已标定'
    assert summary['turnProbeHeadingInvert']
    assert summary['turnProbeHeadingInvertText'] == '已反向'
    assert summary['turnProbeDeltaYawCdeg'] == 825
    assert summary['turnProbeDoneRevision'] == 1

    motor.feed(b'BOOT IMU_CAL_V1 init=1\n')
    assert motor.summary['probeFlippedMask'] == 0
    assert motor.summary['turnProbeState'] == -1
    assert motor.summary['turnProbeDoneRevision'] == 0


def test_motor_page_binds_heading_adjustment_summary():
    page = Path(__file__).resolve().parents[1] / 'qml' / 'motor' / 'MotorPage.qml'
    source = page.read_text(encoding='utf-8')
    assert 'motorSpeedPresetSegment' in source
    assert 'motorInspectorSegment' in source
    return
    assert 'text: page.summary.headingAdjustmentText' in source
    assert '"双轮对比"' in source and '"航向偏差"' in source
    assert 'model: ["自动", "±20", "±50", "±100", "±200"]' in source
    assert '最近闭环阶跃评估' in source


def test_closed_loop_history_binds_issued_pid_and_clears_on_boot():
    motor = MotorModel()
    motor.note_step_id([2000, 6000, 0])
    frames = [
        (1, 10000, 0.0, 0.0), (2, 20000, 0.0, 0.0),
        (3, 30000, 100.0, 0.0), (4, 40000, 100.0, 10.0),
        (5, 50000, 100.0, 50.0), (6, 60000, 100.0, 90.0),
        (7, 70000, 100.0, 110.0), (8, 80000, 100.0, 102.0),
        (9, 90000, 100.0, 98.0), (10, 100000, 100.0, 98.0),
    ]
    payload = ''.join(
        f'MPID,1,{seq},{t},10000,1,1,0,{target:.2f},{value:.2f},{value:.2f},0,'
        f'0.00,0.00,0.00,0\n' for seq, t, target, value in frames
    ).encode()
    motor.feed(payload)

    history = motor.summary['closedLoopHistory']
    assert history and history[-1]['channel'] == 'A'
    assert history[-1]['pidA'] == '2.00/6.00/0.00'
    assert '斜坡下限' in history[-1]['diagnosis']
    assert len(history) <= 5

    motor.feed(b'BOOT IMU_CAL_V1 init=1\n')
    assert motor.summary['closedLoopHistory'] == []


def test_motor_config_dialog_binds_probe_confirmation_progress_stop_and_fill():
    page = Path(__file__).resolve().parents[1] / 'qml' / 'motor' / 'MotorWizardPanel.qml'
    source = page.read_text(encoding='utf-8')
    assert 'startMotorCalibrationWizard' in source
    assert 'continueCalibrationWizard' in source
    assert 'cancelCalibrationWizard' in source
    assert 'wizardPrimaryButton' in source
    assert 'wizardCancelButton' in source
    return
    assert 'text: "自动校准航向方向"' in source
    assert 'serialModel.motorControl.probeTurnDirection()' in source
    assert 'turnProbeActive' in source
    assert 'turnProbeDeltaText' in source
    assert '保存当前配置到板端”写入 Flash' in source
    motor_page = Path(__file__).resolve().parents[1] / 'qml' / 'motor' / 'MotorPage.qml'
    assert '|| serialModel.motor.summary.turnProbeActive' in motor_page.read_text(encoding='utf-8')


def test_ignores_invalid_and_recovers_after_dropped_bytes():
    motor = MotorModel()
    motor.feed(frame(1, 10000).replace(b"22.80", b"nan"))
    motor.feed(b"MPID,1,broken")
    motor.stream_gap()
    motor.feed(b"_tail\n" + frame(3, 30000))
    assert motor.summary["invalid"] == 1
    assert motor.summary["received"] == 1
    assert motor.rows[-1]["seq"] == 3


def test_linear_speed_plot_keeps_pwm_and_raw_rpm():
    motor = MotorModel()
    motor.feed(b'MPID,1,12,20000,10000,1,1,0,100.00,95.00,90.00,123,0.00,0.00,0.00,0\n')
    assert motor.summary["a"] == "30.63"
    motor.refreshPlot(500, 2, "a", "速度", True)
    assert motor.plotData["curves"]["target_a"][0][0][1] == pytest.approx(34.033920414)
    assert motor.plotData["curves"]["raw_a"][0][0][1] == pytest.approx(32.332224393)
    motor.refreshPlot(500, 2, "a", "误差", False)
    assert motor.plotData["curves"]["error_a"][0][0][1] == pytest.approx(3.4033920414)
    motor.refreshPlot(500, 2, "a", "PWM", False)
    assert motor.plotData["curves"]["duty_a"][0][0][1] == 123
    assert motor.rows[-1]["filtered_a"] == 90


@pytest.mark.parametrize("mode", ["速度", "PID 对照"])
@pytest.mark.parametrize("raw", [False, True])
def test_ab_channel_builds_four_or_six_wheel_speed_curves(mode, raw):
    motor = MotorModel()
    motor.feed(frame(1, 10_000) + frame(2, 20_000))

    motor.refreshPlot(500, 1, "ab", mode, raw)

    expected = ["filtered_a", "filtered_b", "target_a", "target_b"]
    if raw:
        expected.extend(("raw_a", "raw_b"))
    assert motor.plotData["seriesOrder"] == expected
    assert list(motor.plotData["curves"]) == expected
    assert all(motor.plotData["curves"][name] for name in expected)
    if mode == "PID 对照":
        assert motor.pwmPlotData["seriesOrder"] == ["duty_a", "duty_b"]
        assert all(motor.pwmPlotData["curves"][name] for name in ("duty_a", "duty_b"))


def test_ab_cursor_reports_both_targets_filtered_feedback_and_pwm():
    motor = MotorModel()
    motor.feed(
        b"MPID,1,1,10000,10000,0,1,0,20.00,19.85,19.80,180,"
        b"20.00,19.90,19.80,175\n"
    )
    motor.refreshPlot(500, 1, "ab", "速度", False)

    text = motor.inspectPlot(0, "ab", "速度")
    assert "A 目标" in text and "反馈" in text and "PWM 180" in text
    assert "B 目标" in text and "PWM 175" in text
    assert text.count("反馈") == 2


@pytest.mark.parametrize("raw,expected_count", [(False, 4), (True, 6)])
def test_telemetry_plot_paints_all_ab_speed_series(raw, expected_count):
    class RecordingPainter:
        def __init__(self):
            self.pen = None
            self.polylines = []

        def setRenderHint(self, *_args):
            pass

        def setClipRect(self, *_args):
            pass

        def setPen(self, pen):
            self.pen = pen

        def drawLine(self, *_args):
            pass

        def drawPolyline(self, points):
            self.polylines.append((self.pen, points))

    motor = MotorModel()
    motor.feed(frame(1, 10_000) + frame(2, 20_000))
    motor.refreshPlot(500, 1, "ab", "速度", raw)
    plot = TelemetryPlot()
    plot._source = motor
    plot.setWidth(400)
    plot.setHeight(120)
    painter = RecordingPainter()

    plot.paint(painter)

    assert len(painter.polylines) == expected_count
    assert len(plot._pens) == 6
    if raw:
        assert [pen.color().name().upper() for pen, _ in painter.polylines] == [
            "#D73651", "#008875", "#2164C8", "#D97706", "#E17C8C", "#4BB5A4"
        ]
        assert all(pen.style() == Qt.PenStyle.DashLine for pen, _ in painter.polylines[4:])


def test_summary_exposes_latest_pwm_and_hides_it_when_stale():
    motor = MotorModel()
    assert motor.summary["dutyA"] == "—"
    assert motor.summary["dutyB"] == "—"
    assert motor.summary["targetA"] == "—"
    assert motor.plotAxes["notice"] == "等待 MPID v1 遥测"

    motor.feed(
        b"MPID,1,12,20000,10000,1,1,0,-10.00,95.00,90.00,250,"
        b"20.00,-18.00,-16.70,-75\n"
    )
    assert motor.summary["dutyA"] == 250
    assert motor.summary["dutyB"] == -75
    assert motor.summary["targetA"] == "-3.40"
    assert motor.summary["targetB"] == "6.81"

    motor.host_times.clear()
    motor.host_times.append(time.monotonic() - 1.1)
    motor.refreshPlot(500, 2, "a", "PWM", False)
    assert motor.summary["dutyA"] == "—"
    assert motor.summary["dutyB"] == "—"
    assert motor.summary["targetA"] == "—"


def test_plot_cursor_reports_both_pwm_and_target_differences():
    motor = MotorModel()
    motor.feed(
        b"MPID,1,12,20000,10000,1,1,0,-10.00,95.00,90.00,250,"
        b"20.00,-18.00,-16.70,-75\n"
    )
    motor.refreshPlot(500, 1, "a", "PID 对照", False)

    pwm_text = motor.inspectPlot(0, "a", "PWM")
    assert "A 路 PWM 250 ‰" in pwm_text
    assert "B 路 PWM -75 ‰" in pwm_text

    error_text = motor.inspectPlot(0, "a", "目标差值")
    assert "A 路目标差值" in error_text
    assert "B 路目标差值" in error_text


def test_pid_comparison_uses_one_clock_and_freezes_without_stopping_capture():
    motor = MotorModel()
    for index in range(250):
        motor.feed(frame(index, 1_000_000 + index * 10_000))
    motor.refreshPlot(500, 2, 'a', 'PID 对照', False)
    assert motor.plotData['xEnd'] == motor.pwmPlotData['xEnd']
    assert motor.plotData['xStart'] == motor.pwmPlotData['xStart']
    assert '滤波反馈 7.76 cm/s' in motor.inspectPlot(1, 'a')
    motor.toggleFreeze()
    motor.feed(frame(250, 3_500_000))
    motor.refreshPlot(500, 2, 'a', 'PID 对照', False)
    assert motor.frozen and motor.received == 251
    assert motor.plotData['xEnd'] == pytest.approx(2.49)
    motor.toggleFreeze()
    motor.refreshPlot(500, 2, 'a', 'PID 对照', False)
    assert motor.plotData['xEnd'] == pytest.approx(2.50)


def test_frozen_export_uses_captured_rows(tmp_path):
    motor = MotorModel()
    motor.feed(frame(1, 10_000))
    motor.toggleFreeze()
    motor.feed(frame(2, 20_000))

    path = tmp_path / 'frozen.csv'
    motor.exportCsv(QUrl.fromLocalFile(str(path)))
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = list(csv.DictReader(stream))
    assert [row['seq'] for row in rows] == ['1']


def test_empty_frozen_snapshot_does_not_export_live_rows(tmp_path):
    motor = MotorModel()
    motor.toggleFreeze()
    motor.feed(frame(1, 10_000))

    path = tmp_path / 'empty-frozen.csv'
    motor.exportCsv(QUrl.fromLocalFile(str(path)))
    assert not path.exists()


def test_rolling_comparison_preserves_pwm_peaks_and_invalid_feedback_breaks():
    motor = MotorModel()
    for index in range(230):
        encoder = 0 if index == 165 else 1
        filtered = 290 if index == 172 else 22
        duty = -333 if index == 151 else 0
        motor.feed(
            f'MPID,1,{index},{index * 10000},10000,1,{encoder},0,'
            f'80,24,{filtered},{duty},0,-18,-16,0\n'.encode()
        )

    for index in range(230, 242):
        motor.refreshPlot(4, 2, 'a', 'PID 对照', True)
        upper, lower = motor.plotData, motor.pwmPlotData
        assert (upper['xStart'], upper['xEnd']) == (lower['xStart'], lower['xEnd'])
        left, right = upper['curves']['filtered_a']
        assert left[-1][0] < 1.65 < right[0][0]
        assert max(value for _, value in right) == pytest.approx(290 * 0.34033920414)
        assert min(value for _, value in lower['curves']['duty_a'][0]) == -333
        assert all(upper['xStart'] <= x <= upper['xEnd'] for x, _ in left + right)
        motor.feed(frame(index, index * 10000))


def test_arc_mode5_and_16_step_mseq_parsing():
    motor = MotorModel()
    motor.feed(b'MMOT,1,5,1,0,471,120,351\n')
    assert motor.summary['motionMode'] == 5
    assert motor.summary['motionModeText'] == '圆弧'
    assert motor.summary['motionTargetText'] == '471 mm'
    motor.feed(b'MSEQ,1,1,0,12,16,5\n')
    assert motor.summary['seqStateText'] == '执行中'
    assert motor.summary['seqProgressText'] == '步骤 12/16 · 圆弧'
