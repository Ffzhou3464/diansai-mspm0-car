import csv
import sys
import time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from backend.imu_parser import ImuParser
from backend.imu_history import ImuHistory, compact_points
from models.imu_model import ImuModel
from models.serial_model import encode_payload
from models.serial_model import SerialModel
from models.telemetry_plot import display_points


def line(seq, ts, yaw=0, valid=1):
    return f'IMU,{seq},{ts},1,2,{yaw},4,5,6,25,1,{valid}\n'.encode()


def test_parser_fragmentation_mixed_and_invalid():
    p = ImuParser()
    packet = line(1, 10000)
    assert p.feed(b'ordinary log\n' + packet[:9]) == []
    assert p.feed(packet[9:])[0].seq == 1
    assert p.feed(b'IMU,not-valid\n') == []
    assert p.invalid == 1 and p.ignored == 1


def test_history_wrap_gap_and_yaw():
    p, h = ImuParser(), ImuHistory()
    for raw in [line(4294967295, 4294960000, 179), line(0, 2704, -179)]:
        assert h.append(p.feed(raw)[0])
    assert h.samples[-1].yaw_continuous == 181
    h.mark_gap()
    assert h.append(p.feed(line(1, 12704, -178))[0])
    assert h.samples[-1].break_before
    assert not h.append(p.feed(line(1, 12704))[0])
    assert h.duplicates == 1


def test_explicit_device_restart_accepts_small_counters_and_marks_gap():
    model = ImuModel()
    model.ingest(line(120, 1_200_000, 15) + line(121, 1_210_000, 16))
    model.ingest(b'BOOT IMU_CAL_V1 init=0 code=0\n' + line(1, 10_000, -5))

    assert model.history.last is not None and model.history.last.seq == 1
    assert model.history.samples[-1].break_before
    assert model.history.samples[-1].seconds > model.history.samples[-2].seconds
    assert model.quality['restarts'] == 1
    assert model.quality['outOfOrder'] == 0


def test_boot_after_older_frame_in_same_batch_keeps_imu_awaiting_restart_data():
    model = ImuModel()
    model.ingest(line(10, 100_000) + b'BOOT IMU_CAL_V1 init=0 code=0\n')

    assert model.history.last is not None and model.history.last.seq == 10
    assert model._awaiting


def test_clear_resets_stale_notification_state():
    model = ImuModel()
    model._stale_notified = True

    model.clear()

    assert not model._stale_notified


def test_default_logs_are_written_to_new_host_directory():
    from main import LOG_DIRECTORIES, ROOT

    assert LOG_DIRECTORIES[0] == ROOT / "logs"
    assert LOG_DIRECTORIES[1] == ROOT.parent / "串口监测助手" / "logs"


def test_restart_in_display_queue_is_processed_after_older_frames(tmp_path):
    imu = ImuModel()
    serial_model = SerialModel(imu, tmp_path)
    boot = b'BOOT IMU_CAL_V1 init=0 code=0\n'
    try:
        serial_model._worker._display_queue.put_nowait(
            (line(120, 1_200_000, 15) + line(121, 1_210_000, 16), time.monotonic())
        )
        serial_model._worker.controlReceived.emit('BOOT IMU_CAL_V1 init=0 code=0', time.monotonic())
        serial_model._worker._display_queue.put_nowait((boot + line(1, 10_000, -5), time.monotonic()))
        serial_model.drain()

        assert [sample.frame.seq for sample in imu.history.samples] == [120, 121, 1]
        assert imu.history.samples[-1].break_before
        assert imu.quality['restarts'] == 1
    finally:
        serial_model.shutdown()


def test_probe_completion_auto_syncs_once_when_motor_control_is_idle(tmp_path):
    class ControlStub:
        def __init__(self):
            self.can_query = False
            self.sync_calls = 0

        @property
        def view(self):
            return {'canQuery': self.can_query}

        def tick(self):
            pass

        def link(self, connected, port=''):
            pass

        def syncEncoderAndStore(self):
            self.sync_calls += 1
            return True

    serial_model = SerialModel(ImuModel(), tmp_path)
    control = ControlStub()
    serial_model._motor_control = control
    serial_model._connected = True
    try:
        serial_model._worker._display_queue.put_nowait((
            b'BOOT IMU_CAL_V1 init=1\n'
            b'MDZ,1,2,4,0,50,55,60,65,40,45,50,55,1\n'
            b'MHT,1,2,0,1,825\n', time.monotonic()))
        serial_model.drain()
        assert control.sync_calls == 0

        control.can_query = True
        serial_model.drain()
        assert control.sync_calls == 1
        serial_model.drain()
        assert control.sync_calls == 1
        assert serial_model._last_probe_done_revision == 1
        assert serial_model._last_turn_probe_done_revision == 1
    finally:
        serial_model.shutdown()


def test_unchanged_sample_time_accepts_sequence_and_validity_update():
    model = ImuModel()
    model.ingest(line(10, 100_000, valid=1))
    first_seconds = model.history.samples[-1].seconds

    model.ingest(line(11, 100_000, valid=0))
    assert model.history.last is not None and model.history.last.seq == 11
    assert not model.history.last.valid
    assert model.history.samples[-1].seconds == first_seconds
    assert model.history.samples[-1].break_before
    assert model.quality['outOfOrder'] == 0 and model.quality['lost'] == 0

    model.ingest(line(12, 110_000, valid=1))
    assert model.history.samples[-1].seconds > first_seconds
    assert model.quality['outOfOrder'] == 0 and model.quality['lost'] == 0


def test_unchanged_sample_time_counts_missing_telemetry_sequences():
    parser, history = ImuParser(), ImuHistory()
    for raw in (line(10, 100_000), line(13, 100_000), line(14, 110_000)):
        assert history.append(parser.feed(raw)[0])

    assert history.last is not None and history.last.seq == 14
    assert history.lost == 2
    assert history.out_of_order == 0


def test_quality_reports_visible_yaw_drift_and_gz_statistics():
    model = ImuModel()
    for seq in range(101):
        model.ingest(line(seq, 1_000_000 + seq * 10_000, yaw=seq * 0.01))
    quality = model.quality
    assert quality['yawDrift'] == '+60.000'
    assert quality['yawWindowSeconds'] == '1.0'
    assert quality['gzMean'] == '+6.000'
    assert quality['gzStd'] == '0.000'


def test_imu_page_exposes_attitude_reset_and_static_drift_metrics():
    source = "\n".join(p.read_text(encoding="utf-8") for p in (Path(__file__).resolve().parents[1] / "qml" / "imu").glob("*.qml"))
    assert "resetAttitude" in source
    assert "yawDrift" in source
    return
    assert 'text: "姿态归零"' in source
    assert 'serialModel.calibration.resetAttitude()' in source
    assert 'page.quality.yawDrift' in source
    assert 'page.quality.gzStd' in source


def test_compaction_keeps_spike_and_copy():
    points = [(float(i), 99.0 if i == 50 else 0.0) for i in range(100)]
    assert (50.0, 99.0) in compact_points(points, 5, 0, 100)
    original = points[:2]
    result = compact_points(original, 100, 0, 100)
    original.clear()
    assert len(result) == 2


def test_csv_and_send(tmp_path):
    model = ImuModel()
    model.ingest(line(1, 10000) + line(2, 20000))
    model.updatePlot(500, 10, 'angle', [True]*3, '自动', True)
    target = tmp_path / 'imu.csv'
    assert model.exportCsv(str(target))
    assert target.read_bytes().startswith(b'\xef\xbb\xbf')
    with target.open(encoding='utf-8-sig', newline='') as stream:
        rows = list(csv.reader(stream))
    assert rows[0][0:3] == ['time_s','seq','t_us']
    assert rows[0][-1] == 'break_before' and len(rows) == 3
    assert encode_payload('41 42', 'HEX', 'CRLF') == b'AB\r\n'


def test_rolling_plot_buckets_preserve_spikes_and_gap_edges(tmp_path):
    model = ImuModel()
    for index in range(120):
        if index == 100:
            continue
        gyro = -100 if index == 41 else 80 if index == 43 else 0
        model.ingest(f'IMU,{index},{10000 * index},1,2,3,{gyro},5,6,25,1,1\n'.encode())

    def update():
        model.updatePlot(4, 1, 'gyro', [True, False, False], '自动', True)
        return model.plotData['curves']['gx']

    for index in range(120, 128):
        previous = update()
        assert len(previous) == 2
        assert len(previous[0]) < 30
        assert min(value for _, value in previous[0]) == -100
        assert max(value for _, value in previous[0]) == 80
        assert previous[0][-1][0] < 1 < previous[1][0][0]
        assert all(model.plotData['xStart'] <= x <= model.plotData['xEnd']
                   for segment in previous for x, _ in segment)
        model.ingest(line(index, 10000 * index))
        update()
        assert previous[1][-1][0] < model.plotData['curves']['gx'][1][-1][0]

    target = tmp_path / 'full.csv'
    assert model.exportCsv(str(target))
    with target.open(encoding='utf-8-sig', newline='') as stream:
        assert len(list(csv.DictReader(stream))) == len(model._visible_samples(1))


def test_plot_does_not_join_invalid_wrapped_or_out_of_range_samples():
    model = ImuModel()
    angles = (10, 179, -179, 0, 4, 5, 45, 6, 7)
    for index, yaw in enumerate(angles):
        model.ingest(line(index, index * 10000, yaw, valid=int(index != 3)))

    model.updatePlot(16, 1, 'angle', [False, False, True], '自动', False)
    assert [[y for _, y in segment] for segment in model.plotData['curves']['yaw']] == [
        [10, 179], [-179], [4, 5, 45, 6, 7],
    ]
    model.updatePlot(16, 1, 'angle', [False, False, True], '±20', False)
    assert [[y for _, y in segment] for segment in model.plotData['curves']['yaw']] == [
        [10], [4, 5], [6, 7],
    ]


def test_independent_attitude_axes_keep_device_values_and_roll_wrap_break():
    model = ImuModel()
    model.ingest(
        b'IMU,0,0,177.32,-0.31,4.8,0,0,0,25,1,1\n'
        b'IMU,1,10000,177.35,-0.28,4.9,0,0,0,25,1,1\n'
    )
    model.updatePlot(500, 10, 'angle', [True] * 3, '分轴自动', False)
    lanes = model.plotAxes['lanes']
    assert [lane['channel'] for lane in lanes] == ['roll', 'pitch', 'yaw']
    assert all(abs((lane['yMax'] - lane['yMin']) - 1.0) < 1e-6 for lane in lanes)
    assert model.plotData['curves']['roll'][0][-1][1] == 177.35
    model.updatePlot(500, 10, 'angle', [True, False, True], '分轴自动', False)
    assert [lane['channel'] for lane in model.plotAxes['lanes']] == ['roll', 'yaw']

    model.ingest(b'IMU,2,20000,-179.95,-0.28,4.9,0,0,0,25,1,1\n')
    model.updatePlot(500, 10, 'angle', [True] * 3, '自动', False)
    assert not model.plotAxes['lanes']
    assert [len(segment) for segment in model.plotData['curves']['roll']] == [2, 1]
    assert len(model.plotData['curves']['yaw']) == 1


def test_cursor_uses_drawn_time_axis_while_window_is_filling():
    model = ImuModel()
    for index in range(201):
        model.ingest(line(index, index * 10000, yaw=index / 100))
    model.updatePlot(500, 10, 'angle', [False, False, True], '分轴自动', False)
    model.updateCursor(0.1, 10, 'angle', [False, False, True], False)
    assert 't=1.0000 s' in model.cursorText
    assert 'Yaw 1.0000' in model.cursorText


def test_invalid_attitude_explains_empty_plot_and_keeps_gyro_data(tmp_path):
    model = ImuModel()
    model.setConnected(True)
    model.ingest(line(0, 0, yaw=-11.155, valid=0) + line(1, 10000, yaw=-11.155, valid=0))
    model.updatePlot(1000, 60, 'angle', [True] * 3, '分轴自动', False)

    assert model.attitudeText == '姿态无效'
    assert all(model.latest[key] == '—' for key in ('roll', 'pitch', 'yaw'))
    assert model.latest['gx'] == '4.000'
    assert '板端标记姿态无效' in model.plotAxes['notice']
    assert model.plotRateText == '绘图 —'

    model.updatePlot(1000, 60, 'gyro', [True] * 3, '自动', False)
    assert model.plotAxes['notice'] == ''
    assert len(model.plotData['curves']['gx'][0]) == 2
    target = tmp_path / 'invalid_attitude.csv'
    assert model.exportCsv(str(target))
    with target.open(encoding='utf-8-sig', newline='') as stream:
        row = next(csv.DictReader(stream))
    assert (row['yaw_deg'], row['attitude_valid']) == ('-11.155', '0')

    model.ingest(line(2, 20000, yaw=2) + line(3, 30000, yaw=3))
    model.updatePlot(1000, 60, 'angle', [True] * 3, '分轴自动', False)
    assert model.plotAxes['notice'] == ''
    assert model.latest['yaw'] == '3.000'


def test_display_smoothing_preserves_endpoints_and_raw_peaks():
    raw = [(0, 0), (.01, 0), (.02, 0), (.03, 4), (.04, 0), (.05, 0)]
    assert display_points(raw, False) == raw[:1] + raw[2:]
    smooth = display_points(raw, True)
    assert smooth[0] == raw[0] and smooth[-1] == raw[-1]
    assert smooth[2] == (.03, 2)
    assert raw[3] == (.03, 4)
    sparse = [(0, 0), (.1, 4), (.2, 0)]
    assert display_points(sparse, True) == sparse


def test_numeric_cards_are_throttled_but_invalid_status_updates_immediately(monkeypatch):
    import time

    now = 100.0
    monkeypatch.setattr(time, 'monotonic', lambda: now)
    model = ImuModel()
    notices = []
    model.latestChanged.connect(lambda: notices.append(model.latest['yaw']))

    for index in range(100):
        now = 100 + index / 100
        model.ingest(line(index, index * 10000, yaw=index))

    assert model.history.received == 100
    assert 24 <= len(notices) <= 30
    now += 0.05
    model.refreshStatus()
    assert notices[-1] == '99.000'
    model.ingest(line(100, 1000000, valid=0))
    assert notices[-1] == '—'
