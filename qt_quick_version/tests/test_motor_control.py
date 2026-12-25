import time

from PySide6.QtCore import QSettings, Qt
from backend.calibration_protocol import ControlLines, describe
from backend.serial_worker import SerialWorker
from models.motor_control_model import MotorControlModel


def reply(model, action, body):
    request, pending_action, started = model.pending
    assert action == pending_action
    sent_at = started + .003
    model.receive(f'MCTL,1,{request},{action},{body}', started + .015, sent_at)


def ready_link(tmp_path):
    worker = SerialWorker(tmp_path)
    model = MotorControlModel(worker)
    model.settings = QSettings(str(tmp_path / 'motor.ini'), QSettings.Format.IniFormat)
    model.link(True, 'COM_TEST')
    reply(model, 'STATUS', 'OK,1,0,3,0,0,0,0,0,500')
    reply(model, 'GETPID', 'OK,A,2000,6000,0,200,20000,B,2000,6000,0,200,20000')
    reply(model, 'GETENC', 'OK,1768,1768,0,0,0,0,0,0')
    reply(model, 'GETDZ', 'OK,50,50,50,50')
    reply(model, 'GETFF', 'OK,2800,2800')
    reply(model, 'GETSTORE', 'OK,2,0,0,0,0,0')
    assert model.view['flashSyncStatus'] == 'RAM 未保存'
    return worker, model


def test_feedforward_read_write_and_legacy_downgrade(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.sendMotorQuery('GETFF')
    assert worker._motor_command[0].endswith(b',GETFF\n')
    reply(motor, 'GETFF', 'OK,2800,2800')
    assert motor.view['feedforward'] == [2800, 2800]
    assert motor.view['ffSupported'] is True
    assert '0.0' not in motor.view['ffText']

    motor.setFeedforward(4000, 6000)
    assert worker._motor_command[0].endswith(b',SETFF,4000,6000\n')
    reply(motor, 'SETFF', 'OK,4000,6000')
    assert motor.view['feedforward'] == [4000, 6000]
    assert motor.store[1] is None
    motor.setFeedforward(200, 6000)
    assert motor.pending is None and '前馈 Kv' in motor.view['message']

    motor.sendMotorQuery('GETFF')
    reply(motor, 'GETFF', 'ERR,4')
    assert motor.view['ffSupported'] is False
    assert motor.view['feedforward'] == []
    assert not motor.view['canSetFf']


def test_step_done_syncs_feedforward_and_store_after_ping(tmp_path):
    worker, motor = ready_link(tmp_path)
    worker._motor_ping = True
    motor.queueFeedforwardSync()
    assert motor.pending is None
    motor.tick()
    assert motor.pending is None and motor.ff_sync_pending
    worker._motor_ping = False
    motor.tick()
    assert motor.pending is not None and motor.pending[1] == 'GETFF'
    reply(motor, 'GETFF', 'OK,4000,5000')
    assert motor.pending is not None and motor.pending[1] == 'GETSTORE'
    reply(motor, 'GETSTORE', 'OK,1,0,7,1,0,9')
    assert '板端 Kv 已刷新' in motor.view['message']
    assert 'RAM 未保存' in motor.view['message']


def test_control_flow_and_priority_stop(tmp_path):
    worker, motor = ready_link(tmp_path)
    sent = []
    worker._send_bytes = sent.append
    motor.target('20.00', '-20.00')
    worker._send_motor_request()
    assert sent[-1].endswith(b'TARGET,2000,-2000\n')
    reply(motor, 'TARGET', 'OK,1,0,1,0,2000,-2000,0,0,500')
    motor.start()
    worker._send_motor_request()
    assert sent[-1].endswith(b',START\n')
    reply(motor, 'START', 'OK,1,1,1,0,2000,-2000,0,0,500')
    worker._send_motor_request()
    assert sent[-1] == b'MCTL,1,0,PING\n'
    motor.target('0', '10')
    motor.stop()
    worker._send_motor_request()
    worker._send_motor_request()
    assert sent[-1].endswith(b',STOP\n')
    assert len(sent) == 4
    reply(motor, 'STOP', 'OK,1,0,1,0,2000,-2000,0,0,500')
    assert not motor.view['heartbeat']
    assert motor.local_config()['targets'] == [2000, -2000]


def test_send_motor_query_uses_incrementing_mctl_ids_and_rejects_unknown(tmp_path):
    worker, motor = ready_link(tmp_path)
    sent = []
    worker._send_bytes = sent.append
    first_id = int(motor.settings.value(motor.key('next'), '1'))

    motor.sendMotorQuery('GETPID')
    assert motor.pending is not None
    assert motor.pending[:2] == (first_id, 'GETPID')
    worker._send_motor_request()
    expected = f'MCTL,1,{first_id},GETPID\n'.encode('ascii')
    assert sent[-1] == expected
    reply(motor, 'GETPID', 'OK,A,2000,6000,0,200,20000,B,2000,6000,0,200,20000')

    next_id = int(motor.settings.value(motor.key('next'), '1'))
    assert next_id == (first_id + 1 if first_id < 0xffffffff else 1)
    motor.sendMotorQuery('DELETE_ALL')
    assert motor.pending is None
    assert int(motor.settings.value(motor.key('next'), '1')) == next_id
    assert sent[-1] == expected


def test_probe_deadzone_requires_valid_encoder_and_controls_heartbeat(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.probeDeadzone()
    assert motor.pending is None

    motor.board['enc'] = 1
    motor.probeDeadzone()
    assert motor.pending is not None and motor.pending[1] == 'PROBEDZ'
    reply(motor, 'PROBEDZ', 'OK,1,1,1,0,2000,2000,20,0,500')
    assert motor.view['board']['run'] == 1
    assert motor.view['heartbeat'] and worker._motor_ping

    motor.start_ack_at = time.monotonic() - .2
    motor.observe({'run': 0, 'enc': 1, 'fault': 0})
    assert not motor.view['heartbeat'] and not worker._motor_ping


def test_probe_turn_direction_starts_keepalive_and_stops_from_telemetry(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.probeTurnDirection()
    assert motor.pending is None

    motor.board['enc'] = 1
    motor.probeTurnDirection()
    assert motor.pending is not None and motor.pending[1] == 'PROBETURN'
    reply(motor, 'PROBETURN', 'OK,1,1,1,0,2000,2000,55,-55,500')
    assert motor.view['board']['run'] == 1
    assert motor.view['heartbeat'] and worker._motor_ping

    motor.start_ack_at = time.monotonic() - .2
    motor.observe({'run': 0, 'enc': 1, 'fault': 0})
    assert not motor.view['heartbeat'] and not worker._motor_ping


def test_motion_commands_and_keepalive_lifecycle(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.board['enc'] = 1
    sent = []
    worker._send_bytes = sent.append

    motor.resetOdometry()
    worker._send_motor_request()
    assert sent[-1].endswith(b',ODOMRESET\n')
    reply(motor, 'ODOMRESET', 'OK,1,0,1,0,0,0,0,0,500')

    motor.startMoveDistance(500, 20)
    worker._send_motor_request()
    assert sent[-1].endswith(b',MOVE,500,20\n')
    reply(motor, 'MOVE', 'OK,1,1,1,0,5800,5800,0,0,500')
    assert motor.view['heartbeat'] and worker._motor_ping

    motor.start_ack_at = time.monotonic() - .2
    motor.observe({'run': 0, 'enc': 1, 'fault': 0}, motion_active=True)
    assert motor.view['heartbeat'] and worker._motor_ping
    assert not motor.view['canEdit']
    assert not motor.view['canTarget'] and not motor.view['canTune']

    motor.observe({'run': 0, 'enc': 1, 'fault': 0}, motion_active=False)
    assert not motor.view['heartbeat'] and not worker._motor_ping


def test_turn_command_encodes_centidegrees_and_starts_heartbeat(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.board['enc'] = 1
    sent = []
    worker._send_bytes = sent.append

    motor.startTurnAngle(-90.25, 60)
    worker._send_motor_request()
    assert sent[-1].endswith(b',TURN,-9025,60\n')
    reply(motor, 'TURN', 'OK,1,1,1,0,-4800,4800,0,0,500')
    assert motor.view['heartbeat'] and worker._motor_ping


def test_line_track_command_encodes_options_and_keeps_heartbeat_until_motion_ends(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.board['enc'] = 1
    sent = []
    worker._send_bytes = sent.append

    motor.startLineTrack(30, 18.0, 1.2, True, True, 600, 2)
    worker._send_motor_request()
    assert sent[-1].endswith(b',TRACK,30,1800,120,3,600,2\n')
    reply(motor, 'TRACK', 'OK,1,1,1,0,2000,2000,0,0,500')
    assert motor.view['heartbeat'] and worker._motor_ping

    motor.start_ack_at = time.monotonic() - .2
    motor.observe({'run': 0, 'enc': 1, 'fault': 0}, motion_active=True)
    assert motor.view['heartbeat'] and worker._motor_ping
    assert not motor.view['canTarget'] and not motor.view['canTune']

    motor.observe({'run': 0, 'enc': 1, 'fault': 0}, motion_active=False)
    assert not motor.view['heartbeat'] and not worker._motor_ping


def test_line_track_requires_ready_encoder_and_rejects_bad_ranges(tmp_path):
    worker, motor = ready_link(tmp_path)
    previous_command = worker._motor_command
    motor.startLineTrack(30, 18.0, 1.2, True, False, 600, 0)
    assert motor.pending is None
    assert worker._motor_command == previous_command

    motor.board['enc'] = 1
    motor.startLineTrack(101, 18.0, 1.2, True, False, 600, 0)
    assert motor.pending is None
    assert worker._motor_command == previous_command

    motor.startLineTrack(30, 18.0, 1.2, False, False, 600, 1)
    assert motor.pending is not None and motor.pending[1] == 'TRACK'
    assert worker._motor_command[0].endswith(b',TRACK,30,1800,120,0,600,1\n')


def test_line_track_accepts_five_cms_and_adaptive_flag_bits(tmp_path):
    for suffix, active_high, invert_steer, expected_flags in (
            ('flags4', False, False, 4), ('flags7', True, True, 7)):
        worker, motor = ready_link(tmp_path / suffix)
        motor.board['enc'] = 1
        sent = []
        worker._send_bytes = sent.append
        motor.startLineTrack(5, 18.0, 1.2, active_high, invert_steer, 600, 0, True)
        worker._send_motor_request()
        assert sent[-1].endswith(
            f',TRACK,5,1800,120,{expected_flags},600,0\n'.encode('ascii'))
        reply(motor, 'TRACK', 'OK,1,1,1,0,500,500,0,0,500')

    worker, motor = ready_link(tmp_path / 'reject2')
    motor.board['enc'] = 1
    previous_command = worker._motor_command
    motor.startLineTrack(2, 18.0, 1.2, True, False, 600, 0, True)
    assert motor.pending is None
    assert worker._motor_command == previous_command
    assert '3～100 cm/s' in motor.view['message']


def test_run_sequence_sends_clear_adds_in_order_and_enables_keepalive(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.board['enc'] = 1
    sent = []
    worker._send_bytes = sent.append
    steps = [
        dict(type='TRACK', speedCms=5, kp=18.0, kd=1.2, activeHigh=True,
             invertSteer=False, adaptive=True, lostMs=600, stopJunctions=1),
        dict(type='MOVE', distanceMm=100, speedCms=20),
        dict(type='TURN', deltaDeg=-90, maxRpm=60),
    ]

    motor.runSequence(steps)
    worker._send_motor_request()
    assert sent[-1].endswith(b',SEQCLEAR\n')
    reply(motor, 'SEQCLEAR', 'OK,1,0,1,0,0,0,0,0,500')
    worker._send_motor_request()
    assert sent[-1].endswith(b',SEQADD,TRACK,5,1800,120,5,600,1\n')
    reply(motor, 'SEQADD', 'OK,1,0,1,0,0,0,0,0,500')
    worker._send_motor_request()
    assert sent[-1].endswith(b',SEQADD,MOVE,100,20\n')
    reply(motor, 'SEQADD', 'OK,1,0,1,0,0,0,0,0,500')
    worker._send_motor_request()
    assert sent[-1].endswith(b',SEQADD,TURN,-9000,60\n')
    reply(motor, 'SEQADD', 'OK,1,0,1,0,0,0,0,0,500')
    worker._send_motor_request()
    assert sent[-1].endswith(b',SEQSTART\n')
    reply(motor, 'SEQSTART', 'OK,1,1,1,0,0,0,0,0,500')
    assert motor.view['heartbeat'] and worker._motor_ping

    motor.start_ack_at = time.monotonic() - .2
    motor.observe({'run': 0, 'enc': 1, 'fault': 0}, motion_active=True)
    assert motor.view['heartbeat'] and worker._motor_ping
    motor.observe({'run': 0, 'enc': 1, 'fault': 0}, motion_active=False)
    assert not motor.view['heartbeat'] and not worker._motor_ping


def test_run_sequence_rejects_bad_steps_without_sending_clear(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.board['enc'] = 1
    command_before = worker._motor_command
    motor.runSequence([dict(type='WAIT', durationMs=49)])
    assert motor.pending is None
    assert worker._motor_command == command_before
    assert '输入超出范围' in motor.view['message']

    motor.runSequence([dict(type='TRACK', speedCms=2, kp=18.0, kd=1.2,
                            activeHigh=True, invertSteer=False, lostMs=600,
                            stopJunctions=0)])
    assert motor.pending is None
    assert worker._motor_command == command_before
    assert '3～100 cm/s' in motor.view['message']

    motor.runSequence([dict(type='MOVE', distanceMm=100, speedCms=20)] * 17)
    assert motor.pending is None
    assert worker._motor_command == command_before


def test_run_sequence_track_defaults_to_fixed_pd(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.board['enc'] = 1
    motor.runSequence([dict(type='TRACK', speedCms=5, kp=18.0, kd=1.2,
                            activeHigh=True, invertSteer=False, lostMs=600,
                            stopJunctions=0)])
    assert motor.flow[0] == ('SEQADD', ('TRACK', 5, 1800, 120, 1, 600, 0))


def test_sync_encoder_and_store_reads_sequentially(tmp_path):
    worker, motor = ready_link(tmp_path)
    assert motor.syncEncoderAndStore()
    assert motor.pending is not None and motor.pending[1] == 'GETENC'
    reply(motor, 'GETENC', 'OK,1768,1768,1,0,20,30,0,0')
    assert motor.encoder[:4] == [1768, 1768, 1, 0]
    assert motor.pending is not None and motor.pending[1] == 'GETSTORE'
    reply(motor, 'GETSTORE', 'OK,1,1,7,1,0,9')
    assert motor.pending is None
    assert motor.store == [1, 1, 7, 1, 0, 9]
    assert motor.view['flashSyncStatus'] == '已存 Flash'


def test_calibrate_encoder_by_distance_applies_and_saves(tmp_path):
    worker, motor = ready_link(tmp_path)
    sent = []
    worker._send_bytes = sent.append
    motor.calibrateEncoderByDistance(-1200.0, 100.0)
    assert motor.view['message'] == '已按实测距离校准编码器：A=2122, B=2122 脉冲/圈，正在写入 Flash'
    assert motor.pending is not None and motor.pending[1] == 'SETENC'
    worker._send_motor_request()
    assert sent[-1].endswith(b',SETENC,2122,2122,0,0\n')
    reply(motor, 'SETENC', 'OK,2122,2122,0,0,0,0,0,0')
    assert motor.pending is not None and motor.pending[1] == 'SAVE'
    request, _, started = motor.pending
    motor.receive(f'MCTL,1,{request},SAVE,OK,4,2', started + .2)
    assert motor.pending is not None and motor.pending[1] == 'ODOMRESET'
    assert motor.encoder[:4] == [2122, 2122, 0, 0]
    assert motor.view['flashSyncStatus'] == '已存 Flash'


def test_calibrate_encoder_by_distance_rejects_boundaries(tmp_path):
    worker, motor = ready_link(tmp_path)
    command_before = worker._motor_command
    for odom_mm, actual_cm in ((49.9, 10.0), (500.0, 4.9), (500.0, 1000.1),
                               (500.0, 5.0)):
        motor.calibrateEncoderByDistance(odom_mm, actual_cm)
        assert motor.pending is None
        assert worker._motor_command == command_before
    assert 'CPR 须为 100～10000' in motor.view['message']


def test_timeout_queries_without_retry_and_stale_response_ignored(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.target('1', '2')
    rid, action, _ = motor.pending
    motor.pending = (rid, action, time.monotonic() - 1)
    motor.tick()
    assert motor.pending[1] == 'STATUS'
    motor.receive(f'MCTL,1,{rid},TARGET,OK,1,0,1,0,100,200,0,0,500', time.monotonic())
    assert not motor.view['statusKnown']
    reply(motor, 'STATUS', 'OK,1,0,1,0,100,200,0,0,500')
    assert motor.view['board']['a'] == 100


def test_motor_frames_share_control_stream(tmp_path):
    parser = ControlLines()
    assert parser.feed(b'IMU,data\nMCTL,1,1,STA') == []
    assert parser.feed(b'TUS,ERR,5\r\nIERR,1,1,2009,0\n') == [
        'MCTL,1,1,STATUS,ERR,5', 'IERR,1,1,2009,0']
    assert '电机运行中' in describe(2009)


def test_worker_boot_signal_resets_motor_state_and_requeries(tmp_path):
    class ReadableConnection:
        def __init__(self, payload):
            self.payload = payload

        @property
        def in_waiting(self):
            return len(self.payload)

        def read(self, size):
            data, self.payload = self.payload[:size], self.payload[size:]
            return data

    worker, motor = ready_link(tmp_path)
    worker.motorControlReceived.connect(motor.receive, Qt.ConnectionType.DirectConnection)
    motor.target('20', '-20')
    reply(motor, 'TARGET', 'OK,1,0,1,0,2000,-2000,0,0,500')
    motor.start()
    reply(motor, 'START', 'OK,1,1,1,0,2000,-2000,0,0,500')
    assert motor.heartbeat
    worker.set_motor_ping(True)

    worker._serial = ReadableConnection(b'BOOT IMU_CAL_V1 init=0 code=0\n')
    assert worker._poll_serial()

    assert worker._motor_ping is False
    assert not motor.heartbeat
    assert motor.board is None and motor.pid is None and motor.encoder is None
    assert motor.pending is not None and motor.pending[1] == 'STATUS'


def test_observe_preserves_all_encoder_status_values(tmp_path):
    _, motor = ready_link(tmp_path)
    for encoder_status in (2, 3):
        motor.observe({'run': 0, 'enc': encoder_status, 'fault': 0})
        assert motor.board['enc'] == encoder_status


def test_restore_uses_confirmed_values_and_never_starts(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.setPid('1.800', '5.000', '0', '40', '120')
    assert motor.pending is None
    motor.setDeadzone('20', '25', '30', '35')
    reply(motor, 'SETDZ', 'OK,20,25,30,35')
    motor.setPid('1.800', '5.000', '0', '40', '120')
    reply(motor, 'SETPID', 'OK,A,1800,5000,0,40,12000,B,1800,5000,0,40,12000')
    motor.setEncoder('1768', '1768', False, True)
    reply(motor, 'SETENC', 'OK,1768,1768,0,1,0,0,0,0')
    motor.target('20', '-20')
    reply(motor, 'TARGET', 'OK,1,0,1,0,2000,-2000,0,0,500')

    # 模拟板端重启后的当前上限和死区。
    motor.deadzone = [50, 50, 50, 50]
    motor.pid = dict.fromkeys(('A', 'B'), [2000, 6000, 0, 200, 20000])
    motor.restore()
    sent = []
    worker._send_bytes = sent.append
    for action, body in (
        ('TARGET', 'OK,1,0,1,0,0,0,0,0,500'),
        ('SETDZ', 'OK,39,39,39,39'),
        ('SETPID', 'OK,A,1800,5000,0,40,12000,B,1800,5000,0,40,12000'),
        ('SETDZ', 'OK,20,25,30,35'),
        ('SETENC', 'OK,1768,1768,0,1,0,0,0,0'),
        ('TARGET', 'OK,1,0,1,0,2000,-2000,0,0,500'),
    ):
        worker._send_motor_request()
        reply(motor, action, body)
    assert sent[0].endswith(b',TARGET,0,0\n')
    assert sent[1].endswith(b',SETDZ,39,39,39,39\n')
    assert sent[2].endswith(b',SETPID,AB,1800,5000,0,40,12000\n')
    assert sent[-1].endswith(b',TARGET,2000,-2000\n')
    assert motor.pending is None and not motor.view['heartbeat']
    assert motor.local_config()['targets'] == [2000, -2000]


def test_legacy_asymmetric_pid_requires_explicit_choice(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.save_config({'pid': {'A': [1800, 5000, 0, 150, 12000],
                                'B': [2000, 6000, 0, 200, 20000]}})
    assert motor.view['legacyConflict']
    motor.restore()
    assert motor.pending is None
    motor.restore('A')
    reply(motor, 'TARGET', 'OK,1,0,1,0,0,0,0,0,500')
    reply(motor, 'SETPID', 'OK,A,1800,5000,0,150,12000,B,1800,5000,0,150,12000')
    reply(motor, 'TARGET', 'OK,1,0,1,0,0,0,0,0,500')
    assert motor.local_config()['shared_pid'] == [1800, 5000, 0, 150, 12000]
    assert not motor.view['legacyConflict']


def test_saved_profiles_can_be_read_after_disconnect_and_restart(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.setPid('1.8', '5', '0', '150', '120')
    reply(motor, 'SETPID', 'OK,A,1800,5000,0,150,12000,B,1800,5000,0,150,12000')
    motor.link(False)
    offline = MotorControlModel(worker)
    offline.settings = QSettings(str(tmp_path / 'motor.ini'), QSettings.Format.IniFormat)
    offline.settings.setValue('434f4d32/next', '7')
    assert offline.savedProfiles() == {'COM_TEST': {'shared_pid': [1800, 5000, 0, 150, 12000]}}
    assert not offline.view['canTune']


def test_apply_and_save_waits_for_apply_ok(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.setDeadzone('45', '48', '52', '55', True)
    assert worker._motor_command[0].endswith(b',SETDZ,45,48,52,55\n')
    reply(motor, 'SETDZ', 'ERR,6')
    assert motor.pending is None
    assert '保存请求未发送' in motor.view['saveStatus']

    motor.setDeadzone('45', '48', '52', '55', True)
    reply(motor, 'SETDZ', 'OK,45,48,52,55')
    assert worker._motor_command[0].endswith(b',SAVE\n')
    request, _, started = motor.pending
    motor.receive(f'MCTL,1,{request},SAVE,OK,4,2', started + .2)
    assert '相同记录' in motor.view['saveStatus']
    assert not motor.view['late']
    assert '上电使用默认值' in motor.view['storeText']
    assert motor.local_config()['deadzone'] == [45, 48, 52, 55]


def test_save_timeout_requires_matching_record(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.saveBoard()
    request, action, _ = motor.pending
    motor.pending = (request, action, time.monotonic() - .50)
    motor.tick()
    assert motor.pending[1] == 'SAVE'
    motor.pending = (request, action, time.monotonic() - 1.01)
    motor.tick()
    assert motor.pending[0] != request
    reply(motor, 'GETSTORE', f'OK,2,1,1,1,0,{request-1}')
    assert '未能确认本次' in motor.view['saveStatus']

    motor.saveBoard()
    request, action, _ = motor.pending
    motor.pending = (request, action, time.monotonic() - 1.01)
    motor.tick()
    reply(motor, 'GETSTORE', f'OK,2,1,2,1,0,{request}')
    assert '已核实板端保存成功' in motor.view['saveStatus']


def test_reboot_checks_all_persisted_fields(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.saveBoard()
    motor.receive('BOOT IMU_CAL_V1 init=0 code=0', time.monotonic())
    reply(motor, 'STATUS', 'OK,1,0,1,0,0,0,0,0,500')
    reply(motor, 'GETPID', 'OK,A,2000,6000,0,200,20000,B,2000,6000,0,200,20000')
    reply(motor, 'GETENC', 'OK,1768,1768,0,0,1,2,0,0')
    reply(motor, 'GETDZ', 'OK,50,50,50,50')
    reply(motor, 'GETFF', 'OK,2800,2800')
    reply(motor, 'GETSTORE', 'OK,1,1,1,0,0,0')
    assert '读回参数与待保存值一致' in motor.view['saveStatus']
    assert motor.view['flashSyncStatus'] == '已存 Flash'
    assert motor.view['board']['a'] == 0 and not motor.view['heartbeat']


def test_legacy_storage_probe_keeps_ram_tuning(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.query()
    reply(motor, 'STATUS', 'OK,1,0,1,0,0,0,0,0,500')
    reply(motor, 'GETPID', 'OK,A,2000,6000,0,200,20000,B,2000,6000,0,200,20000')
    reply(motor, 'GETENC', 'OK,1768,1768,0,0,0,0,0,0')
    reply(motor, 'GETDZ', 'OK,50,50,50,50')
    reply(motor, 'GETFF', 'ERR,4')
    reply(motor, 'GETSTORE', 'ERR,4')
    assert motor.view['canTune'] and not motor.view['canSave']
    assert motor.view['flashSyncStatus'] == '不支持保存'


def test_linear_speed_target_and_limit_use_existing_wire_units(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.target('20', '-20', True)
    assert worker._motor_command[0].endswith(b',TARGET,5876,-5876\n')
    reply(motor, 'TARGET', 'OK,1,0,1,0,5876,-5876,0,0,500')
    motor.target('68.100', '0', True)
    assert motor.pending is None
    motor.target(motor.speedText(20000), motor.speedText(-20000), True)
    assert worker._motor_command[0].endswith(b',TARGET,20000,-20000\n')
    reply(motor, 'TARGET', 'OK,1,0,1,0,20000,-20000,0,0,500')
    motor.setPid('2', '6', '0', '200', motor.speedText(20000), False, True)
    assert worker._motor_command[0].endswith(b',SETPID,AB,2000,6000,0,200,20000\n')


def test_pid_protocol_upper_bounds_and_large_deadzone_values(tmp_path):
    worker, motor = ready_link(tmp_path)

    motor.setPid('2', '6', '0', '1000', '655.35')
    assert worker._motor_command[0].endswith(b',SETPID,AB,2000,6000,0,1000,65535\n')
    reply(motor, 'SETPID',
          'OK,A,2000,6000,0,1000,65535,B,2000,6000,0,1000,65535')
    assert motor.pid['A'] == [2000, 6000, 0, 1000, 65535]


    motor.setDeadzone('250', '250', '250', '250')
    assert worker._motor_command[0].endswith(b',SETDZ,250,250,250,250\n')
    reply(motor, 'SETDZ', 'OK,250,250,250,250')
    assert motor.deadzone == [250, 250, 250, 250]

    motor.issue('GETDZ')
    reply(motor, 'GETDZ', 'OK,250,251,252,253')
    assert motor.deadzone == [250, 251, 252, 253]

    motor.issue('GETPID')
    rid, action, started = motor.pending
    motor.receive(
        f'MCTL,1,{rid},{action},OK,A,2000,6000,0,1000,65535,B,2000,6000,0,1000,65535',
        started + .012,
    )
    assert motor.pid['A'] == [2000, 6000, 0, 1000, 65535]


def test_control_latency_reports_host_and_round_trip_segments(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.target('20', '-20')
    request, action, started = motor.pending
    sent_at = started + .004
    received_at = sent_at + .009

    motor.receive(
        f'MCTL,1,{request},{action},OK,1,0,1,0,2000,-2000,0,0,500',
        received_at,
        sent_at,
    )

    assert motor.latency.startswith('TARGET · 总 13.00 ms')
    assert '主机 4.00 ms + 链路/板端 9.00 ms' in motor.latency
    assert not motor.late

    motor.target('21', '-21')
    request, action, started = motor.pending
    sent_at = started + .005
    motor.receive(
        f'MCTL,1,{request},{action},OK,1,0,1,0,2100,-2100,0,0,500',
        sent_at + .060,
        sent_at,
    )
    assert motor.late
    assert '超过 50 ms' in motor.latency


def test_target_and_connection_revisions_track_ack_and_link_changes(tmp_path):
    _, motor = ready_link(tmp_path)
    initial_target_revision = motor.view['targetRevision']
    initial_connection_revision = motor.view['connectionRevision']

    motor.target('5', '-5')
    reply(motor, 'TARGET', 'OK,1,0,1,0,500,-500,0,0,500')
    assert motor.view['targetRevision'] == initial_target_revision + 1

    motor.link(False, 'COM_TEST')
    assert motor.view['connectionRevision'] == initial_connection_revision + 1
    assert not motor.view['targetPending']


def test_board_speed_snapshot_uses_wire_values_and_hides_invalid_feedback(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.readSpeed()
    assert worker._motor_command[0].endswith(b',GETSPEED\n')
    reply(motor, 'GETSPEED', 'OK,6499,12500,1,65,200000,39270,7854,-200000,-39270,-7854')
    data = motor.view['speedSnapshot']
    assert (data['targetA'], data['rawA'], data['filteredA']) == ('20.0000', '3.9270', '0.7854')
    assert (data['targetB'], data['rawB'], data['filteredB']) == ('-20.0000', '-3.9270', '-0.7854')
    assert (data['sampleUs'], data['intervalUs'], data['wheelMm']) == ('6499', '12500', 65)
    motor.readSpeed()
    reply(motor, 'GETSPEED', 'OK,6499,12500,2,65,200000,0,0,-200000,0,0')
    assert motor.view['speedSnapshot']['filteredB'] == '—'
    assert '过期' in motor.view['speedStatus']


def test_board_speed_snapshot_accepts_custom_wheel_diameter_with_warning(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.readSpeed()
    reply(motor, 'GETSPEED', 'OK,7000,12500,1,80,150000,30000,25000,-150000,-30000,-25000')

    assert motor.pending is None
    assert motor.view['speedSnapshot']['wheelMm'] == 80
    assert motor.view['speedSnapshot']['targetA'] == '15.0000'
    assert '轮径 80 mm' in motor.view['speedStatus']
    assert '默认 65 mm 不一致' in motor.view['speedStatus']


def test_board_speed_query_failure_leaves_motor_control_available(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.readSpeed()
    reply(motor, 'GETSPEED', 'ERR,4')
    assert motor.view['canTarget']
    assert '不支持' in motor.view['speedStatus']
    motor.readSpeed()
    rid, action, _ = motor.pending
    motor.pending = (rid, action, time.monotonic() - 1)
    motor.tick()
    assert motor.pending is None and motor.view['canTarget']
    assert '超时' in motor.view['speedStatus']


def test_ramp_to_zero_keeps_running_until_drive_stop(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.decelerate()
    assert motor.pending is None
    motor.target('20', '20', True)
    reply(motor, 'TARGET', 'OK,1,0,1,0,5876,5876,0,0,500')
    assert '待机' in motor.view['message']
    motor.start()
    reply(motor, 'START', 'OK,1,1,1,0,5876,5876,0,0,500')
    motor.decelerate()
    assert worker._motor_command[0].endswith(b',TARGET,0,0\n')
    reply(motor, 'TARGET', 'OK,1,1,1,0,0,0,42,44,500')
    assert '按斜坡减速' in motor.view['message']
    assert motor.view['board']['run'] == 1 and motor.view['heartbeat']
    motor.stop()
    assert worker._motor_stop.endswith(b',STOP\n')
    reply(motor, 'STOP', 'OK,1,0,1,0,0,0,0,0,500')
    assert '驱动已关闭' in motor.view['message']
    assert not motor.view['heartbeat']


def test_encoder_cpr_status_highlights_flash_mismatch_and_minor_offset():
    from models.motor_control_model import describe_encoder_cpr

    text, level = describe_encoder_cpr([1768, 1768, 0, 0, 0, 0, 0, 0], [1, 1, 3, 1, 0, 1])
    assert level == 'match' and '1768' in text and '一致' in text

    text, level = describe_encoder_cpr([1762, 1771, 0, 0, 0, 0, 0, 0], [1, 1, 3, 1, 0, 1])
    assert level == 'minor' and '1762' in text and '1771' in text and '微调差异' in text

    text, level = describe_encoder_cpr([422, 422, 0, 0, 0, 0, 0, 0], [1, 1, 3, 1, 0, 1])
    assert level == 'mismatch' and '422' in text and '1768' in text and 'Flash 保留了旧参数' in text


def test_calibration_wizard_flow_pause_continue_and_apply_all(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.startMotorCalibrationWizard(True, 40, 160)
    assert motor.wizardState == 'running' and motor.wizardStep == 1
    assert motor.pending is not None and motor.pending[1] == 'PROBEDZ'
    reply(motor, 'PROBEDZ', 'OK')
    motor.pending = None

    motor.observe({'enc': 1, 'run': 0, 'fault': 0, 'deadzone_probe': {'state': 1}})
    motor.observe({'enc': 1, 'run': 0, 'fault': 0, 'deadzone_probe': {'state': 2, 'recommended': [80, 82, 84, 86]}})
    assert motor.pending is not None and motor.pending[1] == 'SETDZ'
    reply(motor, 'SETDZ', 'OK,80,82,84,86')
    assert motor.wizardStep == 2
    assert motor.pending is not None and motor.pending[1] == 'PROBETURN'
    reply(motor, 'PROBETURN', 'OK')

    motor.observe({'enc': 1, 'run': 0, 'fault': 0, 'turn_probe': {'state': 1}})
    motor.observe({'enc': 1, 'run': 0, 'fault': 0, 'turn_probe': {'state': 2}})
    assert motor.wizardStep == 3 and motor.wizardState == 'paused'
    motor.pending = None

    motor.continueCalibrationWizard()
    assert motor.wizardState == 'running'

    motor.observe({'enc': 1, 'run': 0, 'fault': 0, 'step_id': {'state': 1}})
    motor.observe({'enc': 1, 'run': 0, 'fault': 0, 'step_id': {'state': 2}})
    assert motor.wizardStep == 4 and motor.wizardState == 'done'
    motor.pending = None

    motor.applyAllAndSave(0.8, 25.0, 0.0, 600, 40.0, 3.27, 3.27)
    assert motor.pending is not None and motor.pending[1] == 'SETPID'
    reply(motor, 'SETPID', 'OK,A,800,25000,0,600,11753,B,800,25000,0,600,11753')
    assert motor.pending is not None and motor.pending[1] == 'SETFF'
    reply(motor, 'SETFF', 'OK,3270,3270')
    assert motor.pending is not None and motor.pending[1] == 'SAVE'
    reply(motor, 'SAVE', 'OK,4,2')
    assert motor.pending is not None and motor.pending[1] == 'GETSTORE'
    reply(motor, 'GETSTORE', 'OK,1,1,4,2,0,1')

    motor.startMotorCalibrationWizard(True, 40, 160)
    motor.cancelCalibrationWizard()
    assert motor.wizardState == 'idle' and motor.wizardStep == 0


def test_serial_model_end_to_end_wizard_from_raw_frames(tmp_path):
    from models.imu_model import ImuModel
    from models.serial_model import SerialModel
    sm = SerialModel(ImuModel(), tmp_path)
    try:
        mc = sm._motor_control
        mc.connected = True
        mc.deadzone = [50, 50, 50, 50]
        mc.encoder = [1768, 1768, 0, 0, 0, 0, 0, 0]

        mc.startMotorCalibrationWizard(True, 40, 160)
        assert mc.wizardState == 'running' and mc.wizardStep == 1
        reply(mc, 'PROBEDZ', 'OK')
        mc.pending = None

        # 模拟真实串口先收到 state=1 再收到 MDZ DONE 帧触发 MotorModel.changed
        sm._motor.deadzone_probe = {'state': 1}
        sm._motor.changed.emit()
        sm._motor.deadzone_probe = {'state': 2, 'recommended': [80, 82, 84, 86]}
        sm._motor.changed.emit()
        assert mc.wizardStep == 2
        assert mc.pending is not None and mc.pending[1] == 'SETDZ'

        # 模拟 MDZ FAILED 立即报失败退出并展示中文原因（兼容 fail_reason 与 failReason）
        mc.pending = None
        mc.flow.clear()
        mc.startMotorCalibrationWizard(True, 40, 160)
        reply(mc, 'PROBEDZ', 'OK')
        sm._motor.deadzone_probe = {'state': 3, 'fail_reason': 2}
        sm._motor.changed.emit()
        assert mc.wizardState == 'failed' and '编码器检测到反方向位移' in mc.wizardMessage

        mc.pending = None
        mc.flow.clear()
        mc.startMotorCalibrationWizard(True, 40, 160)
        reply(mc, 'PROBEDZ', 'OK')
        sm._motor.deadzone_probe = {'state': 3, 'failReason': 1}
        sm._motor.changed.emit()
        assert mc.wizardState == 'failed' and '未起转' in mc.wizardMessage
    finally:
        sm.shutdown()


def test_wizard_queues_stepid_behind_pending_getstore_and_fails_on_err(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.wizard_state = 'paused'
    motor.wizard_step = 3
    motor._wizard_base_delta = 40
    motor._wizard_step_delta = 160

    # 模拟 pending 正在执行 GETSTORE 时点击继续 STEPID
    motor.issue('GETSTORE')
    assert motor.pending is not None and motor.pending[1] == 'GETSTORE'

    motor.continueCalibrationWizard()
    assert motor.wizardState == 'running'
    assert motor.pending[1] == 'GETSTORE'
    assert any(a == 'STEPID' for a, _ in motor.flow)

    # GETSTORE 完成后队列自动发出 STEPID
    reply(motor, 'GETSTORE', 'OK,2,0,0,0,0,0')
    assert motor.pending is not None and motor.pending[1] == 'STEPID'

    # 模拟 STEPID 收到 ERR 回包，向导立即置为 failed
    reply(motor, 'STEPID', 'ERR,3')
    assert motor.wizardState == 'failed' and '失败' in motor.wizardMessage


def test_start_line_track_with_and_without_reset(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.observe({'enc': 1, 'run': 0, 'fault': 0})
    # 勾选启动前清零：先发 ODOMRESET，再发 TRACK
    motor.startLineTrack(25, 1.2, 0.2, True, False, 500, 1, False, True)
    assert motor.pending is not None and motor.pending[1] == 'ODOMRESET'
    assert any(a == 'TRACK' for a, _ in motor.flow)

    # 未勾选：直接发 TRACK
    motor.pending = None
    motor.flow.clear()
    motor.startLineTrack(25, 1.2, 0.2, True, False, 500, 1, False, False)
    assert motor.pending is not None and motor.pending[1] == 'TRACK'


def test_apply_all_and_save_wizard_step4_done(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.applyAllAndSave(0.8, 25.0, 0.0, 600, 40.0, 3.27, 3.27)
    assert motor.wizardState == 'running' and motor.wizardStep == 4
    assert motor.pending is not None and motor.pending[1] == 'SETPID'
    assert b',SETPID,AB,' in worker._motor_command[0]
    assert len(worker._motor_command[0].decode().strip().split(',')) == 10
    reply(motor, 'SETPID', 'OK,A,800,25000,0,600,11753,B,800,25000,0,600,11753')
    assert motor.pending is not None and motor.pending[1] == 'SETFF'
    reply(motor, 'SETFF', 'OK,3270,3270')
    assert motor.pending is not None and motor.pending[1] == 'SAVE'
    reply(motor, 'SAVE', 'OK,4,2')
    assert motor.pending is not None and motor.pending[1] == 'GETSTORE'
    reply(motor, 'GETSTORE', 'OK,1,1,4,2,0,1')
    assert motor.wizardState == 'done'
    assert motor._wizard_cmd_action == ''
    assert '步骤 4/4 完成' in motor.wizardMessage
    # 完成后可再次启动标定向导
    motor.startMotorCalibrationWizard(True, 40, 160)
    assert motor.wizardState == 'running' and motor.wizardStep == 1


def test_apply_all_and_save_wizard_step4_fails_on_err(tmp_path):
    for fail_action in ('SETPID', 'SETFF', 'SAVE'):
        _, motor = ready_link(tmp_path)
        motor.applyAllAndSave(0.8, 25.0, 0.0, 600, 40.0, 3.27, 3.27)
        if fail_action == 'SETPID':
            reply(motor, 'SETPID', 'ERR,3')
        elif fail_action == 'SETFF':
            reply(motor, 'SETPID', 'OK,A,800,25000,0,600,11753,B,800,25000,0,600,11753')
            reply(motor, 'SETFF', 'ERR,3')
        else:
            reply(motor, 'SETPID', 'OK,A,800,25000,0,600,11753,B,800,25000,0,600,11753')
            reply(motor, 'SETFF', 'OK,3270,3270')
            reply(motor, 'SAVE', 'ERR,7')
        assert motor.wizardState == 'failed'
        assert motor._wizard_cmd_action == ''
        assert '步骤 4/4 失败' in motor.wizardMessage


def test_apply_all_and_save_with_deadzone_serial_queue(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.applyAllAndSave(0.8, 25.0, 0.0, 600, 40.0, 3.27, 3.27, 75, 75, 80, 80)
    assert motor.wizardState == 'running' and motor.wizardStep == 4
    assert motor.pending is not None and motor.pending[1] == 'SETDZ'
    assert b',SETDZ,75,75,80,80' in worker._motor_command[0]
    reply(motor, 'SETDZ', 'OK,75,75,80,80')
    assert motor.pending is not None and motor.pending[1] == 'SETPID'
    assert b',SETPID,AB,' in worker._motor_command[0]
    reply(motor, 'SETPID', 'OK,A,800,25000,0,600,11753,B,800,25000,0,600,11753')
    assert motor.pending is not None and motor.pending[1] == 'SETFF'
    reply(motor, 'SETFF', 'OK,3270,3270')
    assert motor.pending is not None and motor.pending[1] == 'SAVE'
    reply(motor, 'SAVE', 'OK,5,2')
    assert motor.pending is not None and motor.pending[1] == 'GETSTORE'
    reply(motor, 'GETSTORE', 'OK,1,1,5,2,0,1')
    assert motor.wizardState == 'done'
    assert '步骤 4/4 完成' in motor.wizardMessage


def test_track_gyro_kd_protocol_and_legacy_fallback(tmp_path):
    worker, motor = ready_link(tmp_path)
    motor.queryTrackGyro()
    assert motor.pending is not None and motor.pending[1] == 'GETTRKGYRO'
    reply(motor, 'GETTRKGYRO', 'OK,60')
    assert motor.view['trackGyroKdM'] == 60
    assert motor.view['trackGyroKdText'] == '0.060'

    motor.setTrackGyroKd('1.500')
    assert motor.pending is None and '0.000～1.000' in motor.message

    motor.setTrackGyroKd('0.125')
    assert motor.pending is not None and motor.pending[1] == 'SETTRKGYRO'
    assert worker._motor_command[0].endswith(b',SETTRKGYRO,125\n')
    reply(motor, 'SETTRKGYRO', 'OK,125')
    assert motor.view['trackGyroKdM'] == 125

    # 旧固件 ERR,4 静默降级且不中断后续队列
    motor.flow.append(('GETSTORE', ()))
    motor.issue('GETTRKGYRO')
    reply(motor, 'GETTRKGYRO', 'ERR,4')
    assert motor.view['trackGyroSupported'] is False
    assert motor.pending is not None and motor.pending[1] == 'GETSTORE'


def test_start_line_track_queues_behind_ball_when_no_reset(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.observe({'enc': 1, 'run': 0, 'fault': 0})
    motor.setBallTargetMm(0.0)
    assert motor.pending is not None and motor.pending[1] == 'BALLSET'
    motor.startLineTrack(25, 12.0, 1.0, True, False, 600, 0, False, False)
    assert motor.pending[1] == 'BALLSET'
    assert any(a == 'TRACK' for a, _ in motor.flow)


def test_apply_all_and_save_orders_setpid_before_setdz_when_raising_limit(tmp_path):
    _, motor = ready_link(tmp_path)
    # ready_link 默认板端 duty_limit=200，这里死区为 250 >= 200 且新上限 800
    motor.applyAllAndSave(0.8, 4.5, 0.0, 800, 75.0, 2.8, 2.8, 250, 250, 250, 250)
    assert motor.pending is not None and motor.pending[1] == 'SETPID'
    reply(motor, 'SETPID', 'OK,A,800,4500,0,800,22037,B,800,4500,0,800,22037')
    assert motor.pending is not None and motor.pending[1] == 'SETDZ'
    reply(motor, 'SETDZ', 'OK,250,250,250,250')
    assert motor.pending is not None and motor.pending[1] == 'SETFF'
    reply(motor, 'SETFF', 'OK,2800,2800')
    assert motor.pending is not None and motor.pending[1] == 'SAVE'
    reply(motor, 'SAVE', 'OK,6,1')
    assert motor.pending is not None and motor.pending[1] == 'GETSTORE'
    reply(motor, 'GETSTORE', 'OK,1,1,6,1,0,1')
    assert motor.wizardState == 'done'

    # 死区大于等于新上限时应立即拒绝
    motor.applyAllAndSave(0.8, 4.5, 0.0, 200, 75.0, 2.8, 2.8, 250, 250, 250, 250)
    assert motor.wizardState == 'failed' and '死区须小于 PWM 上限' in motor.wizardMessage


def test_arc_command_and_custom_sequence_16_steps_and_json(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.board['enc'] = 1
    motor.startArc(300, 90.0, 20)
    assert motor.pending is not None and motor.pending[1] == 'ARC'
    reply(motor, 'ARC', 'OK,1,1,0,0,0,0,0,0')
    motor.pending = None
    motor.board['run'] = 0
    motor.board['enc'] = 1

    steps = [{'type': 'ARC', 'radiusMm': 300, 'deltaDeg': 90, 'speedCms': 20}]
    steps.extend({'type': 'WAIT', 'durationMs': 50} for _ in range(11))
    motor.runSequence(steps, False)
    assert motor.pending is not None and motor.pending[1] == 'SEQCLEAR'
    assert motor.flow[0] == ('SEQADD', ('ARC', 300, 9000, 20))
    assert motor.flow[-1] == ('SEQSTART', ())
    motor.stop()
    assert len(motor.flow) == 0

    motor.pending = None
    motor.board['run'] = 0
    motor.board['enc'] = 1
    motor.runSequence(steps, True)
    assert motor.pending is not None and motor.pending[1] == 'ODOMRESET'
    assert motor.flow[0] == ('SEQCLEAR', ())
    assert motor.flow[1] == ('SEQADD', ('ARC', 300, 9000, 20))

    raw = motor.exportCustomSequenceJson([
        {'type': 'MOVE', 'distanceCm': 50, 'speedCms': 25},
        {'type': 'ARC', 'radiusCm': 30, 'deltaCdeg': -9000, 'speedCms': 20},
    ])
    imported = motor.importCustomSequenceJson(raw)
    assert len(imported) == 2
    assert imported[0] == {'type': 'MOVE', 'distanceMm': 500, 'speedCms': 25}
    assert imported[1] == {'type': 'ARC', 'radiusMm': 300, 'deltaDeg': -90.0, 'speedCms': 20}


def test_wizard_generation_disconnect_invalidation_and_timeout_stop(tmp_path):
    import time as _time
    worker, motor = ready_link(tmp_path)
    cleared = []
    motor.wizardStarted.connect(lambda: cleared.append(True))

    motor.startMotorCalibrationWizard(True, 40, 160)
    gen1 = motor._wizard_generation
    assert gen1 == 1 and len(cleared) == 1
    # 未观测到 state==1 时，旧的 state==2 不得推进向导。
    motor.observe({'enc': 1, 'run': 0, 'fault': 0, 'deadzone_probe': {'state': 2, 'recommended': [80, 80, 80, 80]}})
    assert motor.wizardStep == 1

    # 整步超时（PROBEDZ > 25 s）统一发送 STOP 并置 failed。
    motor.pending = None
    motor._wizard_cmd_action = ''
    motor._wizard_step_started_at = _time.monotonic() - 26.0
    motor.tick()
    assert motor.wizardState == 'failed'
    assert 'STOP' in motor.wizardMessage
    assert motor.pending is not None and motor.pending[1] == 'STOP'

    # 重新启动后断连：向导置 failed，generation 递增，清空推荐。
    motor.pending = None
    motor.startMotorCalibrationWizard(True, 40, 160)
    gen2 = motor._wizard_generation
    assert gen2 > gen1
    motor.link(False, '')
    assert motor.wizardState == 'failed'
    assert motor._wizard_generation > gen2
    assert len(cleared) >= 3


def test_apply_all_rejects_ff_out_of_range_and_non_editable(tmp_path):
    _, motor = ready_link(tmp_path)
    motor.applyAllAndSave(0.8, 4.5, 0.0, 600, 40.0, 9.5, 2.8)
    assert motor.wizardState == 'failed' and '超出 0.30～8.00' in motor.wizardMessage
    assert motor.pending is None

    motor.board['ready'] = 0
    motor.applyAllAndSave(0.8, 4.5, 0.0, 600, 40.0, 2.8, 2.8)
    assert motor.wizardState == 'failed' and '不可编辑' in motor.wizardMessage
    assert motor.pending is None


def test_wizard_step2_and_step4_timeouts_stop_and_fail(tmp_path):
    import time as _time
    _, motor = ready_link(tmp_path)
    motor.wizard_state = 'running'
    motor.wizard_step = 2
    motor._wizard_step_started_at = _time.monotonic() - 11.0
    motor.tick()
    assert motor.wizardState == 'failed' and 'PROBETURN' in motor.wizardMessage
    assert motor.pending is not None and motor.pending[1] == 'STOP'

    motor.pending = None
    motor.wizard_state = 'running'
    motor.wizard_step = 4
    motor.issue('GETSTORE')
    rid, action, started = motor.pending
    motor.pending = (rid, action, started - 1.0)
    motor.tick()
    assert motor.wizardState == 'failed' and 'GETSTORE' in motor.wizardMessage
    assert motor.pending is not None and motor.pending[1] == 'STOP'
