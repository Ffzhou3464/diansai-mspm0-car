"""Phase 6 unit & offscreen QML tests: TrackAutotuner, ProfileStore URLs, 7-field MOVE, and QML clicks."""
from __future__ import annotations

import sys
import time
from pathlib import Path

from PySide6.QtCore import QObject, QSettings, QUrl
from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.profile_store import ProfileStore
from backend.track_autotuner import TrackAutotuner
from main import TelemetryPlot
from models.app_runtime import AppRuntime
from models.imu_model import ImuModel
from models.serial_model import SerialModel


def _find_obj(root_obj, name):
    found = root_obj.findChild(QObject, name)
    if found is not None:
        return found
    if hasattr(root_obj, "contentItem") and root_obj.contentItem() is not None:
        def _walk(obj):
            if obj.objectName() == name:
                return obj
            if hasattr(obj, "childItems"):
                for c in obj.childItems():
                    r = _walk(c)
                    if r is not None:
                        return r
            return None
        return _walk(root_obj.contentItem())
    return None


def test_track_autotuner_diagnosis_twiddle_and_safety_rollback():
    tuner = TrackAutotuner()

    # 1. 收敛稳定 (建立历史最佳)
    tuner.start_run(12.0, 1.0, 25.0)
    for i in range(20):
        tuner.record_sample(0.2 if i % 2 == 0 else 0.1, 1.5, 0, 0.0, 2)
    res_good = tuner.finish_run(2, 0)
    assert res_good["unsafe"] is False
    assert res_good["hasBest"] is True
    assert "收敛" in res_good["diagnosis"]
    assert res_good["bestKp"] == 12.0

    # 2. 弧线单侧外飘
    tuner.start_run(13.5, 1.0, 25.0)
    for _ in range(20):
        tuner.record_sample(1.8, 12.0, 0, 5.0, 1)
    res_drift = tuner.finish_run(2, 0)
    assert res_drift["unsafe"] is False
    assert "外飘" in res_drift["diagnosis"]

    # 3. 贴线画龙振荡
    tuner.start_run(14.0, 1.0, 25.0)
    for i in range(20):
        tuner.record_sample(1.5 if i % 2 == 0 else -1.5, 0.0, 0, 0.0, 1)
    res_osc = tuner.finish_run(2, 0)
    assert res_osc["oscCount"] >= 4
    assert "画龙" in res_osc["diagnosis"]

    # 4. 丢线超时触发安全护栏并推荐回退最佳参数
    tuner.start_run(18.0, 1.0, 35.0)
    for _ in range(10):
        tuner.record_sample(3.5, 20.0, 600, 0.0, 0)
    res_lost = tuner.finish_run(3, 7)
    assert res_lost["unsafe"] is True
    assert res_lost["recommendedKp"] == 12.0
    assert res_lost["recommendedKd"] == 1.0
    assert "回退" in res_lost["diagnosis"]


def test_profile_store_url_slots(tmp_path):
    store = ProfileStore(tmp_path / "profiles")
    assert store.saveProfile("弧线高速", {"trackSpeed": "35", "trackKp": "16.50"})
    assert "弧线高速" in store.profileNames

    export_file = tmp_path / "exported_arc.json"
    assert store.exportProfileUrl("弧线高速", QUrl.fromLocalFile(str(export_file)).toString())
    assert export_file.exists()

    assert store.deleteProfile("弧线高速")
    assert "弧线高速" not in store.profileNames

    imported = store.importProfileUrl(QUrl.fromLocalFile(str(export_file)).toString())
    assert imported["trackKp"] == "16.50"
    assert "弧线高速" in store.profileNames


def _make_ready_serial(tmp_path):
    imu = ImuModel()
    sm = SerialModel(imu, tmp_path, demo_mode=True)
    sent: list[bytes] = []
    orig_req = sm._worker.request_motor
    sm._worker.request_motor = lambda data, stop=False: (sent.append(data), orig_req(data, stop))[1]
    mc = sm.motorControl
    mc.settings = QSettings(str(tmp_path / "motor.ini"), QSettings.Format.IniFormat)
    mc.link(True, "COM_TEST")

    def _reply(action, body):
        req, pending_action, started = mc.pending
        assert action == pending_action
        mc.receive(f"MCTL,1,{req},{action},{body}", started + 0.015, started + 0.003)

    _reply("STATUS", "OK,1,0,3,0,0,0,0,0,500")
    _reply("GETPID", "OK,A,2000,6000,0,200,20000,B,2000,6000,0,200,20000")
    _reply("GETENC", "OK,1768,1768,0,0,0,0,0,0")
    _reply("GETDZ", "OK,50,50,50,50")
    _reply("GETFF", "OK,2800,2800")
    _reply("GETSTORE", "OK,2,0,0,0,0,0")
    mc.board["enc"] = 1
    mc.observe({"run": 0, "enc": 1, "fault": 0})
    assert mc.view["canRunMotion"], f"not ready: pending={mc.pending}, flow={mc.flow}, board={mc.board}"
    sm._motor.feed(
        b"MPID,1,10000,10000,0,0,0,0,0,0,0,0,1,1,0,0,1,100\n"
        b"MODOM,1,10000,0,0,0,0,0,0,1\n"
    )
    return imu, sm, _reply, sent


def test_move_7_field_and_last_move_review(tmp_path):
    _imu, sm, _reply, sent = _make_ready_serial(tmp_path)
    try:
        # 6 字段 MOVE
        sent.clear()
        sm.motorControl.startMoveDistance(400, 25)
        assert any(p.endswith(b",MOVE,400,25\n") for p in sent), f"sent={sent}, msg={sm.motorControl.view['message']}"
        _reply("MOVE", "OK,1,1,1,0,5800,5800,0,0,500")
        sm.motorControl.stop()
        _reply("STOP", "OK,1,0,1,0,2000,2000,0,0,500")

        # 7 字段绝对航向 MOVE (目标航向 90.5°)
        sent.clear()
        sm.motorControl.startMoveDistance(500, 30, "90.5")
        assert any(p.endswith(b",MOVE,500,30,9050\n") for p in sent), f"sent={sent}, msg={sm.motorControl.view['message']}"

        # 模拟 MOVE 期间侧偏与完成复盘：以目标航向 90.5° 计算 yawErrorDeg
        sm._motor.feed(
            b"MMOT,1,1,1,0,500,100,400\n"
            b"MODOM,1,20000,100,18,100,100,100,9100,1\n"
            b"MMOT,1,1,2,0,500,498,2\n"
        )
        review = sm._motor.summary["lastMoveReview"]
        assert review["valid"] is True
        assert review["imuValid"] is True
        assert review["distErrorMm"] == 2
        assert abs(review["yawErrorDeg"] - 0.5) < 0.01

        # 无有效 IMU 时标记 imuValid=False
        sm.motorControl.startMoveDistance(300, 20)
        sm._motor.feed(
            b"MODOM,1,30000,0,0,0,0,0,0,0\n"
            b"MMOT,1,1,1,0,300,50,250\n"
            b"MMOT,1,1,2,0,300,299,1\n"
        )
        review_no_imu = sm._motor.summary["lastMoveReview"]
        assert review_no_imu["valid"] is True and review_no_imu["imuValid"] is False
    finally:
        sm.shutdown()


def test_phase6_offscreen_qml_twiddle_profile_and_move(tmp_path):
    app = QGuiApplication.instance() or QGuiApplication([])
    messages: list[str] = []

    def handler(mode, context, msg):
        messages.append(msg)

    from PySide6.QtCore import qInstallMessageHandler
    old_handler = qInstallMessageHandler(handler)
    try:
        qmlRegisterType(TelemetryPlot, "CompetitionMonitor.Controls", 1, 0, "TelemetryPlot")
        imu, sm, _reply, sent = _make_ready_serial(tmp_path)

        rt = AppRuntime(tmp_path, settings=QSettings(str(tmp_path / "w.ini"), QSettings.Format.IniFormat))
        ps = ProfileStore(tmp_path / "profiles")
        engine = QQmlApplicationEngine()
        engine.rootContext().setContextProperty("imuModel", imu)
        engine.rootContext().setContextProperty("serialModel", sm)
        engine.rootContext().setContextProperty("appRuntime", rt)
        engine.rootContext().setContextProperty("profileStore", ps)
        engine.rootContext().setContextProperty("AppFonts", {"ui": "Microsoft YaHei UI", "mono": "Cascadia Mono"})
        engine.load(str(ROOT / "qml" / "Main.qml"))
        assert len(engine.rootObjects()) == 1
        win = engine.rootObjects()[0]

        # 1. 切换至「运动与循迹」
        nav1 = _find_obj(win, "navTab_1")
        assert nav1 is not None
        nav1.clicked.emit()
        app.processEvents()

        # 2. 展开弧线 Twiddle 面板并应用推荐
        sm._track_autotuner.start_run(15.0, 1.2, 25.0)
        for _ in range(15):
            sm._track_autotuner.record_sample(0.2, 1.0, 0, 0.0, 2)
        sm._track_autotuner.finish_run(2, 0)
        app.processEvents()

        toggle_tw = _find_obj(win, "toggleTwiddlePanelButton")
        apply_tw = _find_obj(win, "applyTrackTwiddleButton")
        kp_input = _find_obj(win, "trackKpInput")
        assert toggle_tw is not None and apply_tw is not None and kp_input is not None
        toggle_tw.clicked.emit()
        apply_tw.clicked.emit()
        app.processEvents()
        assert float(kp_input.property("text")) > 15.0

        # 3. 保存并加载场地配置档
        prof_name = _find_obj(win, "trackProfileNameInput")
        save_prof = _find_obj(win, "saveTrackProfileButton")
        assert prof_name is not None and save_prof is not None
        prof_name.setProperty("text", "测试弯道")
        save_prof.clicked.emit()
        app.processEvents()
        assert "测试弯道" in ps.profileNames

        # 4. 填写目标航向并触发 7 字段 MOVE
        yaw_input = _find_obj(win, "moveTargetYawInput")
        move_btn = _find_obj(win, "startMoveButton")
        assert yaw_input is not None and move_btn is not None
        yaw_input.setProperty("text", "45")
        sent.clear()
        move_btn.clicked.emit()
        app.processEvents()
        assert any(p.endswith(b",MOVE,200,5,4500\n") for p in sent), f"sent={sent}, msg={sm.motorControl.view['message']}"

        bad = [m for m in messages if any(k in m for k in ("ReferenceError", "TypeError", "Cannot assign", "is not a type"))]
        assert not bad, f"QML runtime errors: {bad}"
    finally:
        if "win" in locals():
            win.close()
        if "engine" in locals():
            del engine
        if "sm" in locals():
            sm.shutdown()
        app.processEvents()
        qInstallMessageHandler(old_handler)


def test_track_modes_flags_and_profile_compat(tmp_path):
    _imu, sm, _reply, sent = _make_ready_serial(tmp_path)
    try:
        # 0=操场跑道(0), 1=跑道无直道(bit4=16), 2=正方形直角(bit3=8)
        for mode, expected_flags in ((0, 1), (1, 17), (2, 9)):
            sent.clear()
            sm.motorControl.startLineTrack(25, 12.0, 1.0, True, False, 600, 0, False, False, mode)
            assert any(f",TRACK,25,1200,100,{expected_flags},600,0\n".encode() in p for p in sent), sent
            _reply("TRACK", "OK,1,1,1,0,5800,5800,0,0,500")
            sm.motorControl.stop()
            _reply("STOP", "OK,1,0,1,0,2000,2000,0,0,500")

        # ProfileStore 兼容旧配置(缺省回退 0 / 70 / 0.060)与新 trackMode / trackGyroKd 持久化
        store = ProfileStore(tmp_path / "profiles")
        store.saveProfile("旧配置", {"trackSpeed": "25"})
        legacy = store.loadProfile("旧配置")
        assert legacy["trackMode"] == 0 and legacy["track_mode"] == 0
        assert legacy["trackGyroKd"] == "0.060" and legacy["track_gyro_kd"] == 0.06

        store.saveProfile("正方形", {"trackSpeed": "20", "trackMode": 2, "cornerAdvanceMm": 45, "trackGyroKd": "0.125"})
        sq = store.loadProfile("正方形")
        assert sq["trackMode"] == 2 and sq["track_mode"] == 2
        assert sq["cornerAdvanceMm"] == 45 and sq["corner_advance_mm"] == 45
        assert sq["trackGyroKd"] == "0.125" and sq["track_gyro_kd"] == 0.125
        assert legacy["cornerAdvanceMm"] == 70 and legacy["corner_advance_mm"] == 70

        # 自定义直角前移 45 mm 下发 11 字段 TRACK，201 被拒绝
        sent.clear()
        sm.motorControl.startLineTrack(25, 12.0, 1.0, True, False, 600, 0, False, False, 2, 45)
        assert any(b",TRACK,25,1200,100,9,600,0,45\n" in p for p in sent), sent
        _reply("TRACK", "OK,1,1,1,0,5800,5800,0,0,500")
        sm.motorControl.stop()
        _reply("STOP", "OK,1,0,1,0,2000,2000,0,0,500")

        sent.clear()
        sm.motorControl.startLineTrack(25, 12.0, 1.0, True, False, 600, 0, False, False, 2, 201)
        assert not sent
    finally:
        sm.shutdown()


def test_reset_attitude_and_odometry_serial_and_stop_cancels(tmp_path):
    imu, sm, _reply, sent = _make_ready_serial(tmp_path)
    try:
        imu.ingest(b"IMU,1,10000,0,0,0,0,0,0,25.0,1,1\n")
        assert imu.ready
        sm._calibration.connection(True, "COM_TEST")
        sm._calibration.data["canQuery"] = True
        sm._calibration.pending = None
        sm._calibration.resetAttitude = lambda: setattr(sm._calibration, "pending", ("reset",))
        sm.resetAttitudeAndOdometry()
        assert sm._pending_after_reset is not None and sm._pending_after_reset[0] == "odom"

        # 急停立即取消 pending_after_reset，不误发后续 ODOMRESET
        sm.motorControl.stop()
        assert sm._pending_after_reset is None
        _reply("STOP", "OK,1,0,1,0,0,0,0,0,500")

        # 正常完成后串行下发 ODOMRESET
        sent.clear()
        sm._calibration.pending = None
        sm.resetAttitudeAndOdometry()
        sm._calibration.pending = None
        sm._calibration.data["state"] = "姿态已归零"
        sm._on_calibration_changed()
        assert any(b",ODOMRESET\n" in p for p in sent)
    finally:
        sm.shutdown()
