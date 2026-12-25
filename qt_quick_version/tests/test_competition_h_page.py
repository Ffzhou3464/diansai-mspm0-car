"""Offscreen QML & persistence tests for the 26 NUEDC H-problem workspace."""
from __future__ import annotations

import sys
import time
from pathlib import Path

from PySide6.QtCore import QObject, QSettings, qInstallMessageHandler
from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.profile_store import ProfileStore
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


def test_app_runtime_supports_fifth_tab(tmp_path):
    settings = QSettings(str(tmp_path / "tab.ini"), QSettings.Format.IniFormat)
    rt = AppRuntime(tmp_path, settings=settings)
    rt.saveWindowState(50, 60, 1180, 760, False, 4)
    rt2 = AppRuntime(tmp_path, settings=QSettings(str(tmp_path / "tab.ini"), QSettings.Format.IniFormat))
    assert rt2.lastTab == 4


def test_competition_h_page_offscreen_tasks_and_controls(tmp_path):
    app = QGuiApplication.instance() or QGuiApplication([])
    messages: list[str] = []

    def handler(mode, context, msg):
        messages.append(msg)

    old_handler = qInstallMessageHandler(handler)
    try:
        qmlRegisterType(TelemetryPlot, "CompetitionMonitor.Controls", 1, 0, "TelemetryPlot")
        imu = ImuModel()
        sm = SerialModel(imu, tmp_path, demo_mode=True)
        sm._connected = True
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
        sm._motor.feed(b"MPID,1,10000,10000,0,0,0,0,0,0,0,0,1,1,0,0,1,100\n")
        sm._grayscale.update([(0b00011000, time.monotonic())], 0, False, time.monotonic())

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

        nav4 = _find_obj(win, "navTab_4")
        assert nav4 is not None
        nav4.clicked.emit()
        app.processEvents()

        for obj_name in (
            "hStopwatchText", "hGrayStatsText", "hResetOdomButton", "hEmergencyStopButton",
            "hTaskSegment", "hTrackCanvas", "hBeamCanvas", "hClearTrackCanvasButton",
            "hTrackKpInput", "hTrackKdInput", "hResetBeforeStartCheck",
            "hTask2Button", "hTask4Button", "hTask5Button", "hTask6Button", "hBallTargetInput",
            "hTask3Button", "hPendulumCenterButton", "hPendulumZeroButton",
            "hPendulumAmpInput", "hPendulumKpInput", "hPendulumKiInput", "hPendulumKdInput",
            "hVisionStatusText",
        ):
            assert _find_obj(win, obj_name) is not None, f"Missing {obj_name}"

        seg = _find_obj(win, "hTaskSegment")
        for idx in range(6):
            seg.setProperty("currentIndex", idx)
            app.processEvents()

        def _verify_track_button(tab_idx, btn_name, expected_speed, expected_flags, expected_junctions):
            seg.setProperty("currentIndex", tab_idx)
            app.processEvents()
            sent.clear()
            btn = _find_obj(win, btn_name)
            btn.clicked.emit()
            app.processEvents()
            assert any(b",ODOMRESET\n" in p for p in sent), sent
            _reply("ODOMRESET", "OK,1,0,1,0,0,0,0,0,500")
            assert any(
                f",TRACK,{expected_speed},1200,100,{expected_flags},600,{expected_junctions}\n".encode() in p
                for p in sent
            ), sent
            _reply("TRACK", "OK,1,1,1,0,5800,5800,0,0,500")
            mc.stop()
            _reply("STOP", "OK,1,0,1,0,2000,2000,0,0,500")

        # 第 2 题 (38 cm/s, adaptive=True->flags=5, stopJunctions=1)
        _verify_track_button(1, "hTask2Button", 38, 5, 1)
        # 第 4 题 (24 cm/s, adaptive=False->flags=1, stopJunctions=0)
        _verify_track_button(3, "hTask4Button", 24, 1, 0)

        # 第 5/6 题：先串行下发 BALLSET -> BALLEN，再 ODOMRESET -> TRACK
        def _verify_ball_track_button(tab_idx, btn_name, expected_target_01mm):
            seg.setProperty("currentIndex", tab_idx)
            app.processEvents()
            sent.clear()
            _find_obj(win, btn_name).clicked.emit()
            app.processEvents()
            assert any(f",BALLSET,{expected_target_01mm}\n".encode() in p for p in sent), sent
            _reply("BALLSET", "OK,1,0,1,0,0,0,0,0,500")
            assert any(b",BALLEN,1\n" in p for p in sent), sent
            _reply("BALLEN", "OK,1,0,1,0,0,0,0,0,500")
            assert any(b",ODOMRESET\n" in p for p in sent), sent
            _reply("ODOMRESET", "OK,1,0,1,0,0,0,0,0,500")
            assert any(b",TRACK,24,1200,100,1,600,0\n" in p for p in sent), sent
            _reply("TRACK", "OK,1,1,1,0,5800,5800,0,0,500")
            mc.stop()
            _reply("STOP", "OK,1,0,1,0,2000,2000,0,0,500")

        _verify_ball_track_button(4, "hTask5Button", 0)
        _verify_ball_track_button(5, "hTask6Button", 300)

        # 第 3 题：串行下发 BALLPID -> BALLSET -> BALLEN；摆杆回中/设零点下发 BALLHOME / BALLZERO
        seg.setProperty("currentIndex", 2)
        app.processEvents()
        sent.clear()
        _find_obj(win, "hTask3Button").clicked.emit()
        app.processEvents()
        assert any(b",BALLPID,80,35,1000,1000,1000,0,1\n" in p for p in sent), sent
        _reply("BALLPID", "OK,1,0,1,0,0,0,0,0,500")
        assert any(b",BALLSET,500\n" in p for p in sent), sent
        _reply("BALLSET", "OK,1,0,1,0,0,0,0,0,500")
        assert any(b",BALLEN,1\n" in p for p in sent), sent
        _reply("BALLEN", "OK,1,0,1,0,0,0,0,0,500")

        sent.clear()
        _find_obj(win, "hPendulumCenterButton").clicked.emit()
        app.processEvents()
        assert any(b",BALLHOME\n" in p for p in sent), sent
        _reply("BALLHOME", "OK,1,0,1,0,0,0,0,0,500")

        sent.clear()
        _find_obj(win, "hPendulumZeroButton").clicked.emit()
        app.processEvents()
        assert any(b",BALLZERO\n" in p for p in sent), sent
        _reply("BALLZERO", "OK,1,0,1,0,0,0,0,0,500")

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
