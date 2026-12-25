import os
from pathlib import Path
from PySide6.QtCore import QObject, qInstallMessageHandler
from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType

from main import TelemetryPlot
from models.imu_model import ImuModel
from models.serial_model import SerialModel

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

QML_DIR = Path(__file__).resolve().parents[1] / "qml"


def _find_child(root: QObject, object_name: str):
    if root.objectName() == object_name:
        return root
    found = root.findChild(QObject, object_name)
    if found is not None:
        return found
    if hasattr(root, "contentItem") and root.contentItem() is not None:
        res = _find_child(root.contentItem(), object_name)
        if res is not None:
            return res
    if hasattr(root, "childItems"):
        for child in root.childItems():
            res = _find_child(child, object_name)
            if res is not None:
                return res
    return None


def test_phase3_motion_offscreen_runtime_and_clicks(tmp_path):
    app = QGuiApplication.instance() or QGuiApplication([])
    messages = []

    def handler(mode, context, msg):
        messages.append(msg)

    old_handler = qInstallMessageHandler(handler)
    try:
        qmlRegisterType(TelemetryPlot, "CompetitionMonitor.Controls", 1, 0, "TelemetryPlot")
        imu = ImuModel()
        sm = SerialModel(imu, tmp_path)
        engine = QQmlApplicationEngine()
        engine.rootContext().setContextProperty("imuModel", imu)
        engine.rootContext().setContextProperty("serialModel", sm)
        engine.rootContext().setContextProperty("AppFonts", {"ui": "Microsoft YaHei UI", "mono": "Cascadia Mono"})
        engine.load(str(QML_DIR / "Main.qml"))
        assert len(engine.rootObjects()) == 1
        win = engine.rootObjects()[0]

        # 切换到第 1 页「运动与循迹」
        _find_child(win, "navTab_1").click()
        app.processEvents()

        # 模拟真实串口连接并完成初始化查询
        mc = sm._motor_control
        mc.link(True, "COM16")
        for action, body in (
            ("STATUS", "OK,1,0,1,0,0,0,0,0,500"),
            ("GETPID", "OK,A,800,4500,0,600,20000,B,800,4500,0,600,20000"),
            ("GETENC", "OK,1768,1768,0,0,0,0,0,0"),
            ("GETDZ", "OK,50,50,50,50"),
            ("GETFF", "OK,2800,2800"),
            ("GETSTORE", "OK,2,0,0,0,0,0"),
        ):
            req, pending_action, started = mc.pending
            assert pending_action == action
            mc.receive(f"MCTL,1,{req},{action},{body}", started + 0.01)
        mc.observe({"enc": 1, "run": 0, "fault": 0})
        sm._motor.feed(b"MODOM,1,0,0,0,0,1,0,0,0\n")
        sm._grayscale._snapshot = {"status": "live", "channels": [0] * 8, "trackState": "居中"}
        sm._grayscale.changed.emit()
        app.processEvents()

        # 1. 里程计清零
        _find_child(win, "odometryResetButton").clicked.emit()
        app.processEvents()
        assert mc.pending is not None and mc.pending[1] == "ODOMRESET"

        # 2. 定距 +50 cm 与 左转 90°
        mc.pending = None
        mc.flow.clear()
        _find_child(win, "movePreset50Button").clicked.emit()
        app.processEvents()
        assert mc.pending is not None and mc.pending[1] == "MOVE"

        mc.pending = None
        _find_child(win, "turnLeft90Button").clicked.emit()
        app.processEvents()
        assert mc.pending is not None and mc.pending[1] == "TURN"

        # 3. 灰度循迹「慢速调试 25 cm/s」（默认勾选启动前清零：先发 ODOMRESET 再排 TRACK）
        mc.pending = None
        mc.flow.clear()
        _find_child(win, "trackSlowPresetButton").clicked.emit()
        app.processEvents()
        assert mc.pending is not None and mc.pending[1] == "ODOMRESET"
        assert any(a == "TRACK" for a, _ in mc.flow)

        # 4. 组合序列：追加、清空、再追加并启动
        mc.pending = None
        mc.flow.clear()
        _find_child(win, "sequenceAddStepButton").clicked.emit()
        _find_child(win, "sequenceClearButton").clicked.emit()
        _find_child(win, "sequenceAddStepButton").clicked.emit()
        _find_child(win, "sequenceStartCustomButton").clicked.emit()
        app.processEvents()
        assert mc.pending is not None and mc.pending[1] == "SEQCLEAR"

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
