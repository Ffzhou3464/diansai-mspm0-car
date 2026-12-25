import os
import re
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


def test_phase4_all_qml_files_under_280_lines_and_clean():
    forbidden_patterns = (r"机器人", r"智能车", r"\bROVER\b", r"\bAI\b")
    emoji_re = re.compile(r"[\U0001F300-\U0001FAFF\u2600-\u27BF]")
    for path in QML_DIR.rglob("*.qml"):
        if path.name == "TelemetryChart.qml":
            continue
        text = path.read_text(encoding="utf-8")
        lines = text.splitlines()
        assert len(lines) <= 280, f"{path} has {len(lines)} lines (> 280)"
        for pat in forbidden_patterns:
            assert not re.search(pat, text), f"{path} matches forbidden pattern: {pat}"
        assert not emoji_re.search(text), f"{path} contains emoji"

    for obsolete in ("ImuPage.qml", "SerialPage.qml", "GrayscalePage.qml", "MotionPage.qml", "MotorPage.qml", "MotorConfigDialog.qml"):
        assert not (QML_DIR / "pages" / obsolete).exists()


def test_phase4_imu_serial_grayscale_offscreen_runtime(tmp_path):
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

        # 遍历全部 4 个工作区
        for idx in range(4):
            _find_child(win, f"navTab_{idx}").click()
            app.processEvents()

        # 1. 第 2 页「姿态与校准」
        _find_child(win, "navTab_2").click()
        app.processEvents()
        sent = []
        sm._worker.request_send = lambda payload: sent.append(payload)
        sm._on_connection_changed(True, "已连接", str(tmp_path))
        sm._calibration.connection(True, "COM16")
        sm._calibration.receive(f"ICAL,STATUS,{sm._calibration.pending[0]},IDLE,1,1,0,0,24960,0,0", 0.0)
        app.processEvents()

        _find_child(win, "imuReadZScaleButton").clicked.emit()
        get_rid = sm._calibration.pending[0]
        sm._calibration.receive(f"ICAL,ZSCALE,{get_rid},10250", 0.0)
        _find_child(win, "imuWriteZScaleButton").clicked.emit()
        set_rid = sm._calibration.pending[0]
        sm._calibration.receive(f"ICAL,ACK,{set_rid},SET_ZSCALE,ACCEPTED", 0.0)
        _find_child(win, "imuPauseButton").clicked.emit()
        _find_child(win, "imuClearButton").clicked.emit()
        app.processEvents()
        assert any(f"ICAL,GET_ZSCALE,{get_rid}".encode("ascii") in p for p in sent)
        assert any(f"ICAL,SET_ZSCALE,{set_rid},10250".encode("ascii") in p for p in sent)
        assert set_rid > get_rid
        assert sm._calibration.status["zScale"] == "1.0250"

        # 2. 第 3 页「串口与传感」（直展灰度详情，无串口文本刷屏页）
        _find_child(win, "navTab_3").click()
        app.processEvents()

        # 灰度探头 X1–X8 绑定检查
        sm._grayscale._snapshot = {
            "status": "live",
            "channels": [1, 0, 1, 0, 0, 0, 0, 0],
            "position": -1.5,
            "positionText": "-1.50",
            "maskText": "0xA0",
            "trackState": "偏左",
        }
        sm._grayscale.changed.emit()
        app.processEvents()
        assert _find_child(win, "grayscaleChannel_0") is not None
        assert _find_child(win, "grayscaleChannel_7") is not None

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
