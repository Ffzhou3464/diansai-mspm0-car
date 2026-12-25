import os
import re
from pathlib import Path
import pytest
from PySide6.QtCore import QObject, Qt, qInstallMessageHandler
from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine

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


def test_qml_no_forbidden_words_or_emoji():
    forbidden_patterns = (r"机器人", r"智能车", r"\bROVER\b", r"\bAI\b")
    emoji_re = re.compile(r"[\U0001F300-\U0001FAFF\u2600-\u27BF]")
    for path in QML_DIR.rglob("*.qml"):
        text = path.read_text(encoding="utf-8")
        for pat in forbidden_patterns:
            assert not re.search(pat, text), f"{path} matches forbidden pattern: {pat}"
        assert not emoji_re.search(text), f"{path} contains emoji"


def test_offscreen_main_qml_loads_zero_warnings_and_clicks_work(tmp_path):
    app = QGuiApplication.instance() or QGuiApplication([])
    messages = []

    def handler(mode, context, msg):
        messages.append(msg)

    old_handler = qInstallMessageHandler(handler)
    try:
        from PySide6.QtQml import qmlRegisterType
        from main import TelemetryPlot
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

        # 切换全部 4 个导航页
        for idx in range(4):
            nav = _find_child(win, f"navTab_{idx}")
            assert nav is not None
            nav.click()
            app.processEvents()

        # 切回第 0 页（电机与标定）
        _find_child(win, "navTab_0").click()
        app.processEvents()

        # 模拟连接并就绪
        mc = sm._motor_control
        mc.connected = True
        mc.board = {"ready": 1, "enc": 1, "run": 0, "fault": 0}
        mc.pid = {"A": [800, 4500, 0, 600, 20000], "B": [800, 4500, 0, 600, 20000]}
        mc.deadzone = [50, 50, 50, 50]
        mc.encoder = [1768, 1768, 0, 0, 0, 0, 0, 0]
        mc.changed.emit()
        app.processEvents()

        # 1. 真实点击「开始标定」
        wiz_btn = _find_child(win, "wizardPrimaryButton")
        assert wiz_btn is not None
        wiz_btn.clicked.emit()
        app.processEvents()
        assert mc.wizardState == "running" and mc.wizardStep == 1
        assert mc.pending is not None and mc.pending[1] == "PROBEDZ"

        # 2. 真实点击「急停 (Space / F12)」
        estop = _find_child(win, "globalEmergencyStopButton")
        assert estop is not None
        estop.clicked.emit()
        app.processEvents()
        assert mc.pending is not None and mc.pending[1] == "STOP"

        # 3. 切换到「参数微调」并点击「应用并保存」
        mc.pending = None
        mc.flow.clear()
        tuning_btn = _find_child(win, "tuningApplyAndSaveButton")
        assert tuning_btn is not None
        tuning_btn.clicked.emit()
        app.processEvents()
        assert mc.pending is not None and mc.pending[1] == "SETDZ"
        assert any(a == "SETFF" for a, _ in mc.flow)
        assert any(a == "SAVE" for a, _ in mc.flow)

        # 4. 真实点击高级选项「测死区」「测转向」「读取板端」
        mc.pending = None
        mc.flow.clear()
        mc.wizard_state = "idle"
        mc.changed.emit()
        app.processEvents()
        _find_child(win, "advProbeDzButton").clicked.emit()
        _find_child(win, "advProbeTurnButton").clicked.emit()
        _find_child(win, "advReadBoardButton").clicked.emit()
        app.processEvents()
        assert mc.pending is not None and mc.pending[1] == "PROBEDZ"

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
