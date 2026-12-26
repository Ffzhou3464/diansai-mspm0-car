import os
from pathlib import Path
from PySide6.QtCore import QObject
from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType
from models.imu_model import ImuModel
from models.serial_model import SerialModel

QML_DIR = Path(__file__).resolve().parents[1] / "qml"


def _find(root_obj, name):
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


def test_h24_page_loads_and_dispatches_commands(tmp_path):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    app = QGuiApplication.instance() or QGuiApplication([])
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
    try:
        nav6 = _find(win, "navTab_6")
        assert nav6 is not None
        nav6.click()
        app.processEvents()

        sent = []
        orig = sm._worker.request_motor
        sm._worker.request_motor = lambda data, stop=False: (sent.append(data), orig(data, stop))[1]
        sm._connected = True
        sm._motor_control.connected = True
        sm.changed.emit()
        sm._motor_control.changed.emit()
        app.processEvents()

        sm._motor_control.startH24(3, 32)
        assert b"H24,3,32\n" in sent
        assert "H24,3,32" in sm._motor_control.h24Receipt

        _find(win, "h24StopButton").clicked.emit()
        app.processEvents()
        assert any(b",STOP\n" in item for item in sent)

        wizard_src = (QML_DIR / "motor" / "MotorWizardPanel.qml").read_text(encoding="utf-8")
        assert "重新标定" in wizard_src
        assert "仅诊断参考" in wizard_src

        # Verify H24 error clears on new start, and stop()/disconnect unlock h24Running.
        sm._motor_control.receive("H24,ERR,2", 1.0)
        assert sm._motor_control.h24Error is True
        assert sm._motor_control.h24Running is False
        sm._motor_control.startH24(1, 32)
        assert sm._motor_control.h24Error is False
        sm._motor_control.receive("H24,OK,1,32", 2.0)
        assert sm._motor_control.h24Running is True
        sm._motor_control.stop()
        assert sm._motor_control.h24Running is False
        sm._motor_control.receive("H24,OK,2,32", 3.0)
        assert sm._motor_control.h24Running is True
        sm._motor_control.link(False)
        assert sm._motor_control.h24Running is False
    finally:
        win.close()
        engine.deleteLater()
        app.processEvents()
        sm.shutdown()
