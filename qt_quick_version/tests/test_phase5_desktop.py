import os
import struct
from pathlib import Path
from PySide6.QtCore import QObject, QSettings, qInstallMessageHandler
from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType

from backend.profile_store import ProfileStore
from main import TelemetryPlot
from models.app_runtime import AppRuntime, SingleInstanceGuard
from models.imu_model import ImuModel
from models.serial_model import SerialModel

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

ROOT = Path(__file__).resolve().parents[1]


def test_app_icon_svg_and_multi_res_ico():
    svg = (ROOT / "assets" / "app_icon.svg").read_text(encoding="utf-8")
    assert "#181B20" in svg and "#2563EB" in svg and "#0F766E" in svg
    ico_bytes = (ROOT / "assets" / "app_icon.ico").read_bytes()
    reserved, img_type, count = struct.unpack("<HHH", ico_bytes[:6])
    assert reserved == 0 and img_type == 1 and count == 7


def test_single_instance_lock_and_app_runtime(tmp_path):
    lock_file = tmp_path / "traceline.lock"
    g1 = SingleInstanceGuard(lock_file)
    g2 = SingleInstanceGuard(lock_file)
    assert g1.try_acquire() is True
    assert g2.try_acquire() is False
    g1.release()
    assert g2.try_acquire() is True
    g2.release()

    settings = QSettings(str(tmp_path / "app.ini"), QSettings.Format.IniFormat)
    rt = AppRuntime(tmp_path, settings=settings)
    assert rt.windowWidth == 1180 and rt.windowHeight == 760
    rt.saveWindowState(120, 80, 1280, 800, False, 2)
    rt2 = AppRuntime(tmp_path, settings=settings)
    assert rt2.windowWidth == 1280 and rt2.windowHeight == 800 and rt2.lastTab == 2


def test_profile_store_save_load_export_import(tmp_path):
    store = ProfileStore(tmp_path / "profiles")
    sample = {"kp": 1.191, "ki": 37.209, "ff_a": 3.27, "ff_b": 3.27, "deadzone": [80, 82, 84, 86]}
    assert store.saveProfile("木地板", sample) is True
    assert "木地板" in store.listProfiles()
    loaded = store.loadProfile("木地板")
    assert loaded["kp"] == 1.191 and loaded["deadzone"] == [80, 82, 84, 86]

    export_file = tmp_path / "exported.json"
    assert store.exportProfileJson("木地板", str(export_file)) is True
    assert store.deleteProfile("木地板") is True
    assert "木地板" not in store.listProfiles()

    imported = store.importProfileJson(str(export_file))
    assert imported["kp"] == 1.191


def test_phase5_main_qml_offscreen_brand_and_close_guard(tmp_path):
    app = QGuiApplication.instance() or QGuiApplication([])
    messages = []

    def handler(mode, context, msg):
        messages.append(msg)

    old_handler = qInstallMessageHandler(handler)
    try:
        qmlRegisterType(TelemetryPlot, "CompetitionMonitor.Controls", 1, 0, "TelemetryPlot")
        imu = ImuModel()
        sm = SerialModel(imu, tmp_path)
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
        assert win.property("title") == "TraceLine · 迹线"

        # 触发 Toast 轻提示
        sm.notification.emit("串口已连接")
        app.processEvents()
        assert win.property("toastMessage") == "串口已连接"

        # 验证深/浅色切换按钮与持久化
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

        assert rt.darkMode is True
        toggle = _find_obj(win, "themeToggleButton")
        assert toggle is not None
        toggle.clicked.emit()
        app.processEvents()
        assert rt.darkMode is False
        toggle.clicked.emit()
        app.processEvents()
        assert rt.darkMode is True

        # 验证串口下拉框激活调用 setSelectedPort 更新 selectedPort 且无 TypeError
        sm._ports = ["COM1", "COM16"]
        sm.changed.emit()
        app.processEvents()
        port_box = _find_obj(win, "sidebarPortBox")
        assert port_box is not None
        port_box.setProperty("currentIndex", 1)
        port_box.activated.emit(1)
        app.processEvents()
        assert sm.selectedPort == "COM16"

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
