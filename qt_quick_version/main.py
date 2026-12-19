"""PySide6 + Qt Quick 应用入口。"""
from __future__ import annotations

import argparse
import ctypes
import os
import sys
from pathlib import Path

# Python 实现的 QQuickPaintedItem 需要 basic 渲染循环，避免渲染线程与 Python 解释器互锁。
os.environ.setdefault("QSG_RENDER_LOOP", "basic")

from PySide6.QtCore import QTimer, QUrl
from PySide6.QtGui import QFont, QGuiApplication, QIcon
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType
from PySide6.QtQuickControls2 import QQuickStyle

from backend.profile_store import ProfileStore
from models.app_fonts import AppFonts
from models.app_runtime import AppRuntime, SingleInstanceGuard, install_crash_handlers
from models.imu_model import ImuModel
from models.telemetry_plot import TelemetryPlot
from models.serial_model import SerialModel


ROOT = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
WORKSPACE = ROOT.parent
PAGES = ("motor", "motion", "imu", "serial")
LOCAL_APP_DATA = Path(os.environ.get("LOCALAPPDATA") or Path.home()) / "TraceLine"
FROZEN = bool(getattr(sys, "frozen", False))
PRIMARY_LOG_DIR = LOCAL_APP_DATA / "logs" if FROZEN else ROOT / "logs"
PROFILE_PATH = LOCAL_APP_DATA / ".user_profile.json" if FROZEN else ROOT / ".user_profile.json"
LOG_DIRECTORIES = (
    (PRIMARY_LOG_DIR,)
    if FROZEN
    else (ROOT / "logs", WORKSPACE / "串口监测助手" / "logs", LOCAL_APP_DATA / "logs")
)


def _set_windows_app_id() -> None:
    if sys.platform == "win32":
        try:
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("TraceLine.Studio.Desktop")
        except Exception:
            pass


def run() -> int:
    parser = argparse.ArgumentParser(description="TraceLine · 迹线控制台")
    parser.add_argument("--preview", action="store_true", help="显示明确标记的离线演示数据")
    parser.add_argument("--page", choices=PAGES, default="motor", help="启动时打开的工作页")
    parser.add_argument("--screenshot", type=Path, help="保存离线预览截图并自动退出")
    parser.add_argument("--quit-after", type=int, default=0, help="应用启动后延时退出，单位毫秒")
    args = parser.parse_args()

    _set_windows_app_id()
    install_crash_handlers(LOG_DIRECTORIES[0])

    guard: SingleInstanceGuard | None = None
    if args.quit_after <= 0 and not args.screenshot:
        guard = SingleInstanceGuard()
        if not guard.try_acquire():
            print("TraceLine 已在运行中，请勿重复启动。", file=sys.stderr)
            return 1

    QQuickStyle.setStyle("Basic")
    qmlRegisterType(TelemetryPlot, "CompetitionMonitor.Controls", 1, 0, "TelemetryPlot")
    app = QGuiApplication(sys.argv[:1])
    app.setApplicationName("TraceLine")
    app.setOrganizationName("TraceLine")

    ico_path = ROOT / "assets" / "app_icon.ico"
    png_path = ROOT / "assets" / "app_icon.png"
    svg_path = ROOT / "assets" / "app_icon.svg"
    icon_file = ico_path if ico_path.exists() else (png_path if png_path.exists() else svg_path)
    app.setWindowIcon(QIcon(str(icon_file)))

    engine = QQmlApplicationEngine()
    fonts = AppFonts()
    app.setFont(QFont(fonts.ui, 10))
    app_runtime = AppRuntime(LOG_DIRECTORIES[0])
    profile_store = ProfileStore()
    imu_model = ImuModel()
    serial_model = SerialModel(
        imu_model,
        LOG_DIRECTORIES[0],
        demo_mode=args.preview,
        additional_log_directories=LOG_DIRECTORIES[1:],
        profile_path=PROFILE_PATH,
    )
    engine.rootContext().setContextProperty("AppFonts", fonts)
    engine.rootContext().setContextProperty("appRuntime", app_runtime)
    engine.rootContext().setContextProperty("profileStore", profile_store)
    engine.rootContext().setContextProperty("serialModel", serial_model)
    engine.rootContext().setContextProperty("imuModel", imu_model)

    main_qml = ROOT / "qml" / "Main.qml"
    engine.load(QUrl.fromLocalFile(str(main_qml)))
    if not engine.rootObjects():
        serial_model.shutdown()
        if guard:
            guard.release()
        return 2

    window = engine.rootObjects()[0]
    app_runtime.attach_window(window)
    if args.page != "motor" or app_runtime.lastTab == 0:
        window.setProperty("currentTab", PAGES.index(args.page) if args.page != "motor" else app_runtime.lastTab)
    else:
        window.setProperty("currentTab", app_runtime.lastTab)

    def _on_quit() -> None:
        serial_model.shutdown()
        if guard:
            guard.release()

    app.aboutToQuit.connect(_on_quit)

    if args.preview:
        imu_model.loadDemoData()
    if args.screenshot:
        def save_preview() -> None:
            image = window.grabWindow()
            if image.isNull():
                print("截图失败：QQuickWindow 未生成可用图像", file=sys.stderr)
                app.exit(3)
                return
            args.screenshot.parent.mkdir(parents=True, exist_ok=True)
            if not image.save(str(args.screenshot)):
                print(f"截图保存失败：{args.screenshot}", file=sys.stderr)
                app.exit(3)
                return
            print(f"离线模拟截图：{args.screenshot}")
            QTimer.singleShot(250, app.quit)

        QTimer.singleShot(1800, save_preview)
    elif args.quit_after > 0:
        QTimer.singleShot(args.quit_after, app.quit)

    return app.exec()


if __name__ == "__main__":
    sys.exit(run())
