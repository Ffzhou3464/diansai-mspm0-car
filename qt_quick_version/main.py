"""PySide6 + Qt Quick 应用入口。"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

# Python 实现的 QQuickPaintedItem 需要 basic 渲染循环，避免渲染线程与 Python 解释器互锁。
os.environ.setdefault("QSG_RENDER_LOOP", "basic")

from PySide6.QtCore import QTimer, QUrl
from PySide6.QtGui import QFont, QGuiApplication, QIcon
from PySide6.QtQml import QQmlApplicationEngine, qmlRegisterType
from PySide6.QtQuickControls2 import QQuickStyle

from models.app_fonts import AppFonts
from models.imu_model import ImuModel
from models.telemetry_plot import TelemetryPlot
from models.serial_model import SerialModel


ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent
PAGES = ("serial", "imu", "motor", "gray", "motion")
LOG_DIRECTORIES = (ROOT / "logs", WORKSPACE / "串口监测助手" / "logs")


def run() -> int:
    parser = argparse.ArgumentParser(description="咕咕嘎嘎 · MSPM0 智能车控制台")
    parser.add_argument("--preview", action="store_true", help="显示明确标记的离线演示数据")
    parser.add_argument("--page", choices=PAGES, default="serial", help="启动时打开的工作页")
    parser.add_argument("--screenshot", type=Path, help="保存离线预览截图并自动退出")
    parser.add_argument("--quit-after", type=int, default=0, help="应用启动后延时退出，单位毫秒")
    args = parser.parse_args()

    QQuickStyle.setStyle("Basic")
    qmlRegisterType(TelemetryPlot, "CompetitionMonitor.Controls", 1, 0, "TelemetryPlot")
    app = QGuiApplication(sys.argv[:1])
    app.setApplicationName("咕咕嘎嘎")
    app.setWindowIcon(QIcon(str(ROOT / "assets" / "app_icon.svg")))
    app.setOrganizationName("CompetitionMonitor")
    engine = QQmlApplicationEngine()
    fonts = AppFonts()
    app.setFont(QFont(fonts.ui, 10))
    imu_model = ImuModel()
    serial_model = SerialModel(
        imu_model,
        LOG_DIRECTORIES[0],
        demo_mode=args.preview,
        additional_log_directories=LOG_DIRECTORIES[1:],
    )
    engine.rootContext().setContextProperty("AppFonts", fonts)
    engine.rootContext().setContextProperty("serialModel", serial_model)
    engine.rootContext().setContextProperty("imuModel", imu_model)

    main_qml = ROOT / "qml" / "Main.qml"
    engine.load(QUrl.fromLocalFile(str(main_qml)))
    if not engine.rootObjects():
        serial_model.shutdown()
        return 2

    window = engine.rootObjects()[0]
    window.setProperty("currentPage", PAGES.index(args.page))
    app.aboutToQuit.connect(serial_model.shutdown)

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
