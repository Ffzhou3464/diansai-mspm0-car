"""Native desktop lifecycle, single-instance lock, crash logging, and window persistence."""
from __future__ import annotations

import ctypes
import faulthandler
import os
import sys
import traceback
from pathlib import Path
from PySide6.QtCore import QLockFile, QObject, QSettings, QUrl, Property, Signal, Slot
from PySide6.QtGui import QDesktopServices


class SingleInstanceGuard:
    """Prevent multiple TraceLine instances from contending for the same COM port."""

    def __init__(self, lock_path: Path | None = None) -> None:
        if lock_path is None:
            base = Path(os.environ.get("LOCALAPPDATA") or Path.home()) / "TraceLine"
            base.mkdir(parents=True, exist_ok=True)
            lock_path = base / "traceline.lock"
        self._lock_path = lock_path
        self._lock = QLockFile(str(lock_path))
        self._lock.setStaleLockTime(0)
        self._acquired = False

    def try_acquire(self) -> bool:
        self._acquired = self._lock.tryLock(100)
        return self._acquired

    def release(self) -> None:
        if self._acquired:
            self._lock.unlock()
            self._acquired = False


def install_crash_handlers(log_dir: Path) -> Path:
    """Install sys.excepthook and faulthandler writing to a rolling crash log."""
    log_dir.mkdir(parents=True, exist_ok=True)
    crash_log = log_dir / "crash.log"
    if crash_log.exists() and crash_log.stat().st_size > 1_048_576:
        backup = log_dir / "crash.prev.log"
        backup.unlink(missing_ok=True)
        crash_log.replace(backup)

    fh_file = open(crash_log, "a", encoding="utf-8")
    try:
        faulthandler.enable(file=fh_file, all_threads=True)
    except Exception:
        pass

    prev_hook = sys.excepthook

    def _hook(exc_type, exc_value, exc_tb) -> None:
        try:
            with open(crash_log, "a", encoding="utf-8") as f:
                f.write("\n=== Unhandled Exception ===\n")
                traceback.print_exception(exc_type, exc_value, exc_tb, file=f)
        except Exception:
            pass
        if prev_hook:
            prev_hook(exc_type, exc_value, exc_tb)

    sys.excepthook = _hook
    return crash_log


def apply_windows_titlebar(window, dark_mode: bool) -> None:
    """Sync Windows 11 DWM titlebar dark/light attributes with current theme."""
    if sys.platform != "win32" or window is None:
        return
    try:
        hwnd = int(window.winId())
        if hwnd <= 0:
            return
        dwmapi = ctypes.windll.dwmapi
        use_dark = ctypes.c_int(1 if dark_mode else 0)
        caption = ctypes.c_int(0x001E1916 if dark_mode else 0x00EEE9E6)
        text = ctypes.c_int(0x00F2ECE8 if dark_mode else 0x00221611)
        dwmapi.DwmSetWindowAttribute(hwnd, 20, ctypes.byref(use_dark), ctypes.sizeof(use_dark))
        dwmapi.DwmSetWindowAttribute(hwnd, 35, ctypes.byref(caption), ctypes.sizeof(caption))
        dwmapi.DwmSetWindowAttribute(hwnd, 36, ctypes.byref(text), ctypes.sizeof(text))
    except Exception:
        pass


class AppRuntime(QObject):
    """Expose desktop persistence, version info, and log folder actions to QML."""

    changed = Signal()

    def __init__(self, log_dir: Path, settings: QSettings | None = None) -> None:
        super().__init__()
        self._log_dir = log_dir
        self._settings = settings or QSettings("TraceLine", "TraceLine")
        self._window = None

    def attach_window(self, window) -> None:
        self._window = window
        apply_windows_titlebar(window, self.darkMode)

    @Property(bool, notify=changed)
    def darkMode(self) -> bool:
        val = self._settings.value("ui/darkMode", True)
        return str(val).lower() == "true" if isinstance(val, str) else bool(val)

    @Slot(bool)
    def setDarkMode(self, dark: bool) -> None:
        self._settings.setValue("ui/darkMode", bool(dark))
        self._settings.sync()
        apply_windows_titlebar(self._window, bool(dark))
        self.changed.emit()

    @Property(str, constant=True)
    def appVersion(self) -> str:
        return "1.0.0"

    @Property(str, constant=True)
    def logDirectory(self) -> str:
        return str(self._log_dir)

    @Property(int, notify=changed)
    def windowWidth(self) -> int:
        return int(self._settings.value("window/width", 1180))

    @Property(int, notify=changed)
    def windowHeight(self) -> int:
        return int(self._settings.value("window/height", 760))

    @Property(int, notify=changed)
    def windowX(self) -> int:
        return int(self._settings.value("window/x", -1))

    @Property(int, notify=changed)
    def windowY(self) -> int:
        return int(self._settings.value("window/y", -1))

    @Property(bool, notify=changed)
    def windowMaximized(self) -> bool:
        val = self._settings.value("window/maximized", False)
        return str(val).lower() == "true" if isinstance(val, str) else bool(val)

    @Property(int, notify=changed)
    def lastTab(self) -> int:
        val = int(self._settings.value("window/lastTab", 0))
        return val if 0 <= val <= 3 else 0

    @Slot(int, int, int, int, bool, int)
    def saveWindowState(self, x: int, y: int, width: int, height: int, maximized: bool, tab: int) -> None:
        if width >= 800 and height >= 600 and not maximized:
            self._settings.setValue("window/x", int(x))
            self._settings.setValue("window/y", int(y))
            self._settings.setValue("window/width", int(width))
            self._settings.setValue("window/height", int(height))
        self._settings.setValue("window/maximized", bool(maximized))
        self._settings.setValue("window/lastTab", max(0, min(3, int(tab))))
        self._settings.sync()

    @Slot()
    def openLogDir(self) -> None:
        self._log_dir.mkdir(parents=True, exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(self._log_dir)))
