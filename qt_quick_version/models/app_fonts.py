"""从当前 Windows 安装字体中选择清晰的 UI 和数值字体。"""
from PySide6.QtCore import QObject, Property
from PySide6.QtGui import QFontDatabase


class AppFonts(QObject):
    def __init__(self) -> None:
        super().__init__()
        families = set(QFontDatabase.families())
        self._ui = self._first(families, ("Microsoft YaHei UI", "Microsoft YaHei", "Segoe UI"))
        self._latin = self._first(families, ("Segoe UI", "Arial"))
        self._mono = self._first(families, ("Cascadia Mono", "Consolas", "Courier New"))

    @staticmethod
    def _first(families: set[str], choices: tuple[str, ...]) -> str:
        return next((name for name in choices if name in families), choices[-1])

    @Property(str, constant=True)
    def ui(self) -> str:
        return self._ui

    @Property(str, constant=True)
    def latin(self) -> str:
        return self._latin

    @Property(str, constant=True)
    def mono(self) -> str:
        return self._mono
