"""Named venue/floor parameter profile storage (JSON snapshots)."""
from __future__ import annotations

import json
import os
import re
from pathlib import Path
from PySide6.QtCore import QObject, QUrl, Property, Signal, Slot


def _safe_name(name: str) -> str:
    cleaned = re.sub(r'[\\/:*?"<>|]+', "_", str(name).strip())
    return cleaned or "默认场地"


class ProfileStore(QObject):
    """Manage named PID / feedforward / deadzone / line-track profiles."""

    changed = Signal()

    def __init__(self, base_dir: Path | None = None) -> None:
        super().__init__()
        if base_dir is None:
            base_dir = Path(os.environ.get("LOCALAPPDATA") or Path.home()) / "TraceLine" / "profiles"
        self._dir = Path(base_dir)
        self._dir.mkdir(parents=True, exist_ok=True)

    @Property("QStringList", notify=changed)
    def profileNames(self) -> list[str]:
        return self.listProfiles()

    @Slot(result="QStringList")
    def listProfiles(self) -> list[str]:
        if not self._dir.exists():
            return []
        return sorted(p.stem for p in self._dir.glob("*.json") if p.is_file())

    @Slot(str, "QVariantMap", result=bool)
    def saveProfile(self, name: str, data: dict) -> bool:
        safe = _safe_name(name)
        target = self._dir / f"{safe}.json"
        payload = dict(data) if isinstance(data, dict) else {}
        payload["name"] = safe
        target.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        self.changed.emit()
        return True

    @Slot(str, result="QVariantMap")
    def loadProfile(self, name: str) -> dict:
        safe = _safe_name(name)
        target = self._dir / f"{safe}.json"
        if not target.exists():
            return {}
        try:
            data = json.loads(target.read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                return {}
            raw_mode = data.get("trackMode", data.get("track_mode", 0))
            try:
                mode = int(raw_mode)
            except (TypeError, ValueError):
                mode = 0
            if mode not in (0, 1, 2):
                mode = 0
            data["trackMode"] = mode
            data["track_mode"] = mode
            raw_adv = data.get("cornerAdvanceMm", data.get("corner_advance_mm", 70))
            try:
                adv = int(raw_adv)
            except (TypeError, ValueError):
                adv = 70
            if not 0 <= adv <= 200:
                adv = 70
            data["cornerAdvanceMm"] = adv
            data["corner_advance_mm"] = adv
            raw_gyro = data.get("trackGyroKd", data.get("track_gyro_kd", 0.06))
            try:
                gyro_kd = float(raw_gyro)
            except (TypeError, ValueError):
                gyro_kd = 0.06
            if not (0.0 <= gyro_kd <= 1.0):
                gyro_kd = 0.06
            data["trackGyroKd"] = f"{gyro_kd:.3f}"
            data["track_gyro_kd"] = round(gyro_kd, 3)
            return data
        except Exception:
            return {}

    @Slot(str, result=bool)
    def deleteProfile(self, name: str) -> bool:
        safe = _safe_name(name)
        target = self._dir / f"{safe}.json"
        if target.exists():
            target.unlink()
            self.changed.emit()
            return True
        return False

    @Slot(str, str, result=bool)
    def exportProfileJson(self, name: str, file_url_or_path: str) -> bool:
        data = self.loadProfile(name)
        if not data:
            return False
        local = QUrl(file_url_or_path).toLocalFile() if file_url_or_path.startswith("file:") else file_url_or_path
        if not local:
            return False
        out = Path(local)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        return True

    @Slot(str, result="QVariantMap")
    def importProfileJson(self, file_url_or_path: str) -> dict:
        local = QUrl(file_url_or_path).toLocalFile() if file_url_or_path.startswith("file:") else file_url_or_path
        if not local or not Path(local).exists():
            return {}
        try:
            data = json.loads(Path(local).read_text(encoding="utf-8"))
        except Exception:
            return {}
        if not isinstance(data, dict):
            return {}
        name = _safe_name(str(data.get("name") or Path(local).stem))
        self.saveProfile(name, data)
        return self.loadProfile(name)

    @Slot(str, str, result=bool)
    def exportProfileUrl(self, name: str, file_url_or_path: str) -> bool:
        return self.exportProfileJson(name, file_url_or_path)

    @Slot(str, result="QVariantMap")
    def importProfileUrl(self, file_url_or_path: str) -> dict:
        return self.importProfileJson(file_url_or_path)
