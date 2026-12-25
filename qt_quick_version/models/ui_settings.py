"""Small, best-effort JSON profile for user-facing QML control values."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any


DEFAULTS: dict[str, Any] = {
    "selectedPort": "",
    "moveDistance": "20",
    "moveSpeed": "5",
    "turnAngle": "90",
    "turnRpm": "18",
    "trackSpeed": "5",
    "trackKp": "12.0",
    "trackKd": "1.0",
    "trackLostMs": "600",
    "trackJunctions": "0",
    "trackInvertSteer": False,
    "trackAdaptive": True,
    "trackMode": 0,
    "cornerAdvanceMm": "70",
    "trackGyroKd": "0.060",
    "ballTargetCm": "3.0",
    "pendulumAmpCm": "5.0",
    "pendulumKp": "0.08",
    "pendulumKi": "0.0",
    "pendulumKd": "0.035",
    "actualDistance": "100",
    "activeHigh": True,
}


class UiSettings:
    """Loads/saves only known preferences; profile I/O never blocks startup."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self.values = dict(DEFAULTS)
        try:
            stored = json.loads(path.read_text(encoding="utf-8"))
            if isinstance(stored, dict):
                for key, default in DEFAULTS.items():
                    value = stored.get(key)
                    if type(value) is type(default):
                        self.values[key] = value
        except Exception:
            pass
    def set(self, key: str, value: Any) -> None:
        # 只保存 DEFAULTS 白名单中的界面偏好，不持久化设备运行状态。
        default = DEFAULTS.get(key)
        if default is None or not isinstance(value, type(default)):
            return
        self.values[key] = value
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.path.write_text(json.dumps(self.values, ensure_ascii=False, indent=2) + "\n",
                                 encoding="utf-8")
        except Exception:
            pass
