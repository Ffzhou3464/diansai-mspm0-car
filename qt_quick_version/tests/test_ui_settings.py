import json

from models.ui_settings import UiSettings


def test_ui_settings_restores_known_values_and_ignores_unknown_or_wrong_types(tmp_path):
    path = tmp_path / ".user_profile.json"
    path.write_text(json.dumps({
        "selectedPort": "COM7",
        "trackAdaptive": False,
        "trackSpeed": 45,
        "privateKey": "ignored",
    }), encoding="utf-8")

    settings = UiSettings(path)

    assert settings.values["selectedPort"] == "COM7"
    assert settings.values["trackAdaptive"] is False
    assert settings.values["trackSpeed"] == "25"
    assert "privateKey" not in settings.values


def test_ui_settings_write_and_reload(tmp_path):
    path = tmp_path / ".user_profile.json"
    settings = UiSettings(path)
    settings.set("moveDistance", "125.5")
    settings.set("activeHigh", False)
    settings.set("notASetting", "ignored")

    restored = UiSettings(path)

    assert restored.values["moveDistance"] == "125.5"
    assert restored.values["activeHigh"] is False
    assert "notASetting" not in json.loads(path.read_text(encoding="utf-8"))


def test_ui_settings_corrupt_profile_falls_back_to_defaults(tmp_path):
    path = tmp_path / ".user_profile.json"
    path.write_text("{broken", encoding="utf-8")

    settings = UiSettings(path)

    assert settings.values["turnRpm"] == "35"
    assert settings.values["moveDistance"] == "50"
    assert settings.values["moveSpeed"] == "20"
    assert settings.values["turnAngle"] == "90"
    assert settings.values["trackSpeed"] == "25"
    assert settings.values["trackKp"] == "12.0"
    assert settings.values["trackKd"] == "1.0"
    assert settings.values["trackAdaptive"] is True
    assert settings.values["actualDistance"] == "100"
