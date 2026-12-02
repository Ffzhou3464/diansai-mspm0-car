from pathlib import Path


QML = Path(__file__).resolve().parents[1] / "qml"


def test_serial_terminal_filters_only_display_lines_and_keeps_high_rate_options():
    serial = (QML / "pages" / "SerialPage.qml").read_text(encoding="utf-8")
    assert 'text: "隐藏高频遥测"' in serial
    assert 'line.startsWith("IMU,")' in serial
    assert 'line.startsWith("MPID,")' in serial
    assert 'line.startsWith("GRAY ")' in serial
    assert "page.pendingText += page.filterDisplayChunk(text)" in serial
    assert "const cut = Math.max(0, plain.length - 80000)" in serial


def test_port_dropdown_refreshes_while_disconnected():
    sidebar = (QML / "components" / "SideBar.qml").read_text(encoding="utf-8")
    assert "target: portBox.popup" in sidebar
    assert "function onAboutToShow()" in sidebar
    assert "serialModel.refreshPorts()" in sidebar
    assert "!serialModel.connected && !serialModel.connecting" in sidebar


def test_motor_config_uses_three_tabs_and_syncs_clean_drafts_on_revision():
    dialog = (QML / "pages" / "MotorConfigDialog.qml").read_text(encoding="utf-8")
    assert 'TabButton { text: "PID 与自动整定" }' in dialog
    assert 'TabButton { text: "死区与自动标定" }' in dialog
    assert 'TabButton { text: "编码器与存储" }' in dialog
    assert "dialog.controls.configRevision !== dialog.observedConfigRevision" in dialog
    assert "&& !dialog.draftsDirty" in dialog
    assert "ToolTip.visible: hovered && !enabled" in dialog


def test_telemetry_plot_draws_a_zero_reference_when_axis_spans_zero():
    plot = (Path(__file__).resolve().parents[1] / "models" / "telemetry_plot.py").read_text(
        encoding="utf-8"
    )
    assert "if y_min < 0 < y_max" in plot
    assert "Qt.PenStyle.DotLine" in plot
