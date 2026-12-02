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


def test_motor_controls_keep_heading_badge_compact_and_combine_straight_presets():
    motor = (QML / "pages" / "MotorPage.qml").read_text(encoding="utf-8")
    badge = motor.split('visible: serialModel.connected && serialModel.motor.summary.headingMode >= 0', 1)[1]
    badge = badge.split("active: visible", 1)[0]
    assert '"航向失锁，电机已停机"' in badge
    assert "headingAdjustmentText" not in badge
    assert "highlighted: page.controls.canStart" in motor

    quick_row_start = motor.index('text: "快捷设定方向并下发："')
    next_row = motor.index("\n                RowLayout {", quick_row_start)
    quick_row = motor[quick_row_start:next_row]
    assert all(f'text: "{speed}"' in quick_row for speed in (20, 40, 60))
    assert "Layout.preferredWidth: 1" in quick_row


def test_metric_cards_are_compact_without_reducing_value_readability():
    card = (QML / "components" / "MetricCard.qml").read_text(encoding="utf-8")
    assert "Layout.preferredHeight: 72" in card
    assert "font.pointSize: 18" in card
    assert "anchors.leftMargin: 12" in card


def test_grayscale_line_track_uses_separate_label_and_slider_rows():
    grayscale = (QML / "pages" / "GrayscalePage.qml").read_text(encoding="utf-8")
    assert 'text: "黑线中心 " + page.telemetry.linePosition' in grayscale
    assert 'text: "−3.5  /  0  /  +3.5"' in grayscale
    assert "id: lineTrack" in grayscale
    assert "Layout.preferredHeight: 16" in grayscale
    assert "anchors.verticalCenter: lineTrack.verticalCenter" in grayscale


def test_navigation_items_show_motor_and_imu_activity_indicators():
    nav_item = (QML / "components" / "NavItem.qml").read_text(encoding="utf-8")
    sidebar = (QML / "components" / "SideBar.qml").read_text(encoding="utf-8")
    assert 'property color indicatorColor: "transparent"' in nav_item
    assert "Layout.preferredWidth: 8" in nav_item
    assert "Layout.preferredHeight: 8" in nav_item
    assert 'serialModel.calibration.status.state === "采样中"' in sidebar
    assert "serialModel.motorControl.view.statusKnown" in sidebar
    assert "serialModel.motorControl.view.board.run" in sidebar


def test_motor_page_defaults_to_ab_and_shows_matching_dual_channel_legends():
    motor = (QML / "pages" / "MotorPage.qml").read_text(encoding="utf-8")
    assert 'readonly property string selectedChannel: channelBox.currentIndex === 0 ? "ab"' in motor
    assert 'model: ["A+B", "A", "B"]' in motor
    assert "currentIndex: 0" in motor
    for label in ("A 滤波", "B 滤波", "A 目标", "B 目标", "A 原始", "B 原始"):
        assert f'label: "{label}"' in motor
    assert 'page.selectedChannel === "ab"' in motor
    assert "page.bothWheelSpeedLegend.concat" in motor
    assert "page.bothWheelRawLegend" in motor
    assert '"时间 / s  ·  PWM / ‰  ·  A / B 同屏"' in motor
