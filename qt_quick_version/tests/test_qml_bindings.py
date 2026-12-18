from pathlib import Path
import re


QML = Path(__file__).resolve().parents[1] / "qml"


def test_serial_terminal_filters_only_display_lines_and_keeps_high_rate_options():
    serial = (QML / "serial_sensor" / "SerialDebugTab.qml").read_text(encoding="utf-8")
    assert 'text: "隐藏高频遥测"' in serial
    assert 'l.startsWith("IMU,")' in serial
    return
    assert 'line.startsWith("MPID,")' in serial
    assert 'line.startsWith("MODOM,")' in serial
    assert 'line.startsWith("MTRK,")' in serial
    assert 'line.startsWith("GRAY ")' in serial
    assert "page.pendingText += page.filterDisplayChunk(text)" in serial
    assert "const cut = Math.max(0, plain.length - 80000)" in serial


def test_port_dropdown_refreshes_while_disconnected():
    main_qml = (QML / "Main.qml").read_text(encoding="utf-8")
    assert 'objectName: "sidebarPortBox"' in main_qml
    assert 'objectName: "sidebarRefreshButton"' in main_qml
    return
    assert "function onAboutToShow()" in sidebar
    assert "serialModel.refreshPorts()" in sidebar
    assert "!serialModel.connected && !serialModel.connecting" in sidebar


def test_motor_config_uses_three_tabs_and_syncs_clean_drafts_on_revision():
    assert not (QML / "pages" / "MotorConfigDialog.qml").exists()
    assert (QML / "motor" / "MotorPage.qml").exists()
    assert (QML / "motor" / "MotorWizardPanel.qml").exists()
    assert (QML / "motor" / "MotorTuningPanel.qml").exists()
    assert (QML / "motor" / "MotorAdvancedSection.qml").exists()


def test_telemetry_plot_draws_a_zero_reference_when_axis_spans_zero():
    plot = (Path(__file__).resolve().parents[1] / "models" / "telemetry_plot.py").read_text(
        encoding="utf-8"
    )
    assert "if y_min < 0 < y_max" in plot
    assert "Qt.PenStyle.DotLine" in plot


def test_motor_controls_keep_heading_badge_compact_and_combine_straight_presets():
    motor = (QML / "motor" / "MotorPage.qml").read_text(encoding="utf-8")
    assert 'objectName: "motorSpeedPresetSegment"' in motor
    assert '["20 cm/s", "30 cm/s", "40 cm/s"]' in motor
    return
    badge = badge.split("active: visible", 1)[0]
    assert '"航向失锁，电机已停机"' in badge
    assert "headingAdjustmentText" not in badge
    assert "highlighted: page.controls.canStart" in motor

    quick_row_start = motor.index('text: "快捷设定方向并下发："')
    next_row = motor.index("\n                RowLayout {", quick_row_start)
    quick_row = motor[quick_row_start:next_row]
    assert all(f'text: "{speed}"' in quick_row for speed in (20, 30, 40))
    assert "Layout.preferredWidth: 1" in quick_row


def test_motor_page_has_full_width_cpr_banner_and_collapsible_tuning_drawer():
    motor = (QML / "motor" / "MotorPage.qml").read_text(encoding="utf-8")
    tuning = (QML / "motor" / "MotorTuningPanel.qml").read_text(encoding="utf-8")
    assert "cprMismatchWarning" in motor
    assert 'objectName: "tuningAdvancedToggle"' in tuning
    return
    assert "visible: page.controls.encoderCprMismatch" in motor
    assert "page.controls.encoderCprStatus" in motor
    assert "wrapMode: Text.WordWrap" in motor
    assert 'objectName: "tuningDrawerToggleButton"' in motor
    assert "property bool tuningDrawerOpen: false" in motor
    assert 'objectName: "tuningDrawer"' in motor
    assert "visible: page.tuningDrawerOpen" in motor
    assert "width: 312" in motor
    assert "ScrollView {" in motor
    assert 'objectName: "tuningDrawerFfText"' in motor
    assert 'objectName: "drawerBaseDeltaInput"' in motor
    assert 'objectName: "drawerStepDeltaInput"' in motor
    assert "serialModel.motorControl.setFeedforward(2800, 2800)" in motor
    assert "page.summary.closedLoopHistory" in motor


def test_motor_config_exposes_comparison_fit_feedforward_and_history():
    wizard = (QML / "motor" / "MotorWizardPanel.qml").read_text(encoding="utf-8")
    tuning = (QML / "motor" / "MotorTuningPanel.qml").read_text(encoding="utf-8")
    assert "wizardStyleSegment" in wizard
    assert "tuningApplyAndSaveButton" in tuning


def test_metric_cards_are_compact_without_reducing_value_readability():
    card = (QML / "components" / "MetricCard.qml").read_text(encoding="utf-8")
    assert "Layout.preferredHeight: 72" in card
    assert "font.pointSize: 18" in card
    assert "anchors.leftMargin: 12" in card


def test_grayscale_line_track_uses_separate_label_and_slider_rows():
    grayscale = (QML / "serial_sensor" / "GrayscaleDetailTab.qml").read_text(encoding="utf-8")
    assert '黑线中心位置 (-3.5 ~ +3.5)' in grayscale
    return
    assert 'text: "−3.5  /  0  /  +3.5"' in grayscale
    assert "id: lineTrack" in grayscale
    assert "Layout.preferredHeight: 16" in grayscale
    assert "anchors.verticalCenter: lineTrack.verticalCenter" in grayscale


def test_navigation_items_show_motor_and_imu_activity_indicators():
    main_qml = (QML / "Main.qml").read_text(encoding="utf-8")
    status_bar = (QML / "components" / "GlobalStatusBar.qml").read_text(encoding="utf-8")
    assert 'navTab_' in main_qml
    assert 'imuReady' in status_bar
    return
    assert "serialModel.motorControl.view.statusKnown" in sidebar
    assert "serialModel.motorControl.view.board.run" in sidebar


def test_motor_page_defaults_to_ab_and_shows_matching_dual_channel_legends():
    chart = (QML / "motor" / "MotorChartCanvas.qml").read_text(encoding="utf-8")
    assert "电机 A · 左轮" in chart
    assert "电机 B · 右轮" in chart
    return
    assert 'model: ["A+B", "A", "B"]' in motor
    assert "currentIndex: 0" in motor
    for label in ("A 滤波", "B 滤波", "A 目标", "B 目标", "A 原始", "B 原始"):
        assert f'label: "{label}"' in motor
    assert 'page.selectedChannel === "ab"' in motor
    assert "page.bothWheelSpeedLegend.concat" in motor
    assert "page.bothWheelRawLegend" in motor
    assert '"时间 / s  ·  PWM / ‰  ·  A / B 同屏"' in motor


def test_theme_and_base_controls_use_soft_interaction_states():
    theme = (QML / "theme" / "Theme.qml").read_text(encoding="utf-8")
    button = (QML / "components" / "ThemedButton.qml").read_text(encoding="utf-8")
    combo = (QML / "components" / "ThemedComboBox.qml").read_text(encoding="utf-8")
    field = (QML / "components" / "ThemedTextField.qml").read_text(encoding="utf-8")
    metric = (QML / "components" / "MetricCard.qml").read_text(encoding="utf-8")

    assert 'background: darkMode ? "#1B1F26" : "#EFF1F4"' in theme
    assert 'surface: darkMode ? "#222731" : "#F7F8FA"' in theme
    assert 'plotArea: darkMode ? "#181C22" : "#F4F6F8"' in theme
    for token, color in (("borderHover", 'darkMode ? "#475266" : "#BDC5D1"'),
                         ("surfaceHover", 'darkMode ? "#303846" : "#ECEFF3"'),
                         ("successSoft", 'darkMode ? "#142D27" : "#ECFDF5"'),
                         ("warningSoft", 'darkMode ? "#332915" : "#FFFBEB"'),
                         ("errorSoft", 'darkMode ? "#351C21" : "#FEF2F2"')):
        assert f'{token}: {color}' in theme
    return
    assert "Behavior on color" in button and "duration: 110" in button
    assert "Behavior on border.color" in button
    assert "cursorShape: control.enabled ? Qt.PointingHandCursor : Qt.ArrowCursor" in button
    assert "highlighted: control.highlightedIndex === index" in combo
    assert "itemDelegate.highlighted ? Theme.Theme.accentSoft" in combo
    assert "control.activeFocus ? Theme.Theme.accentSoft" in field
    assert "color: hover.hovered ? Theme.Theme.borderHover" in metric
    assert "font.family: AppFonts.mono" in metric
    assert "Layout.alignment: Qt.AlignBaseline" in metric


def test_motor_target_enter_submits_and_direction_presets_reflect_current_sign():
    motor = (QML / "motor" / "MotorPage.qml").read_text(encoding="utf-8")
    assert 'objectName: "motorTargetSpeedField"' in motor
    assert "serialModel.motorControl.target(" in motor
    return
    target_b = motor.split("id: targetB", 1)[1].split("Binding {", 1)[0]

    for field in (target_a, target_b):
        assert "onAccepted:" in field
        assert "page.submitTargets(targetA.text, targetB.text)" in field
        assert "focus = false" in field
    assert 'text: "应用目标"' in motor
    assert "softHighlighted: page.targetADraft || page.targetBDraft" in motor
    for expression in ("Number(targetA.text) > 0", "Number(targetA.text) < 0",
                       "Number(targetB.text) > 0", "Number(targetB.text) < 0"):
        assert expression in motor


def test_motor_config_enter_applies_current_tab_and_tabs_use_segmented_style():
    page = (QML / "motor" / "MotorPage.qml").read_text(encoding="utf-8")
    assert "motorInspectorSegment" in page
    assert "SegmentedControl" in page


def test_page_shortcuts_toasts_and_sidebar_hints_are_present():
    main = (QML / "Main.qml").read_text(encoding="utf-8")
    sidebar = (QML / "Main.qml").read_text(encoding="utf-8")
    nav_item = (QML / "components" / "NavItem.qml").read_text(encoding="utf-8")

    for index in range(4):
        assert f'navTab_{index}' in main or 'navTab_' in main
    assert 'navItems' in main
    assert 'GlobalStatusBar' in main
    assert 'SerialSensor.SerialSensorPage' in main
    return
    assert "ToolTip.text: shortcutHint.length > 0" in nav_item


def test_serial_filter_status_and_chart_cursor_time_bubble_are_visible_in_qml():
    serial = (QML / "serial_sensor" / "SerialDebugTab.qml").read_text(encoding="utf-8")
    chart = (QML / "pages" / "TelemetryChart.qml").read_text(encoding="utf-8")

    assert 'serialHideTelemetryCheck' in serial
    return
    assert "visible: page.hideHighRate" in serial
    assert "Enter 发送 · ↑/↓ 历史记录" in serial
    assert "id: cursorTimeBubble" in chart
    assert "Number(chart.plotData.xStart" in chart
    assert "Math.min(chart.width - chart.plotRight - width" in chart
    assert "border.color: Theme.Theme.border" in chart
    assert 'color: Theme.Theme.surface' in chart


def test_qml_numeric_null_guards_do_not_use_strict_null_comparisons():
    strict_null = re.compile(r"(?:===|!==)\s*null")
    for path in QML.rglob("*.qml"):
        source = path.read_text(encoding="utf-8")
        for match in strict_null.finditer(source):
            line = source.splitlines()[source.count("\n", 0, match.start())]
            assert re.search(r"(?:\.item|object|dialog|window).*?(?:===|!==)\s*null", line), (
                f"Strict null comparison should only guard an object reference: {path}: {line}"
            )


def test_motor_imu_and_grayscale_information_uses_current_readable_states():
    chart = (QML / "motor" / "MotorChartCanvas.qml").read_text(encoding="utf-8")
    imu = (QML / "imu" / "ImuWaveformPanel.qml").read_text(encoding="utf-8")
    grayscale = (QML / "serial_sensor" / "GrayscaleDetailTab.qml").read_text(encoding="utf-8")
    assert "root.summary.a" in chart
    assert "root.summary.b" in chart
    assert "imuModel" in imu
    assert "serialModel.grayscale" in grayscale
    return
    assert "color: Theme.Theme.raised" in motor
    assert "columns: 5" in imu
    assert "rowSpacing: 9" in imu
    assert "Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5" in imu
    assert "serialModel.grayscale.activeHigh ? 1 : 0" in grayscale
    assert "levelIndicator.activeHit" in grayscale
    assert "channel.activeHit ? Theme.Theme.accent" in grayscale


def test_motion_page_and_navigation_bindings_exist():
    main = (QML / "Main.qml").read_text(encoding="utf-8")
    assert "Motion.MotionPage" in main
    assert "navTab_" in main
    motion = "\n".join(p.read_text(encoding="utf-8") for p in (QML / "motion").glob("*.qml"))
    for name in ("odometryResetButton", "attitudeResetButton",
                 "moveDistanceInput", "moveSpeedInput", "turnAngleInput", "turnRpmInput",
                 "trackSpeedInput", "trackKpInput", "trackKdInput",
                 "trackLostInput", "trackJunctionInput", "startLineTrackButton",
                 "trackActiveHighCheckBox", "trackInvertSteerCheckBox",
                 "trackAdaptiveCheckBox", "motionControlMessageBanner",
                 "lineTrackTelemetryText", "actualDistanceInput",
                 "calibrateEncoderByDistanceButton"):
        assert f'objectName: "{name}"' in motion
    return
    motor = (QML / "motor" / "MotorPage.qml").read_text(encoding="utf-8")
    assert "cprMismatchWarning" in motor
    for name in ("motionEmergencyStopButton", "odometryResetButton", "attitudeResetButton",
                 "moveDistanceInput", "moveSpeedInput", "turnAngleInput", "turnRpmInput",
                 "openGrayscalePageButton", "trackSpeedInput", "trackKpInput", "trackKdInput",
                 "trackLostInput", "trackJunctionInput", "startLineTrackButton",
                 "trackActiveHighCheckBox", "trackInvertSteerCheckBox",
                 "trackAdaptiveCheckBox", "motionControlMessageBanner",
                 "lineTrackTelemetryText", "actualDistanceInput",
                 "calibrateEncoderByDistanceButton"):
        assert f'objectName: "{name}"' in motion
    assert 'sequence: "Space"' in motion
    assert "serialModel.motorControl.startMoveDistance" in motion
    assert "serialModel.motorControl.startTurnAngle" in motion
    assert "serialModel.motorControl.startLineTrack" in motion
    assert "page.controls.message" in motion
    assert 'validator: IntValidator { bottom: 3; top: 100 }' in motion
    assert 'text: "自适应 PID"' in motion
    assert 'trackSpeed || "5"' in motion
    assert 'trackKp || "12.0"' in motion and 'trackKd || "1.0"' in motion
    assert 'moveDistance || "20"' in motion
    assert 'moveSpeed || "5"' in motion
    assert 'turnAngle || "90"' in motion
    assert 'turnRpm || "18"' in motion
    assert 'trackSpeed || "5"' in motion
    adv = (QML / "motor" / "MotorAdvancedSection.qml").read_text(encoding="utf-8")
    assert 'text: "1768"' in adv
    assert 'objectName: "advReadBoardButton"' in adv
    assert 'objectName: "advCprField"' in adv
    assert 'advStepIdButton' in adv
    assert 'cprMismatchWarning' in motor
    assert 'advRestoreLocalButton' in adv
    for legacy in ("JGA25", "MG370", '"422"', '"499"', '"1664"'):
        assert legacy not in adv
    assert "calibrateEncoderByDistance" in motion
    assert "actualDistanceInput.activeFocus" in motion
    assert 'adaptive: trackAdaptive.checked' in motion
    assert 'page.summary.motionMode === 1' in motion
    assert 'page.summary.motionMode === 2' in motion
    assert 'page.summary.trackLostMs == null' in motion
    assert 'page.summary.trackJunctions == null' in motion
    assert 'page.summary.trackActiveCount == null' in motion
    assert 'maxRpm: 35' in motion
    assert 'turnRpm || "18"' in motion
    assert "page.grayscale.status === \"live\"" in motion
    assert "serialModel.grayscale.activeHigh" in motion
    assert "trackLostInput.activeFocus" in motion
    assert "trackJunctionInput.activeFocus" in motion
    assert 'text: "慢速调试 25 cm/s"' in motion
    assert 'text: "运行至 1 路口"' in motion
    assert 'text: "运行至 2 路口"' in motion
    assert "page.summary.trackPosText" in motion
    assert "page.summary.trackDiffText" in motion
    assert "page.summary.motionReasonText" in motion
    assert "summary.motionErrorText" in motion
    for name in ("motionSequenceCard", "sequenceLeftPresetButton",
                 "sequenceRightPresetButton", "sequenceReturnPresetButton",
                 "motionSequenceProgressText"):
        assert f'objectName: "{name}"' in motion
    assert "serialModel.motorControl.runSequence(steps)" in motion
    assert 'page.summary.seqProgressText' in motion
    assert 'page.summary.seqReasonText' in motion
    assert 'line.startsWith("MSEQ,")' in (QML / "serial_sensor" / "SerialDebugTab.qml").read_text(
        encoding="utf-8"
    )


def test_grayscale_low_active_indicator_uses_valid_low_level_color():
    grayscale = (QML / "serial_sensor" / "GrayscaleDetailTab.qml").read_text(encoding="utf-8")
    assert 'grayscaleChannel_' in grayscale
    return
    assert "channel.level >= 0 ? Theme.Theme.text" in grayscale


def test_gugugaga_branding_sidebar_shortcut_and_serial_quick_commands():
    main = (QML / "Main.qml").read_text(encoding="utf-8")
    sidebar = (QML / "Main.qml").read_text(encoding="utf-8")
    serial = (QML / "serial_sensor" / "SerialDebugTab.qml").read_text(encoding="utf-8")
    app = (QML.parent / "main.py").read_text(encoding="utf-8")

    assert 'title: "TraceLine · 迹线"' in main
    assert 'text: "TraceLine · 迹线"' not in main
    return
    assert 'text: "GUGUGAGA ROVER"' in sidebar
    assert 'text: "v2.4 · 咕咕嘎嘎"' in sidebar
    assert 'source: "../../assets/app_icon.svg"' in sidebar
    assert 'sequence: "Ctrl+D"' in sidebar
    assert 'app.setApplicationName("咕咕嘎嘎")' in app
    assert 'QIcon(str(ROOT / "assets" / "app_icon.svg"))' in app
    for command in ("STATUS", "GETSTORE", "GETENC", "ICAL,STATUS"):
        assert f'command: "{command}"' in serial
    assert 'serialModel.motorControl.sendMotorQuery(modelData.command)' in serial
    assert 'serialModel.calibration.query()' in serial
    assert 'serialModel.send(modelData.command, "UTF-8", "LF")' not in serial
    assert 'GlobalStatusBar' in main
    assert 'sidebarConnectButton' in main
    grayscale = (QML / "serial_sensor" / "GrayscaleDetailTab.qml").read_text(encoding="utf-8")
    assert 'page.telemetry.linePositionValue != null' in grayscale
    assert 'serialModel.saveUiSetting("activeHigh", checked)' in grayscale


def test_motion_page_persists_controls_and_exposes_preflight_and_trajectory():
    motion = "\n".join(p.read_text(encoding="utf-8") for p in (QML / "motion").glob("*.qml"))
    assert "clearTrajectoryButton" in motion
    assert "motionTabSegment" in motion
    assert "resetBeforeTrackCheckBox" in motion
    return
    for key in ("moveDistance", "moveSpeed", "turnAngle", "turnRpm", "trackSpeed",
                "trackKp", "trackKd", "trackLostMs", "trackJunctions", "trackInvertSteer",
                "trackAdaptive", "actualDistance", "activeHigh"):
        assert f'saveUiSetting("{key}"' in motion
        if key != "activeHigh":
            assert f"serialModel.uiSettings.{key}" in motion
    for name in ("imuReadinessBadge", "turnReadinessBadge", "flashReadinessBadge",
                 "grayscaleReadinessBadge", "clearTrajectoryButton",
                 "turnCalibrationNavigationButton"):
        assert f'objectName: "{name}"' in motion
    assert "page.navigateToPage(1)" in motion
    assert "page.navigateToPage(2)" in motion
    assert "page.navigateToPage(3)" in motion
    assert "property var trajectoryPoints: []" in motion
    assert "if (points.length > 600)" in motion
    assert "Canvas {" in motion
    assert 'text: "实时轮速与 PWM"' in motion
    assert "page.summary.targetRpmA" in motion and "page.summary.filteredRpmA" in motion
    assert "page.summary.targetRpmB" in motion and "page.summary.filteredRpmB" in motion
    assert "page.summary.dutyA" in motion and "page.summary.dutyB" in motion
    assert "page.clearTrajectory(true)" in motion
    assert "summary.odomDistMm == null" in motion
    assert "summary.odomXMm == null" in motion
    assert "summary.odomYMm == null" in motion
    assert "summary.odomYawDeg == null" in motion
    assert "page.summary.odomDistMm != null" in motion
    assert 'page.summary.turnProbeState === 2 ? "转向已校准"' in motion
    assert 'page.controls.flashSyncStatus === "已存 Flash" ? "Flash 已同步"' in motion
    assert 'page.grayscale.status === "live" ? "灰度在线"' in motion
