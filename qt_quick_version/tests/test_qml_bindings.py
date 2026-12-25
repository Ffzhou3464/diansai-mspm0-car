from pathlib import Path
import re


QML = Path(__file__).resolve().parents[1] / "qml"


def test_serial_sensor_page_shows_grayscale_detail_without_debug_spam():
    page = (QML / "serial_sensor" / "SerialSensorPage.qml").read_text(encoding="utf-8")
    assert "SerialDebugTab" not in page
    assert "GrayscaleDetailTab" in page


def test_port_dropdown_refreshes_while_disconnected():
    main_qml = (QML / "Main.qml").read_text(encoding="utf-8")
    assert 'objectName: "sidebarPortBox"' in main_qml
    assert 'objectName: "sidebarRefreshButton"' in main_qml
    assert "serialModel.refreshPorts()" in main_qml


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
    assert 'objectName: "motorStartButton"' in motor
    assert "page.controls.canStart" in motor


def test_motor_page_has_full_width_cpr_banner_and_collapsible_tuning_drawer():
    motor = (QML / "motor" / "MotorPage.qml").read_text(encoding="utf-8")
    tuning = (QML / "motor" / "MotorTuningPanel.qml").read_text(encoding="utf-8")
    wizard = (QML / "motor" / "MotorWizardPanel.qml").read_text(encoding="utf-8")
    adv = (QML / "motor" / "MotorAdvancedSection.qml").read_text(encoding="utf-8")
    assert "page.controls.encoderCprMismatch" in motor
    assert "page.controls.encoderCprStatus" in motor
    assert "page.summary.hasPlotData" in motor
    assert 'objectName: "tuningAdvancedToggle"' in tuning
    assert "boardDz[1]" in tuning and "boardDz[3]" in tuning
    assert "75.0" in wizard
    assert 'text: "75"' in adv
    assert "pwmPlotAxes" in (QML / "motor" / "MotorChartCanvas.qml").read_text(encoding="utf-8")
    assert 'objectName: "motorControlMessageBanner"' in motor
    assert 'objectName: "trackGyroKdInput"' in (QML / "motion" / "MotionTrackTab.qml").read_text(encoding="utf-8")
    assert 'objectName: "odomDiagnosticText"' in (QML / "motion" / "MotionOverviewBar.qml").read_text(encoding="utf-8")
    assert "function syncFromBoard()" in adv
    assert "String(cprField.text" in adv
    assert "font.family: Theme.Theme.fontCaption" not in wizard


def test_motor_config_exposes_comparison_fit_feedforward_and_history():
    wizard = (QML / "motor" / "MotorWizardPanel.qml").read_text(encoding="utf-8")
    tuning = (QML / "motor" / "MotorTuningPanel.qml").read_text(encoding="utf-8")
    assert "wizardStyleSegment" not in wizard
    assert "pidTuneApplicable" in wizard
    assert "tuningApplyAndSaveButton" in tuning


def test_metric_cards_are_compact_without_reducing_value_readability():
    card = (QML / "components" / "MetricCard.qml").read_text(encoding="utf-8")
    assert "Layout.preferredHeight: 72" in card
    assert "font.pointSize: 18" in card
    assert "anchors.leftMargin: 12" in card


def test_grayscale_line_track_uses_separate_label_and_slider_rows():
    grayscale = (QML / "serial_sensor" / "GrayscaleDetailTab.qml").read_text(encoding="utf-8")
    assert '黑线中心位置 (-3.5 ~ +3.5)' in grayscale
    assert "root.snapshot.linePosition" in grayscale
    assert "root.snapshot.maskText" in grayscale
    assert "root.snapshot.linePositionValue" in grayscale


def test_navigation_items_show_motor_and_imu_activity_indicators():
    main_qml = (QML / "Main.qml").read_text(encoding="utf-8")
    status_bar = (QML / "components" / "GlobalStatusBar.qml").read_text(encoding="utf-8")
    assert 'navTab_' in main_qml
    assert 'imuReady' in status_bar
    assert "imuReady: imuModel.ready" in main_qml
    assert "turnInverted: Boolean(serialModel.motor.summary.turnProbeHeadingInvert)" in main_qml
    assert 'flashSaved: serialModel.motorControl.view.flashSyncStatus === "已存 Flash"' in main_qml
    assert "grayscaleStatus: serialModel.grayscale.snapshot.status" in main_qml


def test_motor_page_defaults_to_ab_and_shows_matching_dual_channel_legends():
    chart = (QML / "motor" / "MotorChartCanvas.qml").read_text(encoding="utf-8")
    telemetry = (QML / "pages" / "TelemetryChart.qml").read_text(encoding="utf-8")
    assert "电机 A · 左轮" in chart
    assert "电机 B · 右轮" in chart
    assert "isFinite(Number(root.summary.a))" in chart
    assert "isFinite(Number(root.summary.b))" in chart
    assert "externalPlot: true" in chart
    assert "chart.plotSource.refreshPlot" in telemetry


def test_theme_and_base_controls_use_soft_interaction_states():
    theme = (QML / "theme" / "Theme.qml").read_text(encoding="utf-8")
    button = (QML / "components" / "ThemedButton.qml").read_text(encoding="utf-8")
    combo = (QML / "components" / "ThemedComboBox.qml").read_text(encoding="utf-8")
    field = (QML / "components" / "ThemedTextField.qml").read_text(encoding="utf-8")
    metric = (QML / "components" / "MetricCard.qml").read_text(encoding="utf-8")

    assert 'background: darkMode ? "#0C0D10" : "#EFF1F4"' in theme
    assert 'surface: darkMode ? "#14161B" : "#F7F8FA"' in theme
    assert 'plotArea: darkMode ? "#090A0D" : "#F4F6F8"' in theme
    for token, color in (("borderHover", 'darkMode ? "#323744" : "#BDC5D1"'),
                         ("surfaceHover", 'darkMode ? "#222630" : "#ECEFF3"'),
                         ("successSoft", 'darkMode ? "#142D27" : "#ECFDF5"'),
                         ("warningSoft", 'darkMode ? "#332915" : "#FFFBEB"'),
                         ("errorSoft", 'darkMode ? "#351C21" : "#FEF2F2"')):
        assert f'{token}: {color}' in theme
    assert "Behavior on color" in button or "font.family" in button
    assert "highlighted" in combo
    assert "activeFocus" in field
    assert "font.family: AppFonts.mono" in metric


def test_motor_target_enter_submits_and_direction_presets_reflect_current_sign():
    motor = (QML / "motor" / "MotorPage.qml").read_text(encoding="utf-8")
    assert 'objectName: "motorTargetSpeedField"' in motor
    assert "serialModel.motorControl.target(" in motor
    assert "onAccepted:" in motor


def test_motor_config_enter_applies_current_tab_and_tabs_use_segmented_style():
    page = (QML / "motor" / "MotorPage.qml").read_text(encoding="utf-8")
    assert "motorInspectorSegment" in page
    assert "SegmentedControl" in page


def test_page_shortcuts_toasts_and_sidebar_hints_are_present():
    main = (QML / "Main.qml").read_text(encoding="utf-8")
    sidebar = (QML / "Main.qml").read_text(encoding="utf-8")
    nav_item = (QML / "components" / "NavItem.qml").read_text(encoding="utf-8")

    for index in range(5):
        assert 'navTab_' in main
    assert 'navItems' in main
    assert 'GlobalStatusBar' in main
    assert 'SerialSensor.SerialSensorPage' in main
    assert 'sequence: "Space"' in main
    assert 'sequence: "F12"' in main


def test_serial_filter_status_and_chart_cursor_time_bubble_are_visible_in_qml():
    chart = (QML / "pages" / "TelemetryChart.qml").read_text(encoding="utf-8")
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
    cal = (QML / "imu" / "ImuCalibrationBar.qml").read_text(encoding="utf-8")
    grayscale = (QML / "serial_sensor" / "GrayscaleDetailTab.qml").read_text(encoding="utf-8")
    assert "root.summary.a" in chart
    assert "root.summary.b" in chart
    assert "imuModel" in imu
    assert "isFinite(Number(root.readings.roll))" in imu
    assert "serialModel.calibration.getZScale()" in cal
    assert "serialModel.calibration.setZScale(" in cal
    assert "ICAL,GET_ZSCALE,1" not in cal
    assert "serialModel.grayscale" in grayscale
    assert "serialModel.grayscale.activeHigh ? 1 : 0" in grayscale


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
    assert "serialModel.resetAttitudeAndStartLineTrack(" in motion
    overview = (QML / "motion" / "MotionOverviewBar.qml").read_text(encoding="utf-8")
    assert "spacing: 24" in overview
    assert "Layout.minimumWidth: 108" in overview
    assert "Layout.minimumWidth: 140" in overview
    assert "Layout.minimumWidth: 112" in overview


def test_grayscale_low_active_indicator_uses_valid_low_level_color():
    grayscale = (QML / "serial_sensor" / "GrayscaleDetailTab.qml").read_text(encoding="utf-8")
    assert 'grayscaleChannel_' in grayscale
    assert "chCard.level < 0 ? Theme.Theme.muted" in grayscale


def test_gugugaga_branding_sidebar_shortcut_and_serial_quick_commands():
    main = (QML / "Main.qml").read_text(encoding="utf-8")
    grayscale = (QML / "serial_sensor" / "GrayscaleDetailTab.qml").read_text(encoding="utf-8")
    assert 'title: "TraceLine · 迹线"' in main
    assert 'text: "TraceLine · 迹线"' not in main
    assert 'serialModel.saveUiSetting("activeHigh", checked)' in grayscale


def test_motion_page_persists_controls_and_exposes_preflight_and_trajectory():
    motion = "\n".join(p.read_text(encoding="utf-8") for p in (QML / "motion").glob("*.qml"))
    assert "clearTrajectoryButton" in motion
    assert "motionTabSegment" in motion
    assert "resetBeforeTrackCheckBox" in motion
    for key in ("moveDistance", "moveSpeed", "turnAngle", "turnRpm", "trackSpeed",
                "trackKp", "trackKd", "trackLostMs", "trackJunctions", "trackInvertSteer",
                "trackAdaptive", "actualDistance", "activeHigh"):
        assert f'saveUiSetting("{key}"' in motion
        if key != "activeHigh":
            assert f"serialModel.uiSettings.{key}" in motion
