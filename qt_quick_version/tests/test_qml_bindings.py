from pathlib import Path
import re


QML = Path(__file__).resolve().parents[1] / "qml"


def test_serial_terminal_filters_only_display_lines_and_keeps_high_rate_options():
    serial = (QML / "pages" / "SerialPage.qml").read_text(encoding="utf-8")
    assert 'text: "隐藏高频遥测"' in serial
    assert 'line.startsWith("IMU,")' in serial
    assert 'line.startsWith("MPID,")' in serial
    assert 'line.startsWith("MODOM,")' in serial
    assert 'line.startsWith("MTRK,")' in serial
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
    assert 'id: pidTab' in dialog and 'text: "PID 与自动整定"' in dialog
    assert 'id: deadzoneTab' in dialog and 'text: "死区与自动标定"' in dialog
    assert 'id: encoderTab' in dialog and 'text: "编码器与存储"' in dialog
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
    assert all(f'text: "{speed}"' in quick_row for speed in (20, 30, 40))
    assert "Layout.preferredWidth: 1" in quick_row


def test_motor_page_has_full_width_cpr_banner_and_collapsible_tuning_drawer():
    motor = (QML / "pages" / "MotorPage.qml").read_text(encoding="utf-8")
    assert 'objectName: "encoderCprMismatchBanner"' in motor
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
    dialog = (QML / "pages" / "MotorConfigDialog.qml").read_text(encoding="utf-8")
    for name in ("pidComparisonTable", "modelFitTable", "ffAInput", "ffBInput",
                 "ffReadButton", "ffApplyButton", "baseDeltaInput", "stepDeltaInput",
                 "closedLoopHistoryTable"):
        assert f'objectName: "{name}"' in dialog
    for token in ("dialog.boardPid(0, 1000)", "dialog.tuneValue('kp')",
                  "dialog.modelA.r2", "dialog.modelA.rmse", "dialog.modelA.kv",
                  "dialog.modelA.y0_cm_s", "dialog.modelA.y_inf_cm_s",
                  "serialModel.motorControl.sendMotorQuery(\"GETFF\")",
                  "serialModel.motorControl.setFeedforward(",
                  "serialModel.motor.summary.closedLoopHistory"):
        assert token in dialog
    assert 'text: "40"' in dialog and 'text: "160"' in dialog
    assert "Number(baseDelta.text), Number(stepDelta.text)" in dialog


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


def test_theme_and_base_controls_use_soft_interaction_states():
    theme = (QML / "theme" / "Theme.qml").read_text(encoding="utf-8")
    button = (QML / "components" / "ThemedButton.qml").read_text(encoding="utf-8")
    combo = (QML / "components" / "ThemedComboBox.qml").read_text(encoding="utf-8")
    field = (QML / "components" / "ThemedTextField.qml").read_text(encoding="utf-8")
    metric = (QML / "components" / "MetricCard.qml").read_text(encoding="utf-8")

    assert 'background: "#F3F6FA"' in theme
    assert 'surface: "#FFFFFF"' in theme
    assert 'plotArea: "#FFFFFF"' in theme
    for token, color in (("borderHover", "#B6C7DC"), ("surfaceHover", "#F8FAFC"),
                         ("successSoft", "#DCFCE7"), ("warningSoft", "#FEF3C7"),
                         ("errorSoft", "#FEE2E2")):
        assert f'{token}: "{color}"' in theme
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
    motor = (QML / "pages" / "MotorPage.qml").read_text(encoding="utf-8")
    target_a = motor.split("id: targetA", 1)[1].split("Binding {", 1)[0]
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
    dialog = (QML / "pages" / "MotorConfigDialog.qml").read_text(encoding="utf-8")

    assert dialog.count("onAccepted: pidApplyButton.click()") == 5
    assert dialog.count("onAccepted: deadzoneApplyButton.click()") == 4
    assert dialog.count("onAccepted: encoderApplyButton.click()") == 2
    assert "TabBar {" in dialog
    assert "color: Theme.Theme.raised" in dialog
    assert "color: pidTab.checked ? Theme.Theme.surface" in dialog
    assert "font.bold: deadzoneTab.checked" in dialog
    assert "font.bold: encoderTab.checked" in dialog


def test_page_shortcuts_toasts_and_sidebar_hints_are_present():
    main = (QML / "Main.qml").read_text(encoding="utf-8")
    sidebar = (QML / "components" / "SideBar.qml").read_text(encoding="utf-8")
    nav_item = (QML / "components" / "NavItem.qml").read_text(encoding="utf-8")

    for index in range(1, 6):
        assert f'sequence: "Ctrl+{index}"' in main
        assert f'shortcutHint: "Ctrl+{index}"' in sidebar
    for word in ("失败", "错误", "超限", "超时", "拒绝", "警告", "未保存", "断开",
                 "已连接", "已保存", "已导出", "已清理", "完成"):
        assert word in main
    assert 'property color notificationTone' in main
    assert 'property: "opacity"' in main
    assert "ToolTip.text: shortcutHint.length > 0" in nav_item


def test_serial_filter_status_and_chart_cursor_time_bubble_are_visible_in_qml():
    serial = (QML / "pages" / "SerialPage.qml").read_text(encoding="utf-8")
    chart = (QML / "pages" / "TelemetryChart.qml").read_text(encoding="utf-8")

    assert 'text: "已隐藏高频遥测刷屏"' in serial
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
    motor = (QML / "pages" / "MotorPage.qml").read_text(encoding="utf-8")
    imu = (QML / "pages" / "ImuPage.qml").read_text(encoding="utf-8")
    grayscale = (QML / "pages" / "GrayscalePage.qml").read_text(encoding="utf-8")

    assert "id: readoutColumn" in motor
    assert "color: Theme.Theme.raised" in motor
    assert "columns: 5" in imu
    assert "rowSpacing: 9" in imu
    assert "Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5" in imu
    assert "serialModel.grayscale.activeHigh ? 1 : 0" in grayscale
    assert "levelIndicator.activeHit" in grayscale
    assert "channel.activeHit ? Theme.Theme.accent" in grayscale


def test_motion_page_and_navigation_bindings_exist():
    main = (QML / "Main.qml").read_text(encoding="utf-8")
    sidebar = (QML / "components" / "SideBar.qml").read_text(encoding="utf-8")
    motion = (QML / "pages" / "MotionPage.qml").read_text(encoding="utf-8")
    motor = (QML / "pages" / "MotorPage.qml").read_text(encoding="utf-8")
    dialog = (QML / "pages" / "MotorConfigDialog.qml").read_text(encoding="utf-8")
    assert 'objectName: "motionPageShortcut"' in main
    assert "MotionPage {" in main
    assert 'objectName: "motionNavigation"' in sidebar
    assert 'label: "综合测试"' in sidebar
    assert "serialModel.motor.summary.motionActive" in sidebar
    shortcut = motor.split('sequence: "Space"', 1)[1].split("&& !speedDialog.visible", 1)[0]
    assert "|| serialModel.motor.summary.motionActive" in shortcut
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
    assert 'text: "13线 34:1 默认 (1768)"' in dialog
    assert 'objectName: "defaultEncoderPresetButton"' in dialog
    assert 'objectName: "encoderCprStatusLabel"' in dialog
    assert 'dialog.controls.encoderCprStatus' in dialog
    assert 'page.controls.encoderCprMismatch' in motor
    assert dialog.count('cprA.text = "1768"') == 1 and dialog.count('cprB.text = "1768"') == 1
    for legacy in ("JGA25", "MG370", '"422"', '"499"', '"1664"'):
        assert legacy not in dialog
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
    assert 'line.startsWith("MSEQ,")' in (QML / "pages" / "SerialPage.qml").read_text(
        encoding="utf-8"
    )


def test_grayscale_low_active_indicator_uses_valid_low_level_color():
    grayscale = (QML / "pages" / "GrayscalePage.qml").read_text(encoding="utf-8")
    assert 'levelIndicator.level >= 0 ? "#CBD5E1"' in grayscale
    assert "channel.level >= 0 ? Theme.Theme.text" in grayscale


def test_gugugaga_branding_sidebar_shortcut_and_serial_quick_commands():
    main = (QML / "Main.qml").read_text(encoding="utf-8")
    sidebar = (QML / "components" / "SideBar.qml").read_text(encoding="utf-8")
    serial = (QML / "pages" / "SerialPage.qml").read_text(encoding="utf-8")
    app = (QML.parent / "main.py").read_text(encoding="utf-8")

    assert 'title: "咕咕嘎嘎 · MSPM0 智能车控制台"' in main
    assert 'text: "咕咕嘎嘎"' in sidebar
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
    assert 'serialModel.motor.summary.odomDistMm == null' in main
    assert 'serialModel.motor.summary.odomYawDeg == null' in main
    grayscale = (QML / "pages" / "GrayscalePage.qml").read_text(encoding="utf-8")
    assert 'page.telemetry.linePositionValue != null' in grayscale
    assert 'serialModel.saveUiSetting("activeHigh", checked)' in grayscale


def test_motion_page_persists_controls_and_exposes_preflight_and_trajectory():
    motion = (QML / "pages" / "MotionPage.qml").read_text(encoding="utf-8")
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
