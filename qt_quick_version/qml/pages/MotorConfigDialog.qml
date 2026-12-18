import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import "../theme" as Theme
import "../components"

Dialog {
    id: dialog
    objectName: "motorConfigDialog"
    required property var controls
    property var settings: controls.pid
    property bool draftsDirty: false
    property bool readPending: false
    property int observedConfigRevision: controls.configRevision
    property var offlineProfiles: visible && !controls.connected
                                  ? serialModel.motorControl.savedProfiles() : ({})
    property var offlineConfig: offlineProfiles[savedPort.currentText] || ({})
    readonly property var modelA: serialModel.motor.summary.stepIdModels['a']
                                  ? serialModel.motor.summary.stepIdModels['a'] : ({})
    readonly property var modelB: serialModel.motor.summary.stepIdModels['b']
                                  ? serialModel.motor.summary.stepIdModels['b'] : ({})
    readonly property var recommendation: serialModel.motor.summary.pidTuneRecommendation
                                          ? serialModel.motor.summary.pidTuneRecommendation : ({})
    title: "共享 PID、死区与编码器"
    modal: true
    anchors.centerIn: Overlay.overlay
    width: 640
    height: Math.min(fields.implicitHeight + topPadding + bottomPadding
                     + (header ? header.height : 0) + (footer ? footer.height : 0),
                     Overlay.overlay.height - 32)
    standardButtons: Dialog.Close
    onOpened: {
        dialog.observedConfigRevision = dialog.controls.configRevision
        dialog.readPending = false
        dialog.syncDrafts()
    }

    function fmt(value, digits) {
        return value == null ? "—" : Number(value).toFixed(digits)
    }

    function boardPid(index, scale) {
        const pid = dialog.controls.pid || []
        return pid.length ? fmt(pid[index] / scale, 3) : "—"
    }

    function tuneValue(key, digits) {
        return fmt(dialog.recommendation[key], digits == null ? 3 : digits)
    }

    function syncDrafts() {
        const pid = dialog.controls.pid || []
        const deadzone = dialog.controls.deadzone || []
        const encoder = dialog.controls.encoder || []
        kp.text = pid.length ? (pid[0] / 1000).toFixed(3) : ""
        ki.text = pid.length ? (pid[1] / 1000).toFixed(3) : ""
        kd.text = pid.length ? (pid[2] / 1000).toFixed(3) : ""
        duty.text = pid.length ? String(pid[3]) : ""
        speedLimit.text = pid.length ? serialModel.motorControl.speedText(pid[4]) : ""
        aForward.text = deadzone.length ? String(deadzone[0]) : ""
        aReverse.text = deadzone.length ? String(deadzone[1]) : ""
        bForward.text = deadzone.length ? String(deadzone[2]) : ""
        bReverse.text = deadzone.length ? String(deadzone[3]) : ""
        cprA.text = encoder.length ? String(encoder[0]) : ""
        cprB.text = encoder.length ? String(encoder[1]) : ""
        invertA.checked = encoder.length > 2 && encoder[2] === 1
        invertB.checked = encoder.length > 3 && encoder[3] === 1
        const feedforward = dialog.controls.feedforward || []
        ffA.text = feedforward.length ? String(feedforward[0]) : ""
        ffB.text = feedforward.length ? String(feedforward[1]) : ""
        dialog.draftsDirty = false
    }

    contentItem: ScrollView {
        id: configScroll
        clip: true
        contentWidth: availableWidth
        contentHeight: fields.implicitHeight
        ColumnLayout {
            id: fields
            width: configScroll.availableWidth
            spacing: 10
            ColumnLayout {
                Layout.fillWidth: true
                visible: !dialog.controls.connected
                spacing: 10
                Label {
                    Layout.fillWidth: true
                    text: savedPort.count > 0 ? "离线查看 · 本机保存的配置"
                                              : "本机暂无已保存配置。连接后应用参数，板端确认成功即保存。"
                    wrapMode: Text.WordWrap
                }
                ThemedComboBox {
                    id: savedPort
                    visible: count > 0
                    model: Object.keys(dialog.offlineProfiles).sort()
                }
                Label {
                    Layout.fillWidth: true
                    visible: savedPort.count > 0
                    wrapMode: Text.WordWrap
                    text: {
                        function pidText(values) {
                            return values ? "Kp " + (values[0] / 1000).toFixed(3)
                                   + "   Ki " + (values[1] / 1000).toFixed(3)
                                   + "   Kd " + (values[2] / 1000).toFixed(3)
                                   + "   上限 " + values[3] + " ‰ / "
                                   + serialModel.motorControl.speedText(values[4]) + " cm/s"
                                          : "未保存"
                        }
                        const data = dialog.offlineConfig
                        const pid = data.shared_pid ? "共享 PID   " + pidText(data.shared_pid)
                                  : data.pid ? "旧 A 路 PID   " + pidText(data.pid.A)
                                               + "\n旧 B 路 PID   " + pidText(data.pid.B)
                                             : "PID   未保存"
                        const dz = data.deadzone
                        const enc = data.encoder
                        const targets = data.targets
                        return pid + "\n死区 A正 / A反 / B正 / B反   " + (dz ? dz.join(" / ") + " ‰" : "未保存")
                               + "\n编码器 A / B   " + (enc ? enc[0] + " / " + enc[1]
                                                              + " 计数/圈，反向 " + enc[2] + " / " + enc[3] : "未保存")
                               + "\n目标 A / B   " + (targets ? serialModel.motorControl.speedText(targets[0]) + " / "
                                  + serialModel.motorControl.speedText(targets[1]) + " cm/s" : "未保存")
                    }
                }
                RowLayout {
                    Layout.fillWidth: true
                    visible: !dialog.controls.connected
                    ThemedButton {
                        text: "自动测死区"
                        enabled: false
                    }
                    ThemedButton {
                        text: "自动整定 PID"
                        enabled: false
                    }
                }
                Label {
                    Layout.fillWidth: true
                    visible: !dialog.controls.connected
                    text: "连接电机板并确认编码器反馈有效后，才可运行自动测死区和自动整定 PID。"
                    color: Theme.Theme.secondary
                    wrapMode: Text.WordWrap
                }
            }
            ColumnLayout {
                Layout.fillWidth: true
                visible: dialog.controls.connected
                spacing: 8
                Rectangle {
                    Layout.fillWidth: true
                    implicitHeight: wizardCardCol.implicitHeight + 16
                    color: Theme.Theme.surface
                    border.color: Theme.Theme.border
                    border.width: 1
                    radius: 6
                    ColumnLayout {
                        id: wizardCardCol
                        anchors.fill: parent
                        anchors.margins: 8
                        spacing: 6
                        Label {
                            text: "一键电机标定（1.死区 → 2.转向 → 3.PID辨识 → 4.应用并保存）"
                            font.bold: true
                            color: Theme.Theme.text
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            spacing: 6
                            ThemedButton {
                                text: "开始一键标定"
                                highlighted: true
                                enabled: dialog.controls.canEdit && serialModel.motorControl.wizardState !== "running"
                                onClicked: serialModel.motorControl.startMotorCalibrationWizard(wizardPauseCheck.checked, 40, 160)
                            }
                            ThemedButton {
                                text: "继续 STEPID"
                                highlighted: true
                                visible: serialModel.motorControl.wizardState === "paused"
                                onClicked: serialModel.motorControl.continueCalibrationWizard()
                            }
                            ThemedButton {
                                text: "取消"
                                enabled: serialModel.motorControl.wizardState === "running" || serialModel.motorControl.wizardState === "paused"
                                onClicked: serialModel.motorControl.cancelCalibrationWizard()
                            }
                            CheckBox {
                                id: wizardPauseCheck
                                text: "STEPID 前暂停（小场地）"
                                checked: true
                            }
                            Item { Layout.fillWidth: true }
                            ThemedButton {
                                text: "一键应用全部并保存"
                                highlighted: true
                                enabled: dialog.controls.canEdit && serialModel.motor.summary.pidTuneReady
                                onClicked: {
                                    const values = serialModel.motor.summary.pidTuneRecommendation
                                    const ffAVal = dialog.modelA.kv > 0 ? Math.min(8.0, Math.max(0.3, Number(dialog.modelA.kv))) : Number(ffA.text || 2.8)
                                    const ffBVal = dialog.modelB.kv > 0 ? Math.min(8.0, Math.max(0.3, Number(dialog.modelB.kv))) : Number(ffB.text || 2.8)
                                    kp.text = Number(values.kp).toFixed(3)
                                    ki.text = Number(values.ki).toFixed(3)
                                    kd.text = Number(values.kd).toFixed(3)
                                    ffA.text = ffAVal.toFixed(2)
                                    ffB.text = ffBVal.toFixed(2)
                                    dialog.draftsDirty = false
                                    serialModel.motorControl.applyAllAndSave(
                                        Number(values.kp), Number(values.ki), Number(values.kd),
                                        Number(dutyLimit.text || 600), Number(speedLimit.text || 40),
                                        ffAVal, ffBVal
                                    )
                                }
                            }
                        }
                        Label {
                            Layout.fillWidth: true
                            visible: serialModel.motorControl.wizardMessage.length > 0
                            text: "向导状态 [" + serialModel.motorControl.wizardState + " · " + serialModel.motorControl.wizardStep + "/4]：" + serialModel.motorControl.wizardMessage
                            color: serialModel.motorControl.wizardState === "failed" ? Theme.Theme.warning : Theme.Theme.secondary
                            wrapMode: Text.WordWrap
                        }
                    }
                }
                RowLayout {
                    Layout.fillWidth: true
                    visible: dialog.controls.canQuery && !dialog.controls.canEdit
                    Label {
                        Layout.fillWidth: true
                        text: "电机使能中，修改 PID / 死区 / 编码器与保存参数前请先点击「停止电机」"
                        color: Theme.Theme.warning
                        font.bold: true
                        wrapMode: Text.WordWrap
                    }
                    ThemedButton {
                        text: "停止电机"
                        enabled: dialog.controls.connected
                        highlighted: true
                        onClicked: serialModel.motorControl.stop()
                    }
                }
                Label {
                    Layout.fillWidth: true
                    text: dialog.controls.storeText
                    wrapMode: Text.WordWrap
                }
                RowLayout {
                    CheckBox {
                        id: persistOnApply
                        text: "应用后保存到板端"
                        checked: true
                        enabled: dialog.controls.canSave
                    }
                    ThemedButton {
                        text: "保存当前配置到板端"
                        enabled: dialog.controls.canSave
                        ToolTip.visible: hovered && !enabled
                        ToolTip.text: !dialog.controls.canTune ? "请先停止电机并等待板端状态确认。"
                                     : !dialog.controls.storeSupported ? "当前固件不支持掉电保存。"
                                     : "连接后读取完整配置再保存。"
                        onClicked: serialModel.motorControl.saveBoard()
                    }
                }
                Label {
                    Layout.fillWidth: true
                    visible: text.length > 0
                    text: dialog.controls.saveStatus
                    wrapMode: Text.WordWrap
                }
                RowLayout {
                    ThemedButton {
                        text: "读取板端配置"
                        enabled: dialog.controls.canQuery
                        ToolTip.visible: hovered && !enabled
                        ToolTip.text: "请等待当前请求完成并保持串口连接。"
                        onClicked: {
                            dialog.observedConfigRevision = dialog.controls.configRevision
                            dialog.draftsDirty = false
                            dialog.readPending = true
                            serialModel.motorControl.query()
                        }
                    }
                    ThemedButton {
                        text: "恢复本机配置"
                        enabled: dialog.controls.canRestore
                                 && (!dialog.controls.legacyConflict || legacyAxis.currentIndex > 0)
                        onClicked: serialModel.motorControl.restore(
                            dialog.controls.legacyConflict ? legacyAxis.currentText : "")
                    }
                }
                RowLayout {
                    visible: dialog.controls.legacyConflict
                    Label { text: "旧 A/B 参数不同，选一路作为共享值" }
                    ThemedComboBox { id: legacyAxis; model: ["请选择", "A", "B"] }
                }
                Label {
                    visible: dialog.controls.legacyConflict && legacyAxis.currentIndex > 0
                    text: {
                        const old = dialog.controls.legacyPid[legacyAxis.currentText]
                        return old ? "旧 " + legacyAxis.currentText + " 路  Kp " + old[0]/1000
                               + " · Ki " + old[1]/1000 + " · Kd " + old[2]/1000
                               + " · " + old[3] + " ‰ / " + serialModel.motorControl.speedText(old[4]) + " cm/s" : ""
                    }
                }
                TabBar {
                    id: configTabs
                    Layout.fillWidth: true
                    spacing: 4
                    background: Rectangle {
                        radius: 10
                        color: Theme.Theme.raised
                        border.width: 1
                        border.color: Theme.Theme.border
                    }
                    TabButton {
                        id: pidTab
                        text: "PID 与自动整定"
                        implicitHeight: 36
                        background: Rectangle {
                            radius: 8
                            color: pidTab.checked ? Theme.Theme.surface
                                 : pidTab.hovered ? Theme.Theme.surfaceHover : "transparent"
                            border.width: pidTab.checked ? 1 : 0
                            border.color: Theme.Theme.border
                        }
                        contentItem: Text {
                            text: pidTab.text
                            color: pidTab.checked ? Theme.Theme.accent : Theme.Theme.secondary
                            font.family: AppFonts.ui
                            font.pointSize: 9
                            font.bold: pidTab.checked
                            horizontalAlignment: Text.AlignHCenter
                            verticalAlignment: Text.AlignVCenter
                        }
                    }
                    TabButton {
                        id: deadzoneTab
                        text: "死区与自动标定"
                        implicitHeight: 36
                        background: Rectangle {
                            radius: 8
                            color: deadzoneTab.checked ? Theme.Theme.surface
                                 : deadzoneTab.hovered ? Theme.Theme.surfaceHover : "transparent"
                            border.width: deadzoneTab.checked ? 1 : 0
                            border.color: Theme.Theme.border
                        }
                        contentItem: Text {
                            text: deadzoneTab.text
                            color: deadzoneTab.checked ? Theme.Theme.accent : Theme.Theme.secondary
                            font.family: AppFonts.ui
                            font.pointSize: 9
                            font.bold: deadzoneTab.checked
                            horizontalAlignment: Text.AlignHCenter
                            verticalAlignment: Text.AlignVCenter
                        }
                    }
                    TabButton {
                        id: encoderTab
                        text: "编码器与存储"
                        implicitHeight: 36
                        background: Rectangle {
                            radius: 8
                            color: encoderTab.checked ? Theme.Theme.surface
                                 : encoderTab.hovered ? Theme.Theme.surfaceHover : "transparent"
                            border.width: encoderTab.checked ? 1 : 0
                            border.color: Theme.Theme.border
                        }
                        contentItem: Text {
                            text: encoderTab.text
                            color: encoderTab.checked ? Theme.Theme.accent : Theme.Theme.secondary
                            font.family: AppFonts.ui
                            font.pointSize: 9
                            font.bold: encoderTab.checked
                            horizontalAlignment: Text.AlignHCenter
                            verticalAlignment: Text.AlignVCenter
                        }
                    }
                }
                StackLayout {
                    id: configPages
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    currentIndex: configTabs.currentIndex
                    ColumnLayout {
                        Layout.fillWidth: true
                        Label {
                            text: "A / B 共享 PID"
                            font.bold: true
                        }
                GridLayout {
                    columns: 4
                    Label { text: "Kp" }
                    ThemedTextField {
                        id: kp
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: pidApplyButton.click()
                    }
                    Label { text: "Ki" }
                    ThemedTextField {
                        id: ki
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: pidApplyButton.click()
                    }
                    Label { text: "Kd" }
                    ThemedTextField {
                        id: kd
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: pidApplyButton.click()
                    }
                    Label { text: "PWM 上限 ‰" }
                    ThemedTextField {
                        id: duty
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: pidApplyButton.click()
                    }
                    Label { text: "速度上限 cm/s" }
                    ThemedTextField {
                        id: speedLimit
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: pidApplyButton.click()
                    }
                    ThemedButton {
                        id: pidApplyButton
                        text: persistOnApply.enabled && persistOnApply.checked ? "应用 PID 并保存" : "应用双路 PID"
                        Layout.columnSpan: 2
                        enabled: dialog.controls.canTune
                        ToolTip.visible: hovered && !enabled
                        ToolTip.text: "需要连接、读取到共享 PID 且电机停止。"
                        onClicked: serialModel.motorControl.setPid(
                            kp.text, ki.text, kd.text, duty.text, speedLimit.text,
                            persistOnApply.enabled && persistOnApply.checked, true)
                    }
                }
                GridLayout {
                    id: pidComparisonTable
                    objectName: "pidComparisonTable"
                    Layout.fillWidth: true
                    columns: 3
                    columnSpacing: 12
                    rowSpacing: 4
                    Label { Layout.fillWidth: true; text: "项目"; font.bold: true }
                    Label { Layout.fillWidth: true; text: "当前板端"; font.bold: true }
                    Label { Layout.fillWidth: true; text: "推荐 PID"; font.bold: true }
                    Label { Layout.fillWidth: true; text: "Kp" }
                    Label { Layout.fillWidth: true; text: dialog.boardPid(0, 1000) }
                    Label { Layout.fillWidth: true; text: dialog.tuneValue('kp') }
                    Label { Layout.fillWidth: true; text: "Ki" }
                    Label { Layout.fillWidth: true; text: dialog.boardPid(1, 1000) }
                    Label { Layout.fillWidth: true; text: dialog.tuneValue('ki') }
                    Label { Layout.fillWidth: true; text: "Kd" }
                    Label { Layout.fillWidth: true; text: dialog.boardPid(2, 1000) }
                    Label { Layout.fillWidth: true; text: dialog.tuneValue('kd') }
                    Label { Layout.fillWidth: true; text: "PWM 上限 ‰" }
                    Label { Layout.fillWidth: true; text: dialog.controls.pid.length ? String(dialog.controls.pid[3]) : "—" }
                    Label { Layout.fillWidth: true; text: "—" }
                    Label { Layout.fillWidth: true; text: "速度上限 cm/s" }
                    Label { Layout.fillWidth: true; text: dialog.controls.pid.length
                            ? serialModel.motorControl.speedText(dialog.controls.pid[4]) : "—" }
                    Label { Layout.fillWidth: true; text: "—" }
                }
                GridLayout {
                    id: modelFitTable
                    objectName: "modelFitTable"
                    Layout.fillWidth: true
                    columns: 3
                    columnSpacing: 12
                    rowSpacing: 4
                    Label { Layout.fillWidth: true; text: "模型拟合"; font.bold: true }
                    Label { Layout.fillWidth: true; text: "A 路"; font.bold: true }
                    Label { Layout.fillWidth: true; text: "B 路"; font.bold: true }
                    Label { Layout.fillWidth: true; text: "R²" }
                    Label { Layout.fillWidth: true; text: dialog.fmt(dialog.modelA.r2, 3) }
                    Label { Layout.fillWidth: true; text: dialog.fmt(dialog.modelB.r2, 3) }
                    Label { Layout.fillWidth: true; text: "RMSE RPM" }
                    Label { Layout.fillWidth: true; text: dialog.fmt(dialog.modelA.rmse, 2) }
                    Label { Layout.fillWidth: true; text: dialog.fmt(dialog.modelB.rmse, 2) }
                    Label { Layout.fillWidth: true; text: "Kv ‰/RPM" }
                    Label { Layout.fillWidth: true; text: dialog.fmt(dialog.modelA.kv, 3) }
                    Label { Layout.fillWidth: true; text: dialog.fmt(dialog.modelB.kv, 3) }
                    Label { Layout.fillWidth: true; text: "实测覆盖 cm/s" }
                    Label { Layout.fillWidth: true; text: dialog.fmt(dialog.modelA.y0_cm_s, 1)
                            + " ~ " + dialog.fmt(dialog.modelA.y_inf_cm_s, 1) }
                    Label { Layout.fillWidth: true; text: dialog.fmt(dialog.modelB.y0_cm_s, 1)
                            + " ~ " + dialog.fmt(dialog.modelB.y_inf_cm_s, 1) }
                }
                Label {
                    Layout.fillWidth: true
                    visible: dialog.modelA.fit_warning || dialog.modelA.coverage_warning
                             || dialog.modelB.fit_warning || dialog.modelB.coverage_warning
                    text: [dialog.modelA.fit_warning, dialog.modelA.coverage_warning,
                           dialog.modelB.fit_warning, dialog.modelB.coverage_warning]
                          .filter(value => value).join(" ")
                    color: Theme.Theme.warning
                    wrapMode: Text.WordWrap
                }
                RowLayout {
                    Layout.fillWidth: true
                    Label { text: "前馈 Kv（×1000）" }
                    ThemedTextField {
                        id: ffA
                        objectName: "ffAInput"
                        Layout.preferredWidth: 78
                        validator: IntValidator { bottom: 300; top: 8000 }
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: ffApplyButton.click()
                    }
                    ThemedTextField {
                        id: ffB
                        objectName: "ffBInput"
                        Layout.preferredWidth: 78
                        validator: IntValidator { bottom: 300; top: 8000 }
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: ffApplyButton.click()
                    }
                    ThemedButton {
                        id: ffReadButton
                        objectName: "ffReadButton"
                        text: "GETFF"
                        enabled: dialog.controls.canQuery
                        onClicked: serialModel.motorControl.sendMotorQuery("GETFF")
                    }
                    ThemedButton {
                        id: ffApplyButton
                        objectName: "ffApplyButton"
                        text: "SETFF"
                        enabled: dialog.controls.canSetFf
                        onClicked: serialModel.motorControl.setFeedforward(
                            Number(ffA.text), Number(ffB.text))
                    }
                }
                Label {
                    Layout.fillWidth: true
                    text: dialog.controls.ffText
                    color: Theme.Theme.secondary
                    wrapMode: Text.WordWrap
                }
                RowLayout {
                    Layout.fillWidth: true
                    Label { text: "base_delta / step_delta" }
                    ThemedTextField {
                        id: baseDelta
                        objectName: "baseDeltaInput"
                        Layout.preferredWidth: 64
                        text: "40"
                        validator: IntValidator { bottom: 10; top: 65535 }
                    }
                    ThemedTextField {
                        id: stepDelta
                        objectName: "stepDeltaInput"
                        Layout.preferredWidth: 64
                        text: "160"
                        validator: IntValidator { bottom: 40; top: 65535 }
                    }
                    Label {
                        Layout.fillWidth: true
                        text: "阶跃辨识参数；默认 40 / 160 ‰"
                        color: Theme.Theme.secondary
                        wrapMode: Text.WordWrap
                    }
                }
                ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 6
                    RowLayout {
                        Layout.fillWidth: true
                        ThemedButton {
                            text: "自动整定 PID"
                            enabled: dialog.controls.canTune && dialog.controls.board.enc === 1
                            ToolTip.visible: hovered && !enabled
                            ToolTip.text: "需要电机停止且编码器反馈有效。"
                            onClicked: stepIdSafety.open()
                        }
                        Label {
                            Layout.fillWidth: true
                            text: serialModel.motor.summary.stepIdStateText
                            color: serialModel.motor.summary.stepIdState === 3
                                   ? Theme.Theme.error : Theme.Theme.secondary
                            wrapMode: Text.WordWrap
                        }
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.stepIdActive
                        text: serialModel.motor.summary.stepIdPhaseText
                        color: Theme.Theme.warning
                    }
                    RowLayout {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.stepIdActive
                        Label {
                            Layout.fillWidth: true
                            text: "开环阶跃辨识进行中；可点停止电机或按空格急停。"
                            color: Theme.Theme.warning
                            wrapMode: Text.WordWrap
                        }
                        ThemedButton {
                            text: "停止电机"
                            danger: true
                            enabled: dialog.controls.connected
                            onClicked: serialModel.motorControl.stop()
                        }
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: (serialModel.motor.summary.stepIdState === 3
                                  || serialModel.motor.summary.stepIdState === 4)
                                 && serialModel.motor.summary.stepIdFailureText.length > 0
                        text: "固件停止原因：" + serialModel.motor.summary.stepIdFailureText
                        color: Theme.Theme.error
                        wrapMode: Text.WordWrap
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.stepIdState === 2
                        text: serialModel.motor.summary.stepIdResultText
                        color: serialModel.motor.summary.pidTuneReady
                               ? Theme.Theme.secondary : Theme.Theme.warning
                        wrapMode: Text.WordWrap
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.pidTuneReady
                        text: serialModel.motor.summary.stepIdModelText
                        wrapMode: Text.WordWrap
                    }
                    RowLayout {
                        visible: serialModel.motor.summary.pidTuneReady
                        Label { text: "整定风格" }
                        ThemedComboBox {
                            id: tuneStyle
                            model: ["保守", "均衡", "灵敏"]
                            currentIndex: ["conservative", "balanced", "aggressive"]
                                          .indexOf(serialModel.motor.summary.pidTuneStyle)
                            onActivated: serialModel.motor.setPidTuneStyle(
                                ["conservative", "balanced", "aggressive"][currentIndex])
                        }
                        Label {
                            Layout.fillWidth: true
                            text: serialModel.motor.summary.pidTuneRecommendationText
                            font.bold: true
                        }
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.pidTuneReady
                                 && serialModel.motor.summary.pidTuneWarningText.length > 0
                        text: serialModel.motor.summary.pidTuneWarningText
                        color: Theme.Theme.warning
                        wrapMode: Text.WordWrap
                    }
                    ThemedButton {
                        text: "填入推荐 PID"
                        enabled: serialModel.motor.summary.pidTuneReady
                        onClicked: {
                            const values = serialModel.motor.summary.pidTuneRecommendation
                            kp.text = Number(values.kp).toFixed(3)
                            ki.text = Number(values.ki).toFixed(3)
                            kd.text = Number(values.kd).toFixed(3)
                            if (dialog.modelA.kv > 0 && dialog.modelB.kv > 0) {
                                ffA.text = Math.min(8.0, Math.max(0.3, Number(dialog.modelA.kv))).toFixed(2)
                                ffB.text = Math.min(8.0, Math.max(0.3, Number(dialog.modelB.kv))).toFixed(2)
                            }
                            dialog.draftsDirty = true
                        }
                    }
                    Label {
                        Layout.fillWidth: true
                        text: "最近闭环阶跃评估 · A：" + serialModel.motor.summary.closedLoopTextA
                              + "\nB：" + serialModel.motor.summary.closedLoopTextB
                        color: Theme.Theme.secondary
                        wrapMode: Text.WordWrap
                    }
                    ColumnLayout {
                        id: closedLoopHistoryTable
                        objectName: "closedLoopHistoryTable"
                        Layout.fillWidth: true
                        spacing: 2
                        visible: serialModel.motor.summary.closedLoopHistory.length > 0
                        Label {
                            Layout.fillWidth: true
                            text: "最近 5 次闭环评估（绑定下发阶跃时板端 PID）"
                            font.bold: true
                        }
                        Repeater {
                            model: serialModel.motor.summary.closedLoopHistory
                            RowLayout {
                                id: historyRow
                                required property var modelData
                                Layout.fillWidth: true
                                Label { Layout.preferredWidth: 24; text: historyRow.modelData.channel }
                                Label { Layout.preferredWidth: 62; text: historyRow.modelData.targetRpm + " RPM" }
                                Label { Layout.preferredWidth: 88; text: historyRow.modelData.pidA }
                                Label { Layout.preferredWidth: 52; text: historyRow.modelData.riseText }
                                Label { Layout.preferredWidth: 52; text: historyRow.modelData.settlingText }
                                Label {
                                    Layout.fillWidth: true
                                    Layout.minimumWidth: 0
                                    text: historyRow.modelData.diagnosis
                                    elide: Text.ElideRight
                                    font.pointSize: 7
                                }
                            }
                        }
                    }
                }
                    }
                    ColumnLayout {
                        Layout.fillWidth: true
                Label {
                    text: "死区补偿 · 最小有效 PWM（‰，0 关闭）"
                    font.bold: true
                }
                GridLayout {
                    columns: 4
                    Label { text: "A 正转" }
                    ThemedTextField {
                        id: aForward
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: deadzoneApplyButton.click()
                    }
                    Label { text: "A 反转" }
                    ThemedTextField {
                        id: aReverse
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: deadzoneApplyButton.click()
                    }
                    Label { text: "B 正转" }
                    ThemedTextField {
                        id: bForward
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: deadzoneApplyButton.click()
                    }
                    Label { text: "B 反转" }
                    ThemedTextField {
                        id: bReverse
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: deadzoneApplyButton.click()
                    }
                    ThemedButton {
                        id: deadzoneApplyButton
                        text: persistOnApply.enabled && persistOnApply.checked ? "应用死区并保存" : "应用四项死区"
                        Layout.columnSpan: 2
                        enabled: dialog.controls.canTune
                        ToolTip.visible: hovered && !enabled
                        ToolTip.text: "需要连接、读取配置且电机停止。"
                        onClicked: serialModel.motorControl.setDeadzone(
                            aForward.text, aReverse.text, bForward.text, bReverse.text,
                            persistOnApply.enabled && persistOnApply.checked)
                    }
                    Label {
                        Layout.columnSpan: 2
                        text: dialog.settings.length ? "板端当前上限 " + dialog.settings[3] + " ‰" : ""
                    }
                }
                ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 6
                    RowLayout {
                        Layout.fillWidth: true
                        ThemedButton {
                            text: "自动测死区"
                            enabled: dialog.controls.canTune && dialog.controls.board.enc === 1
                            ToolTip.visible: hovered && !enabled
                            ToolTip.text: "需要电机停止且编码器状态为有效。"
                            onClicked: probeSafety.open()
                        }
                        Label {
                            Layout.fillWidth: true
                            text: serialModel.motor.summary.probeStateText
                            color: serialModel.motor.summary.probeState === 3
                                   ? Theme.Theme.error : Theme.Theme.secondary
                            wrapMode: Text.WordWrap
                        }
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.probeStageText.length > 0
                        text: serialModel.motor.summary.probeStageText
                        color: serialModel.motor.summary.probeActive
                               ? Theme.Theme.warning : Theme.Theme.secondary
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: (serialModel.motor.summary.probeState === 3
                                  || serialModel.motor.summary.probeState === 4)
                                 && serialModel.motor.summary.probeFailureText.length > 0
                        text: "失败原因：" + serialModel.motor.summary.probeFailureText
                        color: Theme.Theme.error
                        wrapMode: Text.WordWrap
                    }
                    RowLayout {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.probeActive
                        Label {
                            Layout.fillWidth: true
                            text: "四向低位移探测进行中；可点停止电机或按空格急停。"
                            color: Theme.Theme.warning
                            wrapMode: Text.WordWrap
                        }
                        ThemedButton {
                            text: "停止电机"
                            danger: true
                            enabled: dialog.controls.connected
                            onClicked: serialModel.motorControl.stop()
                        }
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.probeState === 2
                                 || serialModel.motor.summary.probeState === 3
                                 || serialModel.motor.summary.probeState === 4
                        text: "实测起转 PWM（‰）  " + serialModel.motor.summary.probeBreakawayText
                        wrapMode: Text.WordWrap
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.probeState === 2
                                 || serialModel.motor.summary.probeState === 3
                                 || serialModel.motor.summary.probeState === 4
                        text: "推荐死区（起转值 − 10‰）  " + serialModel.motor.summary.probeRecommendedText
                        wrapMode: Text.WordWrap
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.probeFlippedMask !== 0
                        text: serialModel.motor.summary.probeFlippedText
                        color: Theme.Theme.warning
                        wrapMode: Text.WordWrap
                    }
                    ThemedButton {
                        text: "填入推荐死区"
                        enabled: serialModel.motor.summary.probeState === 2
                                 && serialModel.motor.summary.probeRecommended.length === 4
                        onClicked: {
                            const values = serialModel.motor.summary.probeRecommended
                            aForward.text = String(values[0])
                            aReverse.text = String(values[1])
                            bForward.text = String(values[2])
                            bReverse.text = String(values[3])
                            dialog.draftsDirty = true
                        }
                    }
                }
                    }
                    ColumnLayout {
                        Layout.fillWidth: true
                Label {
                    text: "编码器 · 输出轴四倍频计数/圈"
                    font.bold: true
                }
                GridLayout {
                    columns: 3
                    Label { text: "A 路" }
                    ThemedTextField {
                        id: cprA
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: encoderApplyButton.click()
                    }
                    CheckBox { id: invertA; text: "A 路编码器反向"; checked: false; onClicked: dialog.draftsDirty = true }
                    Label { text: "B 路" }
                    ThemedTextField {
                        id: cprB
                        Layout.fillWidth: true
                        onTextEdited: dialog.draftsDirty = true
                        onAccepted: encoderApplyButton.click()
                    }
                    CheckBox { id: invertB; text: "B 路编码器反向"; checked: false; onClicked: dialog.draftsDirty = true }
                }
                RowLayout {
                    ThemedButton {
                        objectName: "defaultEncoderPresetButton"
                        text: "13线 34:1 默认 (1768)"
                        onClicked: {
                            cprA.text = "1768"
                            cprB.text = "1768"
                            dialog.draftsDirty = true
                        }
                    }
                }
                Label {
                    objectName: "encoderCprStatusLabel"
                    Layout.fillWidth: true
                    text: dialog.controls.encoderCprStatus || ""
                    color: dialog.controls.encoderCprLevel === "mismatch"
                           ? Theme.Theme.error
                           : dialog.controls.encoderCprLevel === "minor"
                             ? Theme.Theme.warning : Theme.Theme.secondary
                    wrapMode: Text.WordWrap
                }
                RowLayout {
                    ThemedButton {
                        id: encoderApplyButton
                        text: persistOnApply.enabled && persistOnApply.checked ? "应用编码器并保存" : "应用编码器配置"
                        enabled: dialog.controls.canEdit && dialog.controls.encoder.length === 8
                        ToolTip.visible: hovered && !enabled
                        ToolTip.text: "先查询当前配置并停止电机，待编码器计数状态完整后再应用。"
                        onClicked: serialModel.motorControl.setEncoder(
                            cprA.text, cprB.text, invertA.checked, invertB.checked,
                            persistOnApply.enabled && persistOnApply.checked)
                    }
                }
                Label {
                    Layout.fillWidth: true
                    text: dialog.controls.encoder.length ? "最近读取的累计计数 A / B  "
                          + dialog.controls.encoder[4] + " / " + dialog.controls.encoder[5]
                          + "    非法跳变  " + dialog.controls.encoder[6] + " / " + dialog.controls.encoder[7] : "等待编码器配置"
                    wrapMode: Text.WordWrap
                }
                ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 6
                    RowLayout {
                        Layout.fillWidth: true
                        ThemedButton {
                            text: "自动校准航向方向"
                            enabled: dialog.controls.canTune && dialog.controls.board.enc === 1
                            ToolTip.visible: hovered && !enabled
                            ToolTip.text: "需要编码器有效、IMU 姿态有效且电机停止。"
                            onClicked: turnProbeSafety.open()
                        }
                        Label {
                            Layout.fillWidth: true
                            text: serialModel.motor.summary.turnProbeStateText
                            color: serialModel.motor.summary.turnProbeState === 3
                                   ? Theme.Theme.error : Theme.Theme.secondary
                            wrapMode: Text.WordWrap
                        }
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.turnProbeActive
                        text: "原地低占空比转向探测中 · 实测转角 "
                              + serialModel.motor.summary.turnProbeDeltaText
                        color: Theme.Theme.warning
                        wrapMode: Text.WordWrap
                    }
                    RowLayout {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.turnProbeActive
                        Label {
                            Layout.fillWidth: true
                            text: "探测进行中，可随时停止或按空格急停。"
                            color: Theme.Theme.warning
                            wrapMode: Text.WordWrap
                        }
                        ThemedButton {
                            text: "停止电机"
                            danger: true
                            enabled: dialog.controls.connected
                            onClicked: serialModel.motorControl.stop()
                        }
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.turnProbeState === 3
                                 || serialModel.motor.summary.turnProbeState === 4
                        text: "停止原因：" + serialModel.motor.summary.turnProbeFailureText
                        color: Theme.Theme.error
                        wrapMode: Text.WordWrap
                    }
                    Label {
                        Layout.fillWidth: true
                        visible: serialModel.motor.summary.turnProbeState === 2
                        text: "方向极性：" + serialModel.motor.summary.turnProbeHeadingInvertText
                              + " · 实测转角 " + serialModel.motor.summary.turnProbeDeltaText
                              + "。结果已写入板端 RAM；请点击上方“保存当前配置到板端”写入 Flash。"
                        color: Theme.Theme.accent
                        wrapMode: Text.WordWrap
                    }
                }
                Label {
                    Layout.fillWidth: true
                    text: dialog.controls.message + (dialog.controls.latency ? " · " + dialog.controls.latency : "")
                    wrapMode: Text.WordWrap
                }
                Label {
                    Layout.fillWidth: true
                    text: "支持掉电保存的板端默认一次应用并保存。试调时可取消勾选，只应用到板端 RAM，并保存本机副本。"
                    color: Theme.Theme.secondary
                    wrapMode: Text.WordWrap
                }
                    }
                }
            }
        }
    }

    Connections {
        target: serialModel.motorControl
        function onChanged() {
            if (dialog.controls.configRevision !== dialog.observedConfigRevision
                    && !dialog.draftsDirty)
                dialog.syncDrafts()
            dialog.observedConfigRevision = dialog.controls.configRevision
            if (dialog.readPending && dialog.controls.canQuery)
                dialog.readPending = false
        }
    }

    Dialog {
        id: probeSafety
        title: "确认自动测死区"
        modal: true
        anchors.centerIn: Overlay.overlay
        standardButtons: Dialog.Ok | Dialog.Cancel
        contentItem: Label {
            text: "请将车放在真实比赛地面，前后预留至少 30 cm 空间。探测中可点击「停止电机」或按空格急停。"
            wrapMode: Text.WordWrap
        }
        onAccepted: serialModel.motorControl.probeDeadzone()
    }

    Dialog {
        id: stepIdSafety
        title: "确认自动整定 PID"
        modal: true
        anchors.centerIn: Overlay.overlay
        standardButtons: Dialog.Ok | Dialog.Cancel
        contentItem: Label {
            text: "开始前请确认死区已经标定，车辆位于真实比赛地面，前方至少预留 1.5 m 直线空地。辨识中可点击「停止电机」或按空格急停。"
            wrapMode: Text.WordWrap
        }
        onAccepted: serialModel.motorControl.startStepId(
            Number(baseDelta.text), Number(stepDelta.text))
    }

    Dialog {
        id: turnProbeSafety
        title: "确认自动校准航向方向"
        modal: true
        anchors.centerIn: Overlay.overlay
        standardButtons: Dialog.Ok | Dialog.Cancel
        contentItem: Label {
            text: "请将车放在真实比赛地面并预留原地转向空间。探测会以低占空比旋转约 8°；确认周围无障碍，过程中可点击“停止电机”或按空格急停。"
            wrapMode: Text.WordWrap
        }
        onAccepted: serialModel.motorControl.probeTurnDirection()
    }
}
