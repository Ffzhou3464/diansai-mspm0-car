pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Dialogs
import QtQuick.Layouts
import "../theme" as Theme
import "../components"

Item {
    id: page
    property var summary: serialModel.motor.summary
    property var controls: serialModel.motorControl.view
    property real cursorRatio: -1
    property string cursorText: ""
    property bool targetADraft: false
    property bool targetBDraft: false
    property bool targetRequestPending: false
    property bool tuningDrawerOpen: false
    property int observedTargetRevision: controls.targetRevision
    property int observedConnectionRevision: controls.connectionRevision
    readonly property string selectedChannel: channelBox.currentIndex === 0 ? "ab"
                                              : channelBox.currentIndex === 1 ? "a" : "b"
    readonly property bool comparisonMode: modeBox.currentText === "PID 对照"
    readonly property bool dualWheelMode: modeBox.currentText === "双轮对比"
    readonly property bool speedMode: ["PID 对照", "双轮对比", "速度", "目标差值"].indexOf(modeBox.currentText) >= 0
    readonly property int boardFault: controls.statusKnown ? controls.board.fault : 0
    readonly property var bothWheelSpeedLegend: [
        {label: "A 滤波", tone: "#D73651"},
        {label: "B 滤波", tone: "#008875"},
        {label: "A 目标", tone: "#2164C8"},
        {label: "B 目标", tone: "#D97706"}
    ]
    readonly property var bothWheelRawLegend: [
        {label: "A 原始", tone: "#E17C8C"},
        {label: "B 原始", tone: "#4BB5A4"}
    ]
    readonly property var bothWheelPwmLegend: [
        {label: "PWM A", tone: Theme.Theme.roll, channel: "a"},
        {label: "PWM B", tone: Theme.Theme.pitch, channel: "b"}
    ]

    function inspectAt(ratio) {
        page.cursorRatio = ratio
        page.cursorText = serialModel.motor.inspectPlot(ratio, page.selectedChannel, modeBox.currentText)
    }

    function submitTargets(a, b) {
        const revision = page.controls.targetRevision
        page.targetRequestPending = true
        serialModel.motorControl.target(a, b, true)
        if (page.controls.canQuery && !page.controls.targetPending
                && page.controls.targetRevision === revision)
            page.targetRequestPending = false
    }

    function clearTargets() {
        targetA.text = "0.00"
        targetB.text = "0.00"
        page.targetADraft = true
        page.targetBDraft = true
        page.submitTargets(targetA.text, targetB.text)
    }

    function setStraightSpeed(value) {
        targetA.text = Number(value).toFixed(2)
        targetB.text = Number(value).toFixed(2)
        page.targetADraft = true
        page.targetBDraft = true
        page.submitTargets(targetA.text, targetB.text)
    }

    function changeTimeWindow(zoomIn) {
        const values = [1, 2, 5, 10, 30, 60]
        let index = values.findIndex(value => value >= Number(timeBox.currentText))
        if (index < 0)
            index = values.length - 1
        index = Math.max(0, Math.min(values.length - 1, index + (zoomIn ? -1 : 1)))
        timeBox.currentIndex = index
    }

    function adjustTargets(delta) {
        const currentA = Number(targetA.text || "0")
        const currentB = Number(targetB.text || "0")
        targetA.text = (Number.isFinite(currentA) ? currentA + delta : delta).toFixed(2)
        targetB.text = (Number.isFinite(currentB) ? currentB + delta : delta).toFixed(2)
        page.targetADraft = true
        page.targetBDraft = true
        page.submitTargets(targetA.text, targetB.text)
    }

    function copyAToB() {
        targetB.text = targetA.text || "0"
        page.targetADraft = true
        page.targetBDraft = true
        page.submitTargets(targetA.text || "0", targetB.text)
    }

    function submitDirection(field, positive) {
        let magnitude = Math.abs(Number(field.text))
        if (!Number.isFinite(magnitude))
            magnitude = 0
        field.text = (positive ? "" : "-") + magnitude.toFixed(3)
        if (field === targetA)
            page.targetADraft = true
        else
            page.targetBDraft = true
        if (targetA.text.length === 0)
            targetA.text = "0"
        if (targetB.text.length === 0)
            targetB.text = "0"
        page.submitTargets(targetA.text, targetB.text)
    }

    Shortcut {
        sequence: "Space"
        context: Qt.WindowShortcut
        enabled: page.visible && serialModel.connected
                 && !targetA.activeFocus && !targetB.activeFocus
                 && !startDialog.visible
                 && (!configDialog.visible || serialModel.motor.summary.probeActive
                     || serialModel.motor.summary.stepIdActive
                     || serialModel.motor.summary.turnProbeActive
                     || serialModel.motor.summary.motionActive)
                 && !speedDialog.visible && !csvDialog.visible
                 && !timeBox.popup.visible && !modeBox.popup.visible
                 && !channelBox.popup.visible
        onActivated: serialModel.motorControl.stop()
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: Theme.Theme.pagePadding
        spacing: 10

        RowLayout {
            Layout.fillWidth: true
            Text {
                text: "电机 PID"
                color: Theme.Theme.text
                font.family: AppFonts.ui
                font.pointSize: 20
                font.weight: Font.DemiBold
            }
            StatusBadge {
                label: serialModel.demoMode ? "离线模拟"
                       : !serialModel.connected ? "未连接"
                       : !page.controls.statusKnown ? "等待电机状态"
                       : page.controls.board.fault > 0 ? "故障 · " + page.controls.board.fault
                       : page.controls.board.run ? "电机运行中" : "已连接 · 待机"
                tone: !serialModel.connected && !serialModel.demoMode ? Theme.Theme.secondary
                      : page.controls.statusKnown && page.controls.board.fault > 0 ? Theme.Theme.error
                      : page.controls.statusKnown && page.controls.board.run ? Theme.Theme.warning
                      : serialModel.connected ? Theme.Theme.success : Theme.Theme.accent
                active: serialModel.connected || serialModel.demoMode
            }
            StatusBadge {
                visible: serialModel.connected && serialModel.motor.summary.headingMode >= 0
                label: serialModel.motor.summary.headingMode === 3
                       ? "航向失锁，电机已停机"
                       : serialModel.motor.summary.headingState
                tone: serialModel.motor.summary.headingMode === 3 ? Theme.Theme.error
                      : serialModel.motor.summary.headingMode === 2 ? Theme.Theme.warning
                      : serialModel.motor.summary.headingMode === 1 ? Theme.Theme.warning
                      : Theme.Theme.secondary
                active: visible
            }
            StatusBadge {
                label: page.controls.flashSyncStatus
                tone: page.controls.flashSyncStatus === "已存 Flash" ? Theme.Theme.success
                      : page.controls.flashSyncStatus === "不支持保存" ? Theme.Theme.muted
                      : Theme.Theme.warning
                active: serialModel.connected
            }
            Item { Layout.fillWidth: true }
            ThemedButton {
                text: "查询状态"
                enabled: page.controls.canQuery
                onClicked: serialModel.motorControl.query()
            }
            ThemedButton {
                text: "板端轮速"
                enabled: page.controls.canReadSpeed
                onClicked: speedDialog.open()
            }
            ThemedButton {
                text: "PID / 死区 / 编码器"
                onClicked: configDialog.open()
            }
            ThemedButton {
                objectName: "tuningDrawerToggleButton"
                text: page.tuningDrawerOpen ? "收起快捷调参" : "同屏快捷调参"
                softHighlighted: page.tuningDrawerOpen
                onClicked: page.tuningDrawerOpen = !page.tuningDrawerOpen
            }
            ThemedButton {
                text: "导出 CSV"
                enabled: page.summary.received > 0
                onClicked: csvDialog.open()
            }
        }

        Rectangle {
            objectName: "encoderCprMismatchBanner"
            Layout.fillWidth: true
            Layout.minimumWidth: 0
            visible: page.controls.encoderCprMismatch
            radius: Theme.Theme.radiusCard
            color: Theme.Theme.errorSoft
            border.width: 1
            border.color: Theme.Theme.error

            RowLayout {
                anchors.fill: parent
                anchors.margins: 8
                spacing: 8
                Text {
                    Layout.fillWidth: true
                    Layout.minimumWidth: 0
                    text: "编码器 CPR 与默认 1768 差异过大：" + page.controls.encoderCprStatus
                    color: Theme.Theme.error
                    font.family: AppFonts.ui
                    font.pointSize: 8
                    font.bold: true
                    wrapMode: Text.WordWrap
                }
                ThemedButton {
                    text: "前往修正"
                    onClicked: configDialog.open()
                }
            }
        }

        Rectangle {
            Layout.fillWidth: true
            implicitHeight: targetControls.implicitHeight + 24
            radius: Theme.Theme.radiusCard
            color: Theme.Theme.surface
            border.width: 1
            border.color: Theme.Theme.border

            ColumnLayout {
                id: targetControls
                anchors.fill: parent
                anchors.margins: 12
                spacing: 8

                RowLayout {
                    Layout.fillWidth: true
                    Text {
                        text: "最终目标 cm/s"
                        color: Theme.Theme.text
                        font.family: AppFonts.ui
                        font.pointSize: 9
                    }
                    ThemedTextField {
                        id: targetA
                        Layout.preferredWidth: 88
                        placeholderText: "A 路"
                        onTextEdited: page.targetADraft = true
                        onAccepted: {
                            page.submitTargets(targetA.text, targetB.text)
                            focus = false
                        }
                    }
                    Binding {
                        target: targetA
                        property: "text"
                        value: page.controls.statusKnown
                               ? serialModel.motorControl.speedText(page.controls.board.a) : ""
                        when: !targetA.activeFocus && !page.targetADraft
                              && !page.targetRequestPending && page.controls.canQuery
                    }
                    ThemedTextField {
                        id: targetB
                        Layout.preferredWidth: 88
                        placeholderText: "B 路"
                        onTextEdited: page.targetBDraft = true
                        onAccepted: {
                            page.submitTargets(targetA.text, targetB.text)
                            focus = false
                        }
                    }
                    Binding {
                        target: targetB
                        property: "text"
                        value: page.controls.statusKnown
                               ? serialModel.motorControl.speedText(page.controls.board.b) : ""
                        when: !targetB.activeFocus && !page.targetBDraft
                              && !page.targetRequestPending && page.controls.canQuery
                    }
                    ThemedButton {
                        text: "应用目标"
                        enabled: page.controls.canTarget
                        softHighlighted: page.targetADraft || page.targetBDraft
                        onClicked: page.submitTargets(targetA.text, targetB.text)
                    }
                    Item { Layout.fillWidth: true }
                    ThemedButton {
                        text: "启动"
                        enabled: page.controls.canStart
                        highlighted: page.controls.canStart
                        onClicked: startDialog.open()
                    }
                    ThemedButton {
                        text: "减速到零"
                        enabled: page.controls.canDecelerate
                        onClicked: serialModel.motorControl.decelerate()
                    }
                    ThemedButton {
                        text: "一键标定"
                        highlighted: true
                        enabled: page.controls.connected
                        onClicked: configDialog.open()
                    }
                    ThemedButton {
                        text: "停止驱动 (Space)"
                        danger: true
                        enabled: page.controls.connected
                        onClicked: serialModel.motorControl.stop()
                    }
                }

                RowLayout {
                    Layout.fillWidth: true
                    Text {
                        text: "快捷设定方向并下发："
                        color: Theme.Theme.secondary
                        font.family: AppFonts.ui
                        font.pointSize: 8
                    }
                    ThemedButton {
                        text: "A 正转"
                        enabled: page.controls.canTarget
                        softHighlighted: Number(targetA.text) > 0
                        onClicked: page.submitDirection(targetA, true)
                    }
                    ThemedButton {
                        text: "A 反转"
                        enabled: page.controls.canTarget
                        softHighlighted: Number(targetA.text) < 0
                        onClicked: page.submitDirection(targetA, false)
                    }
                    ThemedButton {
                        text: "B 正转"
                        enabled: page.controls.canTarget
                        softHighlighted: Number(targetB.text) > 0
                        onClicked: page.submitDirection(targetB, true)
                    }
                    ThemedButton {
                        text: "B 反转"
                        enabled: page.controls.canTarget
                        softHighlighted: Number(targetB.text) < 0
                        onClicked: page.submitDirection(targetB, false)
                    }
                    ThemedButton { text: "A=B"; enabled: page.controls.canTarget; onClicked: page.copyAToB() }
                    ThemedButton { text: "+5"; enabled: page.controls.canTarget; onClicked: page.adjustTargets(5) }
                    ThemedButton { text: "−5"; enabled: page.controls.canTarget; onClicked: page.adjustTargets(-5) }
                    ThemedButton { text: "清零"; enabled: page.controls.canTarget; onClicked: page.clearTargets() }
                    Item { Layout.fillWidth: true }
                    Rectangle {
                        Layout.preferredWidth: 1
                        Layout.preferredHeight: 22
                        Layout.leftMargin: 4
                        Layout.rightMargin: 4
                        color: Theme.Theme.border
                    }
                    Text {
                        text: "双轮 cm/s"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.ui
                        font.pointSize: 8
                    }
                    ThemedButton { text: "20"; enabled: page.controls.canTarget; onClicked: page.setStraightSpeed(20) }
                    ThemedButton { text: "30"; enabled: page.controls.canTarget; onClicked: page.setStraightSpeed(30) }
                    ThemedButton { text: "40"; enabled: page.controls.canTarget; onClicked: page.setStraightSpeed(40) }
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 8
                    Text {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 0
                        text: page.controls.message + (page.controls.latency ? " · " + page.controls.latency : "")
                              + (page.controls.heartbeat ? " · 保活中" : "")
                        color: page.controls.late ? Theme.Theme.warning : Theme.Theme.secondary
                        font.family: AppFonts.ui
                        font.pointSize: 8
                        elide: Text.ElideRight
                    }
                    Text {
                        objectName: "motorScaleSummaryText"
                        Layout.maximumWidth: 520
                        Layout.minimumWidth: 0
                        text: "轮径 " + serialModel.motorControl.wheelDiameterMm + " mm · "
                              + (page.controls.encoder.length >= 2
                                 ? page.controls.encoderCprStatus
                                 : page.summary.scale)
                        color: page.controls.encoderCprMismatch
                               ? Theme.Theme.error
                               : page.controls.encoderCprLevel === "match"
                                 ? Theme.Theme.secondary : Theme.Theme.warning
                        font.family: AppFonts.ui
                        font.pointSize: 7
                        elide: Text.ElideRight
                    }
                }

                Text {
                    id: motorStatus
                    readonly property string faultDetail: {
                        const reported = page.summary.fault
                        const code = page.boardFault
                        if (code <= 0 || reported.startsWith(code + " · "))
                            return reported
                        // STATUS can report a fault before the matching MPID sample arrives.
                        const reasons = [
                            "上位机保活超时，请检查串口与保活",
                            "采样过期，请检查主循环阻塞",
                            "编码器跳变，请检查两相信号",
                            "A 路反馈超时或方向相反，请检查接线、方向和堵转",
                            "B 路反馈超时或方向相反，请检查接线、方向和堵转",
                            "PID 数值异常，请检查参数和反馈"
                        ]
                        return code + " · " + (reasons[code - 1] ?? "未知故障")
                    }
                    Layout.fillWidth: true
                    Layout.minimumWidth: 0
                    text: "故障 " + motorStatus.faultDetail + " · 编码器 " + page.summary.encoder
                    color: motorStatus.faultDetail !== "—" && !motorStatus.faultDetail.startsWith("0 · ")
                           ? Theme.Theme.error : Theme.Theme.secondary
                    font.family: AppFonts.ui
                    font.pointSize: 8
                    wrapMode: Text.WordWrap
                }

                Text {
                    visible: serialModel.connected && page.summary.headingAdjustmentVisible
                    text: page.summary.headingAdjustmentText
                    color: page.summary.headingMode === 3 ? Theme.Theme.error : Theme.Theme.warning
                    font.family: AppFonts.ui
                    font.pointSize: 8
                }
            }
        }

        RowLayout {
            Layout.fillWidth: true
            MetricCard {
                title: "A 路滤波速度"
                value: page.summary.a
                unit: "cm/s"
                footnote: page.summary.dutyA === "—" ? "" : "PWM " + page.summary.dutyA + " ‰"
                accent: Theme.Theme.roll
            }
            MetricCard {
                title: "B 路滤波速度"
                value: page.summary.b
                unit: "cm/s"
                footnote: page.summary.dutyB === "—" ? "" : "PWM " + page.summary.dutyB + " ‰"
                accent: Theme.Theme.pitch
            }
            MetricCard { title: "实际接收频率"; value: page.summary.rate; unit: "Hz"; accent: Theme.Theme.yaw }
            MetricCard {
                title: "A / B PWM"
                value: page.summary.dutyA + " / " + page.summary.dutyB
                unit: "‰"
                footnote: page.summary.targetA === "—" ? "" : "目标 " + page.summary.targetA + " / " + page.summary.targetB
                accent: Theme.Theme.warning
            }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.fillHeight: true
            radius: Theme.Theme.radiusCard
            color: Theme.Theme.surface
            border.width: 1
            border.color: Theme.Theme.border

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 12
                spacing: 6

                RowLayout {
                    Layout.fillWidth: true
                    ThemedComboBox {
                        id: modeBox
                        Layout.preferredWidth: 142
                        Layout.minimumWidth: 142
                        model: ["PID 对照", "双轮对比", "速度", "航向偏差", "目标差值", "PWM"]
                    }
                    ThemedComboBox {
                        id: axisScaleBox
                        visible: page.speedMode
                        Layout.preferredWidth: visible ? 82 : 0
                        Layout.minimumWidth: visible ? 82 : 0
                        model: ["自动", "±20", "±50", "±100", "±200"]
                    }
                    ThemedComboBox {
                        id: channelBox
                        Layout.preferredWidth: 82
                        Layout.minimumWidth: 82
                        model: ["A+B", "A", "B"]
                        currentIndex: 0
                    }
                    CheckBox {
                        id: rawFeedback
                        text: "原始反馈"
                        enabled: modeBox.currentText === "PID 对照" || modeBox.currentText === "速度"
                    }
                    ThemedComboBox {
                        id: timeBox
                        Layout.preferredWidth: 84
                        Layout.minimumWidth: 84
                        model: ["1", "2", "5", "10", "30", "60"]
                        currentIndex: 1
                    }
                    Text {
                        text: "秒"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.ui
                        font.pointSize: 8
                    }
                    ThemedButton {
                        text: serialModel.motor.frozen ? "继续滚动" : "暂停波形"
                        enabled: page.summary.received > 0
                        onClicked: serialModel.motor.toggleFreeze()
                    }
                    Flow {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 190
                        Layout.preferredWidth: 310
                        Layout.alignment: Qt.AlignRight | Qt.AlignVCenter
                        spacing: 9
                        Repeater {
                            model: page.comparisonMode
                                   ? (page.selectedChannel === "ab"
                                      ? page.bothWheelSpeedLegend.concat(
                                            rawFeedback.checked ? page.bothWheelRawLegend : [],
                                            page.bothWheelPwmLegend)
                                      : (rawFeedback.checked
                                         ? [
                                             {label: "目标", tone: Theme.Theme.roll},
                                             {label: "滤波", tone: Theme.Theme.pitch},
                                             {label: "原始", tone: Theme.Theme.yaw},
                                             {label: "PWM A", tone: Theme.Theme.roll, channel: "a"},
                                             {label: "PWM B", tone: Theme.Theme.pitch, channel: "b"}
                                           ]
                                         : [
                                             {label: "目标", tone: Theme.Theme.roll},
                                             {label: "滤波", tone: Theme.Theme.pitch},
                                             {label: "PWM A", tone: Theme.Theme.roll, channel: "a"},
                                             {label: "PWM B", tone: Theme.Theme.pitch, channel: "b"}
                                           ]))
                                   : page.dualWheelMode
                                     ? [
                                         {label: "A 路滤波", tone: Theme.Theme.roll, channel: "a"},
                                         {label: "B 路滤波", tone: Theme.Theme.pitch, channel: "b"},
                                         {label: "目标速度", tone: Theme.Theme.yaw}
                                       ]
                                   : modeBox.currentText === "航向偏差"
                                     ? [
                                         {label: "航向偏差", tone: Theme.Theme.roll},
                                         {label: "差速纠偏", tone: Theme.Theme.pitch}
                                       ]
                                    : modeBox.currentText === "速度"
                                      ? (page.selectedChannel === "ab"
                                         ? page.bothWheelSpeedLegend.concat(
                                               rawFeedback.checked ? page.bothWheelRawLegend : [])
                                         : (rawFeedback.checked
                                            ? [
                                                {label: "目标", tone: Theme.Theme.roll},
                                                {label: "滤波", tone: Theme.Theme.pitch},
                                                {label: "原始", tone: Theme.Theme.yaw}
                                              ]
                                            : [
                                                {label: "目标", tone: Theme.Theme.roll},
                                                {label: "滤波", tone: Theme.Theme.pitch}
                                              ]))
                                     : [
                                         {label: modeBox.currentText === "PWM" ? "A 路 PWM" : "A 路目标差值", tone: Theme.Theme.roll, channel: "a"},
                                         {label: modeBox.currentText === "PWM" ? "B 路 PWM" : "B 路目标差值", tone: Theme.Theme.pitch, channel: "b"}
                                       ]
                            delegate: Row {
                                id: legendItem
                                required property var modelData
                                spacing: 4
                                Rectangle {
                                    width: 8
                                    height: 8
                                    radius: 4
                                    anchors.verticalCenter: parent.verticalCenter
                                    color: legendItem.modelData.tone
                                }
                                Text {
                                    text: legendItem.modelData.label
                                    color: legendItem.modelData.channel && page.selectedChannel !== "ab"
                                           ? (legendItem.modelData.channel === page.selectedChannel
                                              ? Theme.Theme.text : Theme.Theme.muted)
                                           : Theme.Theme.secondary
                                    font.family: AppFonts.ui
                                    font.pointSize: 7
                                    font.weight: page.selectedChannel !== "ab"
                                                  && legendItem.modelData.channel === page.selectedChannel
                                                 ? Font.DemiBold : Font.Normal
                                }
                            }
                        }
                    }
                }

                Text {
                    Layout.fillWidth: true
                    text: page.controls.pidSummary
                    color: Theme.Theme.secondary
                    font.family: AppFonts.mono
                    font.pointSize: 8
                    elide: Text.ElideRight
                }

                TelemetryChart {
                    id: chart
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    Layout.minimumHeight: page.comparisonMode ? 128 : 240
                    Layout.preferredHeight: 310
                    externalPlot: true
                    externalCursorEnabled: true
                    externalCursorRatio: page.cursorRatio
                    onCursorMoved: ratio => page.inspectAt(ratio)
                    axisLabel: modeBox.currentText === "航向偏差" ? "时间 / s  ·  航向偏差 / °、纠偏 / cm/s"
                              : modeBox.currentText === "PWM" ? "时间 / s  ·  PWM / ‰"
                              : modeBox.currentText === "目标差值" ? "时间 / s  ·  最终目标减反馈 / cm/s"
                                                           : "时间 / s  ·  轮缘速度 / cm/s"
                    plotSource: serialModel.motor
                    plotData: serialModel.motor.plotAxes
                    onZoomRequested: zoomIn => page.changeTimeWindow(zoomIn)
                }

                TelemetryChart {
                    visible: page.comparisonMode
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    Layout.minimumHeight: 96
                    Layout.preferredHeight: 120
                    externalPlot: true
                    externalCursorEnabled: true
                    externalCursorRatio: page.cursorRatio
                    onCursorMoved: ratio => page.inspectAt(ratio)
                    axisLabel: page.selectedChannel === "ab"
                               ? "时间 / s  ·  PWM / ‰  ·  A / B 同屏"
                               : "时间 / s  ·  PWM / ‰  ·  当前选择 " + page.selectedChannel.toUpperCase()
                    plotSource: serialModel.motor
                    plotData: serialModel.motor.pwmPlotAxes
                    pwmPlot: true
                    onZoomRequested: zoomIn => page.changeTimeWindow(zoomIn)
                }

                Rectangle {
                    Layout.fillWidth: true
                    implicitHeight: readoutColumn.implicitHeight + 12
                    radius: Theme.Theme.radiusSmall
                    color: Theme.Theme.raised
                    border.width: 1
                    border.color: Theme.Theme.border
                    ColumnLayout {
                        id: readoutColumn
                        anchors.fill: parent
                        anchors.leftMargin: 10
                        anchors.rightMargin: 10
                        anchors.topMargin: 6
                        anchors.bottomMargin: 6
                        spacing: 4
                        Text {
                            Layout.fillWidth: true
                            text: page.cursorText || (serialModel.motor.frozen ? "波形已暂停，串口仍在接收"
                                                                              : "移动光标查看同一时刻的目标、反馈与 PWM")
                            color: Theme.Theme.secondary
                            font.family: AppFonts.mono
                            font.pointSize: 8
                            elide: Text.ElideRight
                        }
                        Text {
                            Layout.fillWidth: true
                            visible: page.summary.closedLoopReadyA || page.summary.closedLoopReadyB
                            text: "最近闭环阶跃评估 · A " + page.summary.closedLoopTextA
                                  + " · B " + page.summary.closedLoopTextB
                            color: Theme.Theme.accent
                            font.family: AppFonts.mono
                            font.pointSize: 8
                            wrapMode: Text.WordWrap
                        }
                    }
                }
                Text {
                    Layout.fillWidth: true
                    text: "板端暂未上报斜坡参考，目标差值包含斜坡影响。"
                    color: Theme.Theme.muted
                    font.family: AppFonts.ui
                    font.pointSize: 8
                }

                Text {
                    Layout.fillWidth: true
                    text: page.summary.received === 0 ? "等待 MPID v1 遥测" :
                          "接收 " + page.summary.received + " 帧   缺号 " + page.summary.lost
                          + "   非法 " + page.summary.invalid + "   板端累计丢弃 " + page.summary.boardDropped
                          + "   采样间隔 " + page.summary.dt + " µs"
                    color: Theme.Theme.secondary
                    font.family: AppFonts.mono
                    font.pointSize: 8
                    wrapMode: Text.WordWrap
                }
            }
        }
    }

    Timer {
        interval: 16
        repeat: true
        running: page.visible
        triggeredOnStart: true
        onTriggered: serialModel.motor.refreshPlot(
            chart.width - chart.plotLeft - chart.plotRight, Number(timeBox.currentText),
            page.selectedChannel, modeBox.currentText, rawFeedback.checked, axisScaleBox.currentText)
    }

    Connections {
        target: serialModel.motorControl
        function onChanged() {
            if (page.controls.connectionRevision !== page.observedConnectionRevision) {
                page.observedConnectionRevision = page.controls.connectionRevision
                page.targetADraft = false
                page.targetBDraft = false
                page.targetRequestPending = false
            }
            if (page.controls.targetRevision !== page.observedTargetRevision) {
                page.observedTargetRevision = page.controls.targetRevision
                page.targetADraft = false
                page.targetBDraft = false
                page.targetRequestPending = false
            } else if (page.targetRequestPending && page.controls.canQuery
                       && !page.controls.targetPending) {
                page.targetRequestPending = false
            }
        }
    }

    Connections {
        target: serialModel.motor
        function onExportMessage(message) { serialModel.notifyUser(message) }
        function onPlotDataChanged() {
            if (page.cursorRatio >= 0)
                page.inspectAt(page.cursorRatio)
        }
    }

    Rectangle {
        id: tuningDrawer
        objectName: "tuningDrawer"
        z: 5
        visible: page.tuningDrawerOpen
        anchors.right: page.right
        anchors.top: page.top
        anchors.bottom: page.bottom
        anchors.rightMargin: Theme.Theme.pagePadding
        anchors.topMargin: Theme.Theme.pagePadding
        anchors.bottomMargin: Theme.Theme.pagePadding
        width: 312
        radius: Theme.Theme.radiusCard
        color: Theme.Theme.surface
        border.width: 1
        border.color: Theme.Theme.border

        ColumnLayout {
            anchors.fill: parent
            anchors.margins: 10
            spacing: 8
            RowLayout {
                Layout.fillWidth: true
                Label {
                    Layout.fillWidth: true
                    text: "同屏快捷调参"
                    font.family: AppFonts.ui
                    font.pointSize: 11
                    font.bold: true
                }
                ThemedButton {
                    text: "收起"
                    onClicked: page.tuningDrawerOpen = false
                }
            }
            ScrollView {
                id: tuningScroll
                Layout.fillWidth: true
                Layout.fillHeight: true
                clip: true
                contentWidth: availableWidth
                contentHeight: tuningContent.implicitHeight
                ColumnLayout {
                    id: tuningContent
                    width: tuningScroll.availableWidth
                    spacing: 8
                    Label {
                        Layout.fillWidth: true
                        text: page.controls.pidSummary
                        font.family: AppFonts.ui
                        font.pointSize: 8
                        wrapMode: Text.WordWrap
                    }
                    Label { text: "双轮目标 cm/s"; font.family: AppFonts.ui; font.pointSize: 8 }
                    RowLayout {
                        Layout.fillWidth: true
                        ThemedButton { text: "20"; enabled: page.controls.canTarget; onClicked: page.setStraightSpeed(20) }
                        ThemedButton { text: "30"; enabled: page.controls.canTarget; onClicked: page.setStraightSpeed(30) }
                        ThemedButton { text: "40"; enabled: page.controls.canTarget; onClicked: page.setStraightSpeed(40) }
                    }
                    Label {
                        objectName: "tuningDrawerFfText"
                        Layout.fillWidth: true
                        text: page.controls.ffText
                        font.family: AppFonts.ui
                        font.pointSize: 8
                        wrapMode: Text.WordWrap
                    }
                    RowLayout {
                        Layout.fillWidth: true
                        ThemedButton {
                            text: "读取 Kv"
                            enabled: page.controls.canQuery
                            onClicked: serialModel.motorControl.sendMotorQuery("GETFF")
                        }
                        ThemedButton {
                            text: "Kv 2.80"
                            enabled: page.controls.canSetFf
                            onClicked: serialModel.motorControl.setFeedforward(2800, 2800)
                        }
                    }
                    Label { text: "阶跃辨识参数（‰）"; font.family: AppFonts.ui; font.pointSize: 8 }
                    RowLayout {
                        Layout.fillWidth: true
                        ThemedTextField {
                            id: baseDelta
                            objectName: "drawerBaseDeltaInput"
                            Layout.preferredWidth: 72
                            text: "40"
                            validator: IntValidator { bottom: 10; top: 65535 }
                        }
                        ThemedTextField {
                            id: stepDelta
                            objectName: "drawerStepDeltaInput"
                            Layout.preferredWidth: 72
                            text: "160"
                            validator: IntValidator { bottom: 40; top: 65535 }
                        }
                        ThemedButton {
                            text: "自动整定"
                            enabled: page.controls.canTune
                            onClicked: serialModel.motorControl.startStepId(
                                Number(baseDelta.text), Number(stepDelta.text))
                        }
                    }
                    Label {
                        objectName: "tuningDrawerHistoryLabel"
                        Layout.fillWidth: true
                        text: "最近闭环评估："
                              + (page.summary.closedLoopHistory.length
                                 ? page.summary.closedLoopHistory[page.summary.closedLoopHistory.length - 1].diagnosis
                                 : "暂无")
                        font.family: AppFonts.ui
                        font.pointSize: 8
                        wrapMode: Text.WordWrap
                    }
                    RowLayout {
                        Layout.fillWidth: true
                        ThemedButton { text: "读取板端"; enabled: page.controls.canQuery; onClicked: serialModel.motorControl.query() }
                        ThemedButton { text: "保存 Flash"; enabled: page.controls.canSave; onClicked: serialModel.motorControl.saveBoard() }
                        ThemedButton { text: "详细配置"; onClicked: configDialog.open() }
                    }
                }
            }
        }
    }

    Dialog {
        id: startDialog
        title: "确认启动电机"
        width: 400
        anchors.centerIn: Overlay.overlay
        modal: true
        standardButtons: Dialog.Ok | Dialog.Cancel
        onAccepted: serialModel.motorControl.start()
        contentItem: Label {
            text: "请确认车轮已架空并可安全转动。板端从零起步，A / B 最终目标为 "
                  + (page.controls.statusKnown ? serialModel.motorControl.speedText(page.controls.board.a)
                     + " / " + serialModel.motorControl.speedText(page.controls.board.b) : "—") + " cm/s。"
            wrapMode: Text.WordWrap
            font.family: AppFonts.ui
            font.pointSize: 9
        }
    }

    MotorConfigDialog {
        id: configDialog
        controls: page.controls
    }

    Dialog {
        id: speedDialog
        objectName: "motorSpeedDialog"
        title: "板端轮速快照"
        width: 430
        anchors.centerIn: Overlay.overlay
        modal: true
        standardButtons: Dialog.Close
        onOpened: serialModel.motorControl.readSpeed()

        contentItem: ColumnLayout {
            spacing: 10
            Label { text: page.controls.speedStatus; font.family: AppFonts.ui; font.pointSize: 9 }
            GridLayout {
                visible: page.controls.speedSnapshot.wheelMm !== undefined
                columns: 3
                columnSpacing: 22
                Label { text: "速度（cm/s）"; font.family: AppFonts.ui; font.pointSize: 9 }
                Label { text: "A 路"; font.family: AppFonts.ui; font.pointSize: 9 }
                Label { text: "B 路"; font.family: AppFonts.ui; font.pointSize: 9 }
                Label { text: "采样时的最终目标"; font.family: AppFonts.ui; font.pointSize: 9 }
                Label { text: page.controls.speedSnapshot.targetA ?? "—"; font.family: AppFonts.mono; font.pointSize: 9 }
                Label { text: page.controls.speedSnapshot.targetB ?? "—"; font.family: AppFonts.mono; font.pointSize: 9 }
                Label { text: "原始反馈"; font.family: AppFonts.ui; font.pointSize: 9 }
                Label { text: page.controls.speedSnapshot.rawA ?? "—"; font.family: AppFonts.mono; font.pointSize: 9 }
                Label { text: page.controls.speedSnapshot.rawB ?? "—"; font.family: AppFonts.mono; font.pointSize: 9 }
                Label { text: "滤波反馈"; font.family: AppFonts.ui; font.pointSize: 9 }
                Label { text: page.controls.speedSnapshot.filteredA ?? "—"; font.family: AppFonts.mono; font.pointSize: 9 }
                Label { text: page.controls.speedSnapshot.filteredB ?? "—"; font.family: AppFonts.mono; font.pointSize: 9 }
            }
            Label {
                Layout.fillWidth: true
                visible: page.controls.speedSnapshot.wheelMm !== undefined
                wrapMode: Text.WordWrap
                text: "轮径 " + page.controls.speedSnapshot.wheelMm + " mm · 设备时间 "
                      + page.controls.speedSnapshot.sampleUs + " µs · 间隔 "
                      + page.controls.speedSnapshot.intervalUs + " µs"
                font.family: AppFonts.ui
                font.pointSize: 9
            }
            ThemedButton {
                text: "重新读取"
                enabled: page.controls.canReadSpeed
                onClicked: serialModel.motorControl.readSpeed()
            }
        }
    }

    FileDialog {
        id: csvDialog
        title: "导出保留的电机采样"
        fileMode: FileDialog.SaveFile
        defaultSuffix: "csv"
        nameFilters: ["CSV (*.csv)"]
        onAccepted: serialModel.motor.exportCsv(selectedFile)
    }
}
