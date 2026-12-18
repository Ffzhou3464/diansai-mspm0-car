pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import "../theme" as Theme
import "../components"

Item {
    id: page
    objectName: "motionPage"
    signal navigateToPage(int index)

    readonly property var summary: serialModel.motor.summary
    readonly property var controls: serialModel.motorControl.view
    readonly property var grayscale: serialModel.grayscale.snapshot
    // 页面绑定只消费模型快照；本地轨迹点用于里程计坐标的轻量可视化。
    property var trajectoryPoints: []
    property real lastTrajectoryX: NaN
    property real lastTrajectoryY: NaN
    property bool trajectoryAwaitReset: false
    readonly property string distanceValue: summary.odomDistMm == null
                                             ? "—" : (summary.odomDistMm / 10).toFixed(1)
    readonly property string xValue: summary.odomXMm == null
                                     ? "—" : (summary.odomXMm / 10).toFixed(1)
    readonly property string yValue: summary.odomYMm == null
                                     ? "—" : (summary.odomYMm / 10).toFixed(1)
    readonly property string yawValue: !summary.odomValid || summary.odomYawDeg == null
                                       ? "—" : Number(summary.odomYawDeg).toFixed(2)
    readonly property bool controlMessageIsError: controls.message.indexOf("超出范围") >= 0
                                                   || controls.message.indexOf("失败") >= 0
                                                   || controls.message.indexOf("不合规") >= 0
                                                   || controls.message.indexOf("错误") >= 0
                                                   || controls.message.indexOf("拒绝") >= 0
                                                   || controls.message.indexOf("超时") >= 0
                                                   || controls.message.indexOf("不支持") >= 0

    function clearTrajectory(waitForReset) {
        page.trajectoryPoints = []
        page.lastTrajectoryX = NaN
        page.lastTrajectoryY = NaN
        page.trajectoryAwaitReset = Boolean(waitForReset)
        if (page.visible)
            trajectoryCanvas.requestPaint()
    }

    function recordTrajectory() {
        if (page.summary.odomXMm == null || page.summary.odomYMm == null)
            return
        const x = Number(page.summary.odomXMm)
        const y = Number(page.summary.odomYMm)
        if (!isFinite(x) || !isFinite(y))
            return
        if (page.trajectoryAwaitReset) {
            if (Math.abs(x) > 3 || Math.abs(y) > 3)
                return
            page.trajectoryAwaitReset = false
        }
        if (isFinite(page.lastTrajectoryX)
                && Math.hypot(x - page.lastTrajectoryX, y - page.lastTrajectoryY) < 2)
            return
        const points = page.trajectoryPoints.slice()
        points.push({ x: x, y: y, yaw: Number(page.summary.odomYawDeg) || 0 })
        if (points.length > 600)
            points.splice(0, points.length - 600)
        page.trajectoryPoints = points
        page.lastTrajectoryX = x
        page.lastTrajectoryY = y
        if (page.visible)
            trajectoryCanvas.requestPaint()
    }

    Connections {
        target: serialModel.motor
        function onChanged() { page.recordTrajectory() }
    }

    onVisibleChanged: if (visible) {
        page.recordTrajectory()
        trajectoryCanvas.requestPaint()
    }

    function startMove(distanceCm, speedCms) {
        const distanceMm = Number(distanceCm) * 10
        const speed = Number(speedCms)
        if (!isFinite(distanceMm) || Math.abs(distanceMm - Math.round(distanceMm)) > 0.001
                || !isFinite(speed) || Math.floor(speed) !== speed)
            return
        serialModel.motorControl.startMoveDistance(Math.round(distanceMm), speed)
    }

    function submitMove() {
        page.startMove(moveDistanceInput.text, moveSpeedInput.text)
        moveDistanceInput.focus = false
        moveSpeedInput.focus = false
    }

    function startTurn(degrees, rpm) {
        serialModel.motorControl.startTurnAngle(Number(degrees), Number(rpm))
    }

    function submitTurn() {
        page.startTurn(turnAngleInput.text, turnRpmInput.text)
        turnAngleInput.focus = false
        turnRpmInput.focus = false
    }

    function calibrateEncoderByDistance() {
        serialModel.motorControl.calibrateEncoderByDistance(
                    Number(page.summary.odomDistMm), Number(actualDistanceInput.text))
        actualDistanceInput.focus = false
    }

    function startTrack(speedCms, kp, kd, lostMs, stopJunctions) {
        if (resetBeforeTrackCheck.checked) {
            if (serialModel.imu.ready) {
                serialModel.calibration.resetAttitude()
            }
            serialModel.motor.clearOdometryTrail()
        }
        serialModel.motorControl.startLineTrack(Number(speedCms), Number(kp), Number(kd),
                                                trackActiveHigh.checked, trackInvertSteer.checked,
                                                Number(lostMs), Number(stopJunctions),
                                                trackAdaptive.checked, resetBeforeTrackCheck.checked)
    }

    function submitTrack() {
        page.startTrack(trackSpeedInput.text, trackKpInput.text, trackKdInput.text,
                        trackLostInput.text, trackJunctionInput.text)
        trackSpeedInput.focus = false
        trackKpInput.focus = false
        trackKdInput.focus = false
        trackLostInput.focus = false
        trackJunctionInput.focus = false
    }

    function sequenceTrackStep() {
        return {
            type: "TRACK",
            speedCms: Number(trackSpeedInput.text),
            kp: Number(trackKpInput.text),
            kd: Number(trackKdInput.text),
            activeHigh: trackActiveHigh.checked,
            invertSteer: trackInvertSteer.checked,
            adaptive: trackAdaptive.checked,
            lostMs: Number(trackLostInput.text),
            stopJunctions: 1
        }
    }

    function startSequence(turnDegrees, waitMs) {
        const steps = [page.sequenceTrackStep()]
        if (waitMs > 0)
            steps.push({ type: "WAIT", durationMs: waitMs })
        else
            steps.push({ type: "MOVE", distanceMm: 100, speedCms: 20 })
        steps.push({ type: "TURN", deltaDeg: turnDegrees, maxRpm: 35 })
        steps.push(page.sequenceTrackStep())
        serialModel.motorControl.runSequence(steps)
    }

    Shortcut {
        objectName: "motionEmergencyStopShortcut"
        sequence: "Space"
        context: Qt.WindowShortcut
        enabled: page.visible && serialModel.connected
                 && !moveDistanceInput.activeFocus && !moveSpeedInput.activeFocus
                 && !turnAngleInput.activeFocus && !turnRpmInput.activeFocus
                 && !trackSpeedInput.activeFocus && !trackKpInput.activeFocus
                 && !trackKdInput.activeFocus && !trackLostInput.activeFocus
                 && !trackJunctionInput.activeFocus && !actualDistanceInput.activeFocus
        onActivated: serialModel.motorControl.stop()
    }

    ScrollView {
        id: scroll
        anchors.fill: parent
        clip: true
        contentWidth: availableWidth

        ColumnLayout {
            width: scroll.availableWidth
            spacing: 12

            RowLayout {
                Layout.fillWidth: true
                Text {
                    text: "综合测试"
                    color: Theme.Theme.text
                    font.family: AppFonts.ui
                    font.pointSize: 20
                    font.weight: Font.DemiBold
                }
                StatusBadge {
                    label: serialModel.demoMode ? "离线模拟" : page.summary.motionStateText
                    tone: serialModel.demoMode ? Theme.Theme.accent
                          : page.summary.motionActive ? Theme.Theme.warning
                          : page.summary.motionState === 3 ? Theme.Theme.error
                          : page.summary.motionState === 2 ? Theme.Theme.success
                          : Theme.Theme.secondary
                    active: page.summary.motionActive || serialModel.demoMode
                }
                Item { Layout.fillWidth: true }
                ThemedButton {
                    objectName: "imuReadinessBadge"
                    text: serialModel.calibration.status.state === "参数已保存" ? "IMU 已校准" : "IMU 未校准"
                    softHighlighted: serialModel.calibration.status.state === "参数已保存"
                    onClicked: if (serialModel.calibration.status.state !== "参数已保存") page.navigateToPage(1)
                }
                ThemedButton {
                    objectName: "turnReadinessBadge"
                    text: page.summary.turnProbeState === 2 ? "转向已校准" : "转向未校准"
                    softHighlighted: page.summary.turnProbeState === 2
                    onClicked: if (page.summary.turnProbeState !== 2) page.navigateToPage(2)
                }
                ThemedButton {
                    objectName: "flashReadinessBadge"
                    text: page.controls.flashSyncStatus === "已存 Flash" ? "Flash 已同步" : "Flash 未同步"
                    softHighlighted: page.controls.flashSyncStatus === "已存 Flash"
                    onClicked: if (page.controls.flashSyncStatus !== "已存 Flash") page.navigateToPage(2)
                }
                ThemedButton {
                    objectName: "grayscaleReadinessBadge"
                    text: page.grayscale.status === "live" ? "灰度在线" : "灰度离线"
                    softHighlighted: page.grayscale.status === "live"
                    onClicked: if (page.grayscale.status !== "live") page.navigateToPage(3)
                }
                Text {
                    text: "里程计 " + (page.summary.odomValid ? "航向有效" : "位置暂不更新")
                    color: page.summary.odomValid ? Theme.Theme.success : Theme.Theme.warning
                    font.family: AppFonts.ui
                    font.pointSize: 9
                }
            }

            Rectangle {
                objectName: "motionControlMessageBanner"
                Layout.fillWidth: true
                Layout.preferredHeight: visible ? messageText.implicitHeight + 16 : 0
                visible: page.controls.message !== ""
                radius: 8
                color: page.controlMessageIsError ? Theme.Theme.errorSoft : Theme.Theme.accentSoft
                border.color: page.controlMessageIsError ? Theme.Theme.error : Theme.Theme.border
                Text {
                    id: messageText
                    anchors.fill: parent
                    anchors.margins: 8
                    verticalAlignment: Text.AlignVCenter
                    text: page.controls.message
                    color: page.controlMessageIsError ? Theme.Theme.error : Theme.Theme.text
                    font.family: AppFonts.ui
                    font.pointSize: 9
                    wrapMode: Text.Wrap
                }
            }

            RowLayout {
                Layout.fillWidth: true
                spacing: 8
                MetricCard {
                    title: "累计里程"
                    value: page.distanceValue
                    unit: "cm"
                    accent: Theme.Theme.accent
                    footnote: "轮 A " + (page.summary.odomDistAMm == null ? "—"
                                           : (page.summary.odomDistAMm / 10).toFixed(1))
                             + " · 轮 B " + (page.summary.odomDistBMm == null ? "—"
                                            : (page.summary.odomDistBMm / 10).toFixed(1)) + " cm"
                }
                MetricCard {
                    title: "平面坐标 (X, Y)"
                    value: page.xValue + " / " + page.yValue
                    unit: "cm"
                    accent: Theme.Theme.success
                    footnote: page.summary.odomValid ? "IMU 中点航向积分" : "IMU 无效时只累计轮距"
                }
                MetricCard {
                    title: "IMU 航向 Yaw"
                    value: page.yawValue
                    unit: "°"
                    accent: Theme.Theme.warning
                    footnote: page.summary.odomValid ? "来自 MODOM 航向样本" : "等待有效姿态"
                }
                MetricCard {
                    title: "当前任务状态"
                    value: page.summary.motionStateText
                    unit: ""
                    accent: page.summary.motionActive ? Theme.Theme.warning
                            : page.summary.motionState === 3 ? Theme.Theme.error
                            : Theme.Theme.accent
                    footnote: page.summary.motionReasonText
                }
            }

            RowLayout {
                Layout.fillWidth: true
                Layout.preferredHeight: 148
                spacing: 10
                Rectangle {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    radius: Theme.Theme.radiusCard
                    color: Theme.Theme.surface
                    border.color: Theme.Theme.border
                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 12
                        spacing: 5
                        Text {
                            text: "实时轮速与 PWM"
                            color: Theme.Theme.secondary
                            font.family: AppFonts.ui
                            font.pointSize: 9
                        }
                        Text {
                            Layout.fillWidth: true
                            text: "A 目标/实测 " + page.summary.targetRpmA + " / " + page.summary.filteredRpmA
                                  + " RPM (" + page.summary.dutyA + "‰)  ·  B 目标/实测 "
                                  + page.summary.targetRpmB + " / " + page.summary.filteredRpmB
                                  + " RPM (" + page.summary.dutyB + "‰)"
                            color: Theme.Theme.text
                            font.family: AppFonts.mono
                            font.pointSize: 10
                            elide: Text.ElideRight
                        }
                        Item { Layout.fillHeight: true }
                    }
                }
                Rectangle {
                    Layout.preferredWidth: 300
                    Layout.fillHeight: true
                    radius: Theme.Theme.radiusCard
                    color: Theme.Theme.surface
                    border.color: Theme.Theme.border
                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 9
                        spacing: 4
                        RowLayout {
                            Layout.fillWidth: true
                            Text {
                                text: "实时轨迹 · " + page.trajectoryPoints.length + " / 600 点"
                                color: Theme.Theme.secondary
                                font.family: AppFonts.ui
                                font.pointSize: 8
                            }
                            Item { Layout.fillWidth: true }
                            ThemedButton {
                                objectName: "clearTrajectoryButton"
                                text: "清除"
                                onClicked: page.clearTrajectory()
                            }
                        }
                        Canvas {
                            id: trajectoryCanvas
                            Layout.fillWidth: true
                            Layout.fillHeight: true
                            antialiasing: true
                            onPaint: {
                                const ctx = getContext("2d")
                                ctx.clearRect(0, 0, width, height)
                                const pts = page.trajectoryPoints
                                if (pts.length === 0) return
                                let minX = pts[0].x, maxX = minX, minY = pts[0].y, maxY = minY
                                for (let i = 1; i < pts.length; ++i) {
                                    minX = Math.min(minX, pts[i].x); maxX = Math.max(maxX, pts[i].x)
                                    minY = Math.min(minY, pts[i].y); maxY = Math.max(maxY, pts[i].y)
                                }
                                const span = Math.max(maxX - minX, maxY - minY, 100)
                                const scale = Math.min((width - 24) / span, (height - 24) / span)
                                const centerX = (minX + maxX) / 2, centerY = (minY + maxY) / 2
                                function px(point) { return width / 2 + (point.x - centerX) * scale }
                                function py(point) { return height / 2 - (point.y - centerY) * scale }
                                ctx.strokeStyle = "#DCE4EE"; ctx.lineWidth = 1
                                ctx.beginPath(); ctx.moveTo(width / 2, 0); ctx.lineTo(width / 2, height); ctx.stroke()
                                ctx.beginPath(); ctx.moveTo(0, height / 2); ctx.lineTo(width, height / 2); ctx.stroke()
                                ctx.strokeStyle = "#2563EB"; ctx.lineWidth = 2
                                ctx.beginPath(); ctx.moveTo(px(pts[0]), py(pts[0]))
                                for (let i = 1; i < pts.length; ++i) ctx.lineTo(px(pts[i]), py(pts[i]))
                                ctx.stroke()
                                ctx.fillStyle = "#16A34A"; ctx.beginPath(); ctx.arc(px(pts[0]), py(pts[0]), 3, 0, Math.PI * 2); ctx.fill()
                                const last = pts[pts.length - 1], x = px(last), y = py(last)
                                const angle = (last.yaw - 90) * Math.PI / 180
                                ctx.fillStyle = "#D73651"; ctx.beginPath()
                                ctx.moveTo(x + Math.cos(angle) * 8, y + Math.sin(angle) * 8)
                                ctx.lineTo(x + Math.cos(angle + 2.5) * 6, y + Math.sin(angle + 2.5) * 6)
                                ctx.lineTo(x + Math.cos(angle - 2.5) * 6, y + Math.sin(angle - 2.5) * 6)
                                ctx.closePath(); ctx.fill()
                            }
                            onWidthChanged: requestPaint()
                            onHeightChanged: requestPaint()
                        }
                    }
                }
            }

            RowLayout {
                Layout.fillWidth: true
                spacing: 8
                ThemedButton {
                    objectName: "motionEmergencyStopButton"
                    text: "急停 (Space)"
                    danger: true
                    enabled: serialModel.connected
                    onClicked: serialModel.motorControl.stop()
                }
                ThemedButton {
                    objectName: "odometryResetButton"
                    text: "里程计清零"
                    enabled: page.controls.canRunMotion
                    onClicked: {
                        page.clearTrajectory(true)
                        serialModel.motorControl.resetOdometry()
                    }
                }
                ThemedButton {
                    objectName: "attitudeResetButton"
                    text: "IMU 姿态归零"
                    enabled: serialModel.connected
                    onClicked: serialModel.calibration.resetAttitude()
                }
                Rectangle { Layout.preferredWidth: 1; Layout.preferredHeight: 24; color: Theme.Theme.border }
                Text {
                    text: "实测距离"
                    color: Theme.Theme.secondary
                    font.family: AppFonts.ui
                    font.pointSize: 9
                }
                ThemedTextField {
                    id: actualDistanceInput
                    objectName: "actualDistanceInput"
                    Layout.preferredWidth: 78
                    text: String(serialModel.uiSettings.actualDistance || "100")
                    placeholderText: "5～1000"
                    validator: DoubleValidator { bottom: 5; top: 1000; decimals: 1 }
                    onTextEdited: serialModel.saveUiSetting("actualDistance", text)
                    onAccepted: page.calibrateEncoderByDistance()
                }
                Text { text: "cm"; color: Theme.Theme.secondary; font.family: AppFonts.ui; font.pointSize: 9 }
                ThemedButton {
                    objectName: "calibrateEncoderByDistanceButton"
                    text: "校准脉冲并保存"
                    enabled: page.controls.canEdit && page.summary.odomDistMm != null
                             && Math.abs(Number(page.summary.odomDistMm)) >= 50
                    onClicked: page.calibrateEncoderByDistance()
                    ToolTip.visible: hovered && !enabled
                    ToolTip.text: !page.controls.canEdit
                                  ? "需要电机待机且已读取编码器参数"
                                  : "请先滚动至少 5 cm，再输入实测距离；校准值会写入 Flash"
                }
            }

            Rectangle {
                Layout.fillWidth: true
                Layout.preferredHeight: 56
                radius: Theme.Theme.radiusCard
                color: Theme.Theme.surface
                border.color: Theme.Theme.border
                RowLayout {
                    anchors.fill: parent
                    anchors.leftMargin: 14
                    anchors.rightMargin: 14
                    spacing: 10
                    Text {
                        text: "8 路灰度"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.ui
                        font.pointSize: 9
                    }
                    Repeater {
                        model: 8
                        delegate: Rectangle {
                            required property int index
                            readonly property int level: page.grayscale.channels[index]
                            Layout.fillWidth: true
                            Layout.preferredHeight: 12
                            radius: 6
                            color: level < 0 ? Theme.Theme.raised
                                  : level === (serialModel.grayscale.activeHigh ? 1 : 0)
                                    ? Theme.Theme.accent : "#CBD5E1"
                            border.width: 1
                            border.color: Theme.Theme.border
                        }
                    }
                    StatusBadge {
                        label: page.grayscale.trackState
                        tone: page.grayscale.trackState === "丢线" ? Theme.Theme.error
                              : page.grayscale.trackState === "偏左" || page.grayscale.trackState === "偏右"
                                ? Theme.Theme.warning : Theme.Theme.secondary
                        active: page.grayscale.status === "live"
                    }
                }
            }

            RowLayout {
                Layout.fillWidth: true
                spacing: 12

                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredWidth: 1
                    Layout.alignment: Qt.AlignTop
                    implicitHeight: moveColumn.implicitHeight + 28
                    radius: Theme.Theme.radiusCard
                    color: Theme.Theme.surface
                    border.color: Theme.Theme.border
                    ColumnLayout {
                        id: moveColumn
                        anchors.fill: parent
                        anchors.margins: 14
                        spacing: 9
                        Text {
                            text: "IMU 航向矫正直线 · MOVE"
                            color: Theme.Theme.text
                            font.family: AppFonts.ui
                            font.pointSize: 12
                            font.weight: Font.DemiBold
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            Text {
                                text: "距离"
                                color: Theme.Theme.secondary
                                font.family: AppFonts.ui
                                font.pointSize: 9
                            }
                            ThemedTextField {
                                id: moveDistanceInput
                                objectName: "moveDistanceInput"
                                Layout.fillWidth: true
                                text: String(serialModel.uiSettings.moveDistance || "20")
                                placeholderText: "-500～500 cm"
                                validator: DoubleValidator { bottom: -500; top: 500; decimals: 1 }
                                onTextEdited: serialModel.saveUiSetting("moveDistance", text)
                                onAccepted: page.submitMove()
                            }
                            Text {
                                text: "cm"
                                color: Theme.Theme.secondary
                                font.family: AppFonts.ui
                                font.pointSize: 9
                            }
                            Text {
                                text: "速度"
                                color: Theme.Theme.secondary
                                font.family: AppFonts.ui
                                font.pointSize: 9
                            }
                            ThemedTextField {
                                id: moveSpeedInput
                                objectName: "moveSpeedInput"
                                Layout.preferredWidth: 82
                                text: String(serialModel.uiSettings.moveSpeed || "5")
                                placeholderText: "5～120"
                                validator: IntValidator { bottom: 5; top: 120 }
                                onTextEdited: serialModel.saveUiSetting("moveSpeed", text)
                                onAccepted: page.submitMove()
                            }
                            Text {
                                text: "cm/s"
                                color: Theme.Theme.secondary
                                font.family: AppFonts.ui
                                font.pointSize: 9
                            }
                            ThemedButton {
                                objectName: "startMoveButton"
                                text: "开始定距直行"
                                highlighted: true
                                enabled: page.controls.canRunMotion
                                onClicked: page.submitMove()
                            }
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            ThemedButton { text: "+50 cm"; enabled: page.controls.canRunMotion
                                onClicked: page.startMove(50, 20) }
                            ThemedButton { text: "+100 cm"; enabled: page.controls.canRunMotion
                                onClicked: page.startMove(100, 20) }
                            ThemedButton { text: "-30 cm"; enabled: page.controls.canRunMotion
                                onClicked: page.startMove(-30, 20) }
                            Item { Layout.fillWidth: true }
                        }
                        Rectangle { Layout.fillWidth: true; Layout.preferredHeight: 1; color: Theme.Theme.border }
                        Text {
                            Layout.fillWidth: true
                            text: serialModel.motor.summary.headingState + " · "
                                  + (serialModel.motor.summary.headingAdjustmentText || "航向纠偏待命")
                            color: Theme.Theme.secondary
                            font.family: AppFonts.ui
                            font.pointSize: 9
                            elide: Text.ElideRight
                        }
                        Text {
                            Layout.fillWidth: true
                            text: page.summary.motionMode === 1
                                  ? "进度 " + page.summary.motionProgressText + " · 剩余 "
                                    + page.summary.motionErrorText
                                  : "进度 — · 剩余 —"
                            color: Theme.Theme.accent
                            font.family: AppFonts.mono
                            font.pointSize: 9
                        }
                    }
                }

                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredWidth: 1
                    Layout.alignment: Qt.AlignTop
                    implicitHeight: turnColumn.implicitHeight + 28
                    radius: Theme.Theme.radiusCard
                    color: Theme.Theme.surface
                    border.color: Theme.Theme.border
                    ColumnLayout {
                        id: turnColumn
                        anchors.fill: parent
                        anchors.margins: 14
                        spacing: 9
                        Text {
                            text: "IMU 定角转向 · TURN"
                            color: Theme.Theme.text
                            font.family: AppFonts.ui
                            font.pointSize: 12
                            font.weight: Font.DemiBold
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            Text {
                                text: "角度"
                                color: Theme.Theme.secondary
                                font.family: AppFonts.ui
                                font.pointSize: 9
                            }
                            ThemedTextField {
                                id: turnAngleInput
                                objectName: "turnAngleInput"
                                Layout.fillWidth: true
                                text: String(serialModel.uiSettings.turnAngle || "90")
                                placeholderText: "±1～360°"
                                validator: DoubleValidator { bottom: -360; top: 360; decimals: 2 }
                                onTextEdited: serialModel.saveUiSetting("turnAngle", text)
                                onAccepted: page.submitTurn()
                            }
                            Text {
                                text: "°"
                                color: Theme.Theme.secondary
                                font.family: AppFonts.ui
                                font.pointSize: 9
                            }
                            Text {
                                text: "上限"
                                color: Theme.Theme.secondary
                                font.family: AppFonts.ui
                                font.pointSize: 9
                            }
                            ThemedTextField {
                                id: turnRpmInput
                                objectName: "turnRpmInput"
                                Layout.preferredWidth: 72
                                text: String(serialModel.uiSettings.turnRpm || "18")
                                placeholderText: "RPM"
                                validator: IntValidator { bottom: 10; top: 150 }
                                onTextEdited: serialModel.saveUiSetting("turnRpm", text)
                                onAccepted: page.submitTurn()
                            }
                            Text {
                                text: "RPM"
                                color: Theme.Theme.secondary
                                font.family: AppFonts.ui
                                font.pointSize: 9
                            }
                            ThemedButton {
                                objectName: "startTurnButton"
                                text: "开始定角转向"
                                highlighted: true
                                enabled: page.controls.canRunMotion && page.summary.odomValid
                                onClicked: page.submitTurn()
                            }
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            ThemedButton { text: "左转 90°"; enabled: page.controls.canRunMotion && page.summary.odomValid
                                onClicked: page.startTurn(90, 35) }
                            ThemedButton { text: "右转 90°"; enabled: page.controls.canRunMotion && page.summary.odomValid
                                onClicked: page.startTurn(-90, 35) }
                            ThemedButton { text: "掉头 180°"; enabled: page.controls.canRunMotion && page.summary.odomValid
                                onClicked: page.startTurn(180, 35) }
                            Item { Layout.fillWidth: true }
                        }
                        Rectangle { Layout.fillWidth: true; Layout.preferredHeight: 1; color: Theme.Theme.border }
                        Text {
                            Layout.fillWidth: true
                            text: "转向极性：" + page.summary.turnProbeHeadingInvertText + " · "
                                  + page.summary.turnProbeStateText
                            color: Theme.Theme.secondary
                            font.family: AppFonts.ui
                            font.pointSize: 9
                            elide: Text.ElideRight
                        }
                        Text {
                            Layout.fillWidth: true
                            text: page.summary.motionMode === 2
                                  ? "角度误差 " + page.summary.motionErrorText : "角度误差 —"
                            color: Theme.Theme.accent
                            font.family: AppFonts.mono
                            font.pointSize: 9
                        }
                        ThemedButton {
                            objectName: "turnCalibrationNavigationButton"
                            visible: page.summary.turnProbeState !== 2
                            text: "去电机页校准"
                            enabled: !serialModel.demoMode
                            onClicked: page.navigateToPage(2)
                        }
                    }
                }
            }

            Rectangle {
                Layout.fillWidth: true
                Layout.alignment: Qt.AlignTop
                implicitHeight: trackColumn.implicitHeight + 28
                radius: Theme.Theme.radiusCard
                color: Theme.Theme.surface
                border.color: Theme.Theme.border
                ColumnLayout {
                    id: trackColumn
                    anchors.fill: parent
                    anchors.margins: 14
                    spacing: 9

                    RowLayout {
                        Layout.fillWidth: true
                        Text {
                            text: "灰度循迹闭环 · TRACK"
                            color: Theme.Theme.text
                            font.family: AppFonts.ui
                            font.pointSize: 12
                            font.weight: Font.DemiBold
                        }
                        StatusBadge {
                            label: page.summary.motionActive && page.summary.motionMode === 3
                                   ? "循迹运行中"
                                   : page.grayscale.status === "live" ? "灰度有效" : "等待灰度帧"
                            tone: page.summary.motionActive && page.summary.motionMode === 3
                                  ? Theme.Theme.warning
                                  : page.grayscale.status === "live" ? Theme.Theme.success
                                  : Theme.Theme.secondary
                            active: (page.summary.motionActive && page.summary.motionMode === 3)
                                    || page.grayscale.status === "live"
                        }
                        Item { Layout.fillWidth: true }
                        ThemedButton {
                            objectName: "openGrayscalePageButton"
                            text: "查看灰度探头"
                            onClicked: page.navigateToPage(3)
                        }
                    }

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: 7
                        Text { text: "速度"; color: Theme.Theme.secondary; font.family: AppFonts.ui; font.pointSize: 9 }
                        ThemedTextField {
                            id: trackSpeedInput
                            objectName: "trackSpeedInput"
                            Layout.preferredWidth: 70
                            text: String(serialModel.uiSettings.trackSpeed || "5")
                            placeholderText: "3～100"
                            validator: IntValidator { bottom: 3; top: 100 }
                            onTextEdited: serialModel.saveUiSetting("trackSpeed", text)
                            onAccepted: page.submitTrack()
                        }
                        Text { text: "cm/s  Kp"; color: Theme.Theme.secondary; font.family: AppFonts.ui; font.pointSize: 9 }
                        ThemedTextField {
                            id: trackKpInput
                            objectName: "trackKpInput"
                            Layout.preferredWidth: 72
                            text: String(serialModel.uiSettings.trackKp || "12.0")
                            placeholderText: "0～50"
                            validator: DoubleValidator { bottom: 0; top: 50; decimals: 2 }
                            onTextEdited: serialModel.saveUiSetting("trackKp", text)
                            onAccepted: page.submitTrack()
                        }
                        Text { text: "Kd"; color: Theme.Theme.secondary; font.family: AppFonts.ui; font.pointSize: 9 }
                        ThemedTextField {
                            id: trackKdInput
                            objectName: "trackKdInput"
                            Layout.preferredWidth: 72
                            text: String(serialModel.uiSettings.trackKd || "1.0")
                            placeholderText: "0～20"
                            validator: DoubleValidator { bottom: 0; top: 20; decimals: 2 }
                            onTextEdited: serialModel.saveUiSetting("trackKd", text)
                            onAccepted: page.submitTrack()
                        }
                        Text { text: "丢线超时"; color: Theme.Theme.secondary; font.family: AppFonts.ui; font.pointSize: 9 }
                        ThemedTextField {
                            id: trackLostInput
                            objectName: "trackLostInput"
                            Layout.preferredWidth: 76
                            text: String(serialModel.uiSettings.trackLostMs || "600")
                            placeholderText: "100～3000"
                            validator: IntValidator { bottom: 100; top: 3000 }
                            onTextEdited: serialModel.saveUiSetting("trackLostMs", text)
                            onAccepted: page.submitTrack()
                        }
                        Text { text: "ms  停路口"; color: Theme.Theme.secondary; font.family: AppFonts.ui; font.pointSize: 9 }
                        ThemedTextField {
                            id: trackJunctionInput
                            objectName: "trackJunctionInput"
                            Layout.preferredWidth: 58
                            text: String(serialModel.uiSettings.trackJunctions || "0")
                            placeholderText: "0～20"
                            validator: IntValidator { bottom: 0; top: 20 }
                            onTextEdited: serialModel.saveUiSetting("trackJunctions", text)
                            onAccepted: page.submitTrack()
                        }
                        Text { text: "个"; color: Theme.Theme.secondary; font.family: AppFonts.ui; font.pointSize: 9 }
                        ThemedButton {
                            objectName: "startLineTrackButton"
                            text: "启动循迹"
                            highlighted: true
                            enabled: page.controls.canRunMotion && page.grayscale.status === "live"
                            onClicked: page.submitTrack()
                            ToolTip.visible: hovered && !enabled
                            ToolTip.text: !page.controls.canRunMotion
                                           ? "需要电机待机且编码器反馈就绪"
                                           : "等待有效的灰度帧"
                        }
                    }

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: 12
                        CheckBox {
                            id: trackActiveHigh
                            objectName: "trackActiveHighCheckBox"
                            text: "高电平=黑线"
                            checked: serialModel.grayscale.activeHigh
                            onToggled: {
                                serialModel.grayscale.setActiveHigh(checked)
                                serialModel.saveUiSetting("activeHigh", checked)
                            }
                            font.family: AppFonts.ui
                            font.pointSize: 9
                        }
                        CheckBox {
                            id: trackInvertSteer
                            objectName: "trackInvertSteerCheckBox"
                            text: "反向转向"
                            checked: Boolean(serialModel.uiSettings.trackInvertSteer)
                            onToggled: serialModel.saveUiSetting("trackInvertSteer", checked)
                            font.family: AppFonts.ui
                            font.pointSize: 9
                        }
                        CheckBox {
                            id: trackAdaptive
                            objectName: "trackAdaptiveCheckBox"
                            text: "自适应 PID"
                            checked: Boolean(serialModel.uiSettings.trackAdaptive)
                            onToggled: serialModel.saveUiSetting("trackAdaptive", checked)
                            font.family: AppFonts.ui
                            font.pointSize: 9
                            ToolTip.visible: hovered
                            ToolTip.text: "按循迹速度调度 Kp/Kd，并根据偏心方向变化抑制蛇形振荡"
                        }
                        CheckBox {
                            id: resetBeforeTrackCheck
                            objectName: "resetBeforeTrackCheckBox"
                            text: "启动前清零里程计与姿态"
                            checked: true
                        }
                        Rectangle { Layout.preferredWidth: 1; Layout.preferredHeight: 22; color: Theme.Theme.border }
                        ThemedButton {
                            objectName: "trackSlowPresetButton"
                            text: "慢速调试 25 cm/s"
                            enabled: page.controls.canRunMotion && page.grayscale.status === "live"
                            onClicked: page.startTrack(25, trackKpInput.text, trackKdInput.text,
                                                       trackLostInput.text, 0)
                        }
                        ThemedButton {
                            objectName: "trackOneJunctionButton"
                            text: "运行至 1 路口"
                            enabled: page.controls.canRunMotion && page.grayscale.status === "live"
                            onClicked: page.startTrack(trackSpeedInput.text, trackKpInput.text,
                                                       trackKdInput.text, trackLostInput.text, 1)
                        }
                        ThemedButton {
                            objectName: "trackTwoJunctionButton"
                            text: "运行至 2 路口"
                            enabled: page.controls.canRunMotion && page.grayscale.status === "live"
                            onClicked: page.startTrack(trackSpeedInput.text, trackKpInput.text,
                                                       trackKdInput.text, trackLostInput.text, 2)
                        }
                        Item { Layout.fillWidth: true }
                    }

                    Rectangle { Layout.fillWidth: true; Layout.preferredHeight: 1; color: Theme.Theme.border }
                    Text {
                        objectName: "lineTrackTelemetryText"
                        Layout.fillWidth: true
                        text: "线位 " + page.summary.trackPosText + " · 纠偏 "
                              + page.summary.trackDiffText + " · 丢线 "
                              + (page.summary.trackLostMs == null ? "—" : page.summary.trackLostMs + " ms")
                              + " · 路口 " + (page.summary.trackJunctions == null
                                                ? "—" : page.summary.trackJunctions)
                              + " · 命中 " + (page.summary.trackActiveCount == null
                                              ? "—" : page.summary.trackActiveCount + "/8")
                        color: page.summary.motionState === 3 && page.summary.motionMode === 3
                               ? Theme.Theme.error : Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 9
                        elide: Text.ElideRight
                    }
                    Text {
                        Layout.fillWidth: true
                        visible: page.summary.motionMode === 3
                        text: page.summary.motionStateText + " · " + page.summary.motionReasonText
                              + " · 目标 " + page.summary.motionTargetText
                              + " · 进度 " + page.summary.motionProgressText
                              + " · 误差 " + page.summary.motionErrorText
                        color: page.summary.motionState === 3 ? Theme.Theme.error : Theme.Theme.accent
                        font.family: AppFonts.mono
                        font.pointSize: 9
                        elide: Text.ElideRight
                    }
                }
            }

            Rectangle {
                objectName: "motionSequenceCard"
                Layout.fillWidth: true
                implicitHeight: sequenceColumn.implicitHeight + 28
                radius: Theme.Theme.radiusCard
                color: Theme.Theme.surface
                border.color: Theme.Theme.border

                ColumnLayout {
                    id: sequenceColumn
                    anchors.fill: parent
                    anchors.margins: 14
                    spacing: 9

                    RowLayout {
                        Layout.fillWidth: true
                        Text {
                            text: "组合任务序列"
                            color: Theme.Theme.text
                            font.family: AppFonts.ui
                            font.pointSize: 12
                            font.weight: Font.DemiBold
                        }
                        StatusBadge {
                            label: page.summary.seqStateText
                            tone: page.summary.seqActive ? Theme.Theme.warning
                                  : page.summary.seqState === 3 || page.summary.seqState === 4
                                    ? Theme.Theme.error
                                    : page.summary.seqState === 2 ? Theme.Theme.success
                                    : Theme.Theme.secondary
                            active: page.summary.seqActive || page.summary.seqState === 2
                                     || page.summary.seqState === 3 || page.summary.seqState === 4
                        }
                        Item { Layout.fillWidth: true }
                        Text {
                            objectName: "motionSequenceProgressText"
                            text: page.summary.seqProgressText
                            color: page.summary.seqState === 3 || page.summary.seqState === 4
                                   ? Theme.Theme.error : Theme.Theme.secondary
                            font.family: AppFonts.mono
                            font.pointSize: 9
                            elide: Text.ElideRight
                        }
                    }

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: 8
                        ThemedButton {
                            objectName: "sequenceLeftPresetButton"
                            text: "循迹 → 前进 10 cm → 左转 → 循迹停车"
                            enabled: page.controls.canRunMotion && page.grayscale.status === "live"
                                     && page.summary.odomValid
                            onClicked: page.startSequence(90, 0)
                            ToolTip.visible: hovered && !enabled
                            ToolTip.text: !page.controls.canRunMotion
                                           ? "需要电机待机且编码器反馈就绪"
                                           : page.grayscale.status !== "live" ? "等待有效灰度帧"
                                           : "需要有效 IMU 航向数据"
                        }
                        ThemedButton {
                            objectName: "sequenceRightPresetButton"
                            text: "循迹 → 前进 10 cm → 右转 → 循迹停车"
                            enabled: page.controls.canRunMotion && page.grayscale.status === "live"
                                     && page.summary.odomValid
                            onClicked: page.startSequence(-90, 0)
                        }
                        ThemedButton {
                            objectName: "sequenceReturnPresetButton"
                            text: "循迹 → 停顿 300 ms → 掉头 → 循迹回程"
                            enabled: page.controls.canRunMotion && page.grayscale.status === "live"
                                     && page.summary.odomValid
                            onClicked: page.startSequence(180, 300)
                        }
                    }

                    Text {
                        Layout.fillWidth: true
                        text: page.summary.seqState === 3 || page.summary.seqState === 4
                              ? "异常原因：" + page.summary.seqReasonText
                              : "每段循迹均使用当前速度、PD 与极性设置；运行中可按空格急停。"
                        color: page.summary.seqState === 3 || page.summary.seqState === 4
                               ? Theme.Theme.error : Theme.Theme.secondary
                        font.family: AppFonts.ui
                        font.pointSize: 9
                        elide: Text.ElideRight
                    }
                }
            }
        }
    }
}
