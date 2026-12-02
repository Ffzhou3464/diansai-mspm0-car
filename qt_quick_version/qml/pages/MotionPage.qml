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
    readonly property string distanceValue: summary.odomDistMm === null
                                             ? "—" : (summary.odomDistMm / 10).toFixed(1)
    readonly property string xValue: summary.odomXMm === null
                                     ? "—" : (summary.odomXMm / 10).toFixed(1)
    readonly property string yValue: summary.odomYMm === null
                                     ? "—" : (summary.odomYMm / 10).toFixed(1)
    readonly property string yawValue: !summary.odomValid || summary.odomYawDeg === null
                                       ? "—" : Number(summary.odomYawDeg).toFixed(2)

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

    Shortcut {
        objectName: "motionEmergencyStopShortcut"
        sequence: "Space"
        context: Qt.WindowShortcut
        enabled: page.visible && serialModel.connected
                 && !moveDistanceInput.activeFocus && !moveSpeedInput.activeFocus
                 && !turnAngleInput.activeFocus && !turnRpmInput.activeFocus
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
                Text {
                    text: "里程计 " + (page.summary.odomValid ? "航向有效" : "位置暂不更新")
                    color: page.summary.odomValid ? Theme.Theme.success : Theme.Theme.warning
                    font.family: AppFonts.ui
                    font.pointSize: 9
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
                    footnote: "轮 A " + (page.summary.odomDistAMm === null ? "—"
                                           : (page.summary.odomDistAMm / 10).toFixed(1))
                             + " · 轮 B " + (page.summary.odomDistBMm === null ? "—"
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
                    onClicked: serialModel.motorControl.resetOdometry()
                }
                ThemedButton {
                    objectName: "attitudeResetButton"
                    text: "IMU 姿态归零"
                    enabled: serialModel.connected
                    onClicked: serialModel.calibration.resetAttitude()
                }
                Item { Layout.fillWidth: true }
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
                                text: "50"
                                placeholderText: "-500～500 cm"
                                validator: DoubleValidator { bottom: -500; top: 500; decimals: 1 }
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
                                text: "20"
                                placeholderText: "5～120"
                                validator: IntValidator { bottom: 5; top: 120 }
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
                            text: "进度 " + page.summary.motionProgressText + " · 剩余 "
                                  + page.summary.motionErrorText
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
                                text: "90"
                                placeholderText: "±1～360°"
                                validator: DoubleValidator { bottom: -360; top: 360; decimals: 2 }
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
                                text: "60"
                                placeholderText: "RPM"
                                validator: IntValidator { bottom: 10; top: 150 }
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
                                onClicked: page.startTurn(90, 60) }
                            ThemedButton { text: "右转 90°"; enabled: page.controls.canRunMotion && page.summary.odomValid
                                onClicked: page.startTurn(-90, 60) }
                            ThemedButton { text: "掉头 180°"; enabled: page.controls.canRunMotion && page.summary.odomValid
                                onClicked: page.startTurn(180, 60) }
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
                            text: "角度误差 " + page.summary.motionErrorText
                            color: Theme.Theme.accent
                            font.family: AppFonts.mono
                            font.pointSize: 9
                        }
                    }
                }
            }

            Rectangle {
                Layout.fillWidth: true
                Layout.preferredHeight: 76
                radius: Theme.Theme.radiusCard
                color: Theme.Theme.raised
                border.color: Theme.Theme.border
                RowLayout {
                    anchors.fill: parent
                    anchors.margins: 14
                    spacing: 10
                    ColumnLayout {
                        Layout.fillWidth: true
                        Text {
                            text: "灰度循迹闭环 · 第二阶段"
                            color: Theme.Theme.text
                            font.family: AppFonts.ui
                            font.pointSize: 10
                            font.weight: Font.DemiBold
                        }
                        Text {
                            text: "接入 8 路 100 Hz 灰度 PD 循迹、丢线记忆与路口计数。"
                            color: Theme.Theme.secondary
                            font.family: AppFonts.ui
                            font.pointSize: 9
                        }
                    }
                    ThemedButton {
                        objectName: "openGrayscalePageButton"
                        text: "检查灰度探头"
                        onClicked: page.navigateToPage(3)
                    }
                }
            }
        }
    }
}
