import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "theme" as Theme
import "components" as Components

Item {
    id: root
    property int selectedTask: 1
    property bool timerRunning: false
    property double elapsedSec: 0.0
    property double startedMs: 0.0
    property var summary: serialModel.motor.summary
    signal toastRequested(string msg)

    readonly property var taskList: [
        { id: 1, title: "任务 1 · A → B 直行停车", desc: "纯 IMU 绝对航向直行 1500 mm，到达 B 点声光提示并制动停车" },
        { id: 2, title: "任务 2 · A → B → C → D → A 绕圈", desc: "双直道 + 双半圆循迹闭环，4 次顶点声光提示后回 A 停车" },
        { id: 3, title: "任务 3 · 单圈 8 字", desc: "A→C 斜线盲区 + 右半圆 C→B + B→D 斜线盲区 + 左半圆 D→A" },
        { id: 4, title: "任务 4 · 4 圈 8 字", desc: "连续执行任务 3 共 4 圈，16 次顶点声光提示后回 A 停车" }
    ]

    function startStopwatch() { startedMs = Date.now(); elapsedSec = 0.0; timerRunning = true }
    function stopStopwatch() {
        if (timerRunning) { elapsedSec = Math.max(0.0, (Date.now() - startedMs) / 1000.0); timerRunning = false }
    }

    Connections {
        target: serialModel.motorControl
        function onChanged() {
            const running = Boolean(serialModel.motorControl.h24Running)
            if (running && !root.timerRunning) root.startStopwatch()
            else if (!running && root.timerRunning) root.stopStopwatch()
        }
    }

    Timer {
        interval: 40; repeat: true; running: root.timerRunning
        onTriggered: root.elapsedSec = Math.max(0.0, (Date.now() - root.startedMs) / 1000.0)
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: Theme.Theme.spaceLg
        spacing: Theme.Theme.spaceMd

        Components.SurfaceCard {
            Layout.fillWidth: true
            padding: 14
            RowLayout {
                Layout.fillWidth: true
                spacing: Theme.Theme.spaceLg
                ColumnLayout {
                    spacing: 2
                    Text { text: "24 电赛 H 题"; color: Theme.Theme.text; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontSection; font.weight: Font.DemiBold }
                    Text { text: "自适应 2026 椭圆赛道（直道 1500 mm · 半径 500 mm）"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                }
                Item { Layout.fillWidth: true }
                ColumnLayout {
                    spacing: 2
                    Text { text: "任务计时"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { objectName: "h24StopwatchText"; text: root.elapsedSec.toFixed(2) + " s"; color: root.timerRunning ? Theme.Theme.accent : Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontKpi; font.weight: Font.DemiBold }
                }
            }
        }

        GridLayout {
            Layout.fillWidth: true
            columns: 2
            columnSpacing: Theme.Theme.spaceMd
            rowSpacing: Theme.Theme.spaceMd
            Repeater {
                model: root.taskList
                delegate: Rectangle {
                    required property var modelData
                    readonly property bool selected: root.selectedTask === modelData.id
                    objectName: "h24TaskCard_" + modelData.id
                    Layout.fillWidth: true
                    implicitHeight: cardCol.implicitHeight + 24
                    radius: Theme.Theme.radiusSmall
                    color: selected ? Theme.Theme.accentSoft : Theme.Theme.surface
                    border.width: 1
                    border.color: selected ? Theme.Theme.accent : Theme.Theme.border

                    MouseArea {
                        anchors.fill: parent
                        enabled: !serialModel.motorControl.h24Running
                        cursorShape: Qt.PointingHandCursor
                        onClicked: root.selectedTask = modelData.id
                    }

                    ColumnLayout {
                        id: cardCol
                        anchors.fill: parent
                        anchors.margins: 12
                        spacing: 4
                        RowLayout {
                            Layout.fillWidth: true
                            Rectangle {
                                width: 12; height: 12; radius: 6
                                color: selected ? Theme.Theme.accent : "transparent"
                                border.width: 1.5
                                border.color: selected ? Theme.Theme.accent : Theme.Theme.secondary
                            }
                            Text {
                                text: modelData.title
                                color: Theme.Theme.text
                                font.family: Theme.Theme.fontBody
                                font.pixelSize: Theme.Theme.fontText
                                font.weight: selected ? Font.DemiBold : Font.Normal
                                Layout.fillWidth: true
                            }
                        }
                        Text {
                            text: modelData.desc
                            color: Theme.Theme.secondary
                            font.family: Theme.Theme.fontBody
                            font.pixelSize: Theme.Theme.fontCaption
                            wrapMode: Text.WordWrap
                            Layout.fillWidth: true
                        }
                    }
                }
            }
        }

        Components.SurfaceCard {
            Layout.fillWidth: true
            padding: 14
            RowLayout {
                Layout.fillWidth: true
                spacing: Theme.Theme.spaceMd

                Components.CompactField {
                    id: speedField
                    objectName: "h24SpeedField"
                    label: "速度 (cm/s)"
                    text: "32"
                    fieldWidth: 88
                    enabled: !serialModel.motorControl.h24Running
                    validator: IntValidator { bottom: 15; top: 45 }
                }

                Item { Layout.fillWidth: true }

                Components.ActionButton {
                    objectName: "h24StartButton"
                    text: "启动任务"
                    variant: "primary"
                    enabled: serialModel.connected && !serialModel.motorControl.h24Running
                    onClicked: {
                        const sp = Number(speedField.text)
                        if (!isFinite(sp) || sp < 15 || sp > 45 || Math.floor(sp) !== sp) {
                            root.toastRequested("速度须为 15～45 cm/s 的整数")
                            return
                        }
                        serialModel.motorControl.startH24(root.selectedTask, sp)
                    }
                }

                Components.ActionButton {
                    objectName: "h24StopButton"
                    text: "急停"
                    variant: "danger"
                    enabled: serialModel.connected
                    onClicked: {
                        root.stopStopwatch()
                        serialModel.motorControl.stop()
                    }
                }
            }
        }

        Components.SurfaceCard {
            Layout.fillWidth: true
            padding: 14
            ColumnLayout {
                Layout.fillWidth: true
                spacing: 6
                RowLayout {
                    Layout.fillWidth: true
                    Text { text: "运行状态"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { objectName: "h24StatusText"; text: serialModel.motorControl.h24Status; color: serialModel.motorControl.h24Error ? Theme.Theme.error : Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontCaption; Layout.fillWidth: true }
                }
                RowLayout {
                    Layout.fillWidth: true
                    Text { text: "串口回执"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { objectName: "h24ReceiptText"; text: serialModel.motorControl.h24Receipt || "—"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontCaption; Layout.fillWidth: true }
                }
                RowLayout {
                    Layout.fillWidth: true
                    Text { text: "里程 / 航向"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text {
                        text: (root.summary.odomDistMm == null ? "—" : (Number(root.summary.odomDistMm) / 10.0).toFixed(1) + " cm")
                              + " · "
                              + (!root.summary.odomValid || root.summary.odomYawDeg == null ? "—" : Number(root.summary.odomYawDeg).toFixed(2) + "°")
                        color: Theme.Theme.text
                        font.family: Theme.Theme.fontMono
                        font.pixelSize: Theme.Theme.fontCaption
                        Layout.fillWidth: true
                    }
                }
            }
        }

        Item { Layout.fillHeight: true }
    }
}
