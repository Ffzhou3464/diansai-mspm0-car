import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

Item {
    id: root
    property var summary: serialModel.motor.summary
    property var controls: serialModel.motorControl.view
    property var grayscale: serialModel.grayscale.snapshot
    property bool timerRunning: false
    property double elapsedSec: 0.0
    property double startedMs: 0.0
    property bool prevMotionActive: false

    signal toastRequested(string msg)

    function startStopwatch() { startedMs = Date.now(); elapsedSec = 0.0; timerRunning = true }
    function stopStopwatch() {
        if (timerRunning) { elapsedSec = Math.max(0.0, (Date.now() - startedMs) / 1000.0); timerRunning = false }
    }

    readonly property string distCmText: summary.odomDistMm == null ? "—" : (Number(summary.odomDistMm) / 10.0).toFixed(1)
    readonly property string speedCmText: {
        const a = Number(summary.a), b = Number(summary.b)
        return (isFinite(a) && isFinite(b)) ? ((a + b) * 0.5).toFixed(1) : "—"
    }
    readonly property string yawText: (!summary.odomValid || summary.odomYawDeg == null) ? "—" : Number(summary.odomYawDeg).toFixed(2)

    Connections {
        target: serialModel.motor
        function onChanged() {
            const active = Boolean(serialModel.motor.summary.motionActive)
            if (active && !root.prevMotionActive && !root.timerRunning) root.startStopwatch()
            else if (!active && root.prevMotionActive) root.stopStopwatch()
            root.prevMotionActive = active
        }
    }

    Timer {
        interval: 30; repeat: true; running: root.timerRunning
        onTriggered: root.elapsedSec = Math.max(0.0, (Date.now() - root.startedMs) / 1000.0)
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: Theme.Theme.spaceLg
        spacing: Theme.Theme.spaceMd

        // 顶部实测监控条
        Components.SurfaceCard {
            Layout.fillWidth: true
            padding: 12
            RowLayout {
                Layout.fillWidth: true; spacing: Theme.Theme.spaceLg
                ColumnLayout {
                    spacing: 2
                    Text { text: "任务秒表"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { objectName: "hStopwatchText"; text: root.elapsedSec.toFixed(2) + " s"; color: root.timerRunning ? Theme.Theme.accent : Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontKpi; font.weight: Font.DemiBold }
                }
                ColumnLayout {
                    spacing: 2
                    Text { text: "累计里程 (614 / 150 cm)"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { text: root.distCmText + " cm"; color: Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontKpi; font.weight: Font.DemiBold }
                }
                ColumnLayout {
                    spacing: 2
                    Text { text: "当前速度"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { text: root.speedCmText + " cm/s"; color: Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontSection; font.weight: Font.DemiBold }
                }
                ColumnLayout {
                    spacing: 2
                    Text { text: "IMU 航向"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { text: root.yawText + " °"; color: Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontSection; font.weight: Font.DemiBold }
                }
                Item { Layout.fillWidth: true }
                Components.ActionButton {
                    objectName: "hResetOdomButton"; text: "清零里程与姿态"; variant: "secondary"; enabled: root.controls.canEdit
                    onClicked: {
                        hTrackCanvas.clearTrack()
                        serialModel.resetAttitudeAndOdometry()
                        root.elapsedSec = 0.0
                        root.timerRunning = false
                    }
                }
                Components.ActionButton {
                    objectName: "hEmergencyStopButton"; text: "急停"; variant: "danger"; enabled: serialModel.connected
                    onClicked: { root.stopStopwatch(); serialModel.motorControl.stop() }
                }
            }
            RowLayout {
                Layout.fillWidth: true; spacing: Theme.Theme.spaceSm
                Text { text: "8 路灰度"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                Repeater {
                    model: 8
                    delegate: Rectangle {
                        id: ledCell; required property int index
                        readonly property int lv: root.grayscale.channels[ledCell.index]
                        width: 14; height: 10; radius: 3
                        color: lv < 0 ? Theme.Theme.raised : lv === (serialModel.grayscale.activeHigh ? 1 : 0) ? Theme.Theme.accent : Theme.Theme.border
                    }
                }
                Text { objectName: "hGrayStatsText"; text: "亮灯 " + (root.summary.trackActiveCount == null ? "—" : root.summary.trackActiveCount + "/8") + " · 线位 " + (root.summary.trackPosText || "—"); color: Theme.Theme.secondary; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontCaption }
                Item { Layout.fillWidth: true }
            }
        }

        // 中部 6 题独立子页签
        Components.SegmentedControl {
            id: taskSeg
            objectName: "hTaskSegment"
            Layout.fillWidth: true
            items: ["第1题 图传", "第2题 跑圈停A", "第3题 静止控球", "第4题 AB直线", "第5题 整圈O", "第6题 整圈任意点"]
            currentIndex: 1
        }

        // 下方左右分栏：左侧 46% 专属控制，右侧 54% 实时 2D 视图
        RowLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: Theme.Theme.spaceMd

            CompetitionHTaskPanel {
                id: taskPanel
                Layout.preferredWidth: 46
                Layout.fillWidth: true
                Layout.fillHeight: true
                taskIndex: taskSeg.currentIndex
                onTaskStarted: root.startStopwatch()
                onToastRequested: function(msg) { root.toastRequested(msg) }
            }

            ColumnLayout {
                Layout.preferredWidth: 54
                Layout.fillWidth: true
                Layout.fillHeight: true
                spacing: Theme.Theme.spaceMd

                CompetitionHTrackCanvas {
                    id: hTrackCanvas
                    visible: taskSeg.currentIndex === 1 || taskSeg.currentIndex >= 3
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    highlightMode: taskSeg.currentIndex === 3 ? "ab" : "full"
                }

                CompetitionHBeamCanvas {
                    visible: taskSeg.currentIndex === 0 || taskSeg.currentIndex >= 2
                    Layout.fillWidth: true
                    Layout.fillHeight: taskSeg.currentIndex === 0 || taskSeg.currentIndex === 2
                    Layout.preferredHeight: (taskSeg.currentIndex >= 3) ? 145 : 200
                    showTriTargets: taskSeg.currentIndex === 2
                    targetCm: taskSeg.currentIndex === 5 ? taskPanel.ballTargetCm : (root.summary.ballTargetCm != null ? Number(root.summary.ballTargetCm) : 0.0)
                    actualCm: root.summary.ballValid && root.summary.ballPosCm != null ? Number(root.summary.ballPosCm) : 0.0
                    angleDeg: root.summary.ballAngleDeg != null ? Number(root.summary.ballAngleDeg) : 0.0
                    visionOverlayText: taskSeg.currentIndex === 0 ? "图传画面覆盖区（待接入视觉/图传模块）" : ""
                }
            }
        }
    }
}
