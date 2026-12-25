pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

Item {
    id: page
    objectName: "motionPage"

    readonly property var summary: serialModel.motor.summary
    readonly property var controls: serialModel.motorControl.view
    readonly property var grayscale: serialModel.grayscale.snapshot
    property int currentTab: 0
    property var trajectoryPoints: []
    property real lastTrajectoryX: NaN
    property real lastTrajectoryY: NaN
    property bool trajectoryAwaitReset: false

    function clearTrajectory(waitForReset) {
        page.trajectoryPoints = []
        page.lastTrajectoryX = NaN
        page.lastTrajectoryY = NaN
        page.trajectoryAwaitReset = Boolean(waitForReset)
        overviewBar.repaintTrajectory()
    }

    function recordTrajectory() {
        if (!page.summary.odomValid || page.summary.odomXMm == null || page.summary.odomYMm == null)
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
        if (isFinite(page.lastTrajectoryX) && Math.hypot(x - page.lastTrajectoryX, y - page.lastTrajectoryY) < 2)
            return
        const points = page.trajectoryPoints.slice()
        points.push({ x: x, y: y, yaw: Number(page.summary.odomYawDeg) || 0 })
        if (points.length > 1500)
            points.splice(0, points.length - 1500)
        page.trajectoryPoints = points
        page.lastTrajectoryX = x
        page.lastTrajectoryY = y
        overviewBar.repaintTrajectory()
    }

    Connections {
        target: serialModel.motor
        function onChanged() { page.recordTrajectory() }
    }

    Connections {
        target: serialModel.motorControl
        function onOdometryReset() { page.clearTrajectory(true) }
    }

    Connections {
        target: serialModel
        function onConnectedChanged() { page.clearTrajectory(false) }
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: Theme.Theme.pagePadding
        spacing: Theme.Theme.spaceMd

        // 顶部状态消息条
        Rectangle {
            objectName: "motionControlMessageBanner"
            Layout.fillWidth: true
            visible: Boolean(page.controls.message)
            implicitHeight: 32
            radius: Theme.Theme.radiusSmall
            color: Theme.Theme.accentSoft
            border.width: 1
            border.color: Theme.Theme.border
            Text {
                anchors.verticalCenter: parent.verticalCenter
                anchors.left: parent.left
                anchors.leftMargin: 10
                text: String(page.controls.message || "")
                color: Theme.Theme.text
                font.family: Theme.Theme.fontBody
                font.pixelSize: Theme.Theme.fontCaption
            }
        }

        // 上半区：实时概览与轨迹图（吸收多余垂直空间）
        MotionOverviewBar {
            id: overviewBar
            Layout.fillWidth: true
            Layout.fillHeight: true
            summary: page.summary
            controls: page.controls
            grayscale: page.grayscale
            trajectoryPoints: page.trajectoryPoints
            onClearTrajectoryRequested: function(wait) { page.clearTrajectory(wait) }
        }

        // 下半区：Card 容器贴合表单内容高度 + 三段式 SegmentedControl 工作区
        Components.SurfaceCard {
            Layout.fillWidth: true
            padding: 14

            Components.SegmentedControl {
                objectName: "motionTabSegment"
                items: ["定距与转向", "灰度循迹", "组合序列"]
                currentIndex: page.currentTab
                equalWidth: false
                onSelected: function(idx) { page.currentTab = idx }
            }

            StackLayout {
                Layout.fillWidth: true
                currentIndex: page.currentTab

                MotionMoveTurnTab {
                    summary: page.summary
                    controls: page.controls
                }

                MotionTrackTab {
                    id: trackTab
                    summary: page.summary
                    controls: page.controls
                    grayscale: page.grayscale
                    onClearTrajectoryRequested: function(wait) { page.clearTrajectory(wait) }
                }

                MotionSequenceTab {
                    summary: page.summary
                    controls: page.controls
                    grayscale: page.grayscale
                    trackStepProvider: function() { return trackTab.currentTrackStep() }
                }
            }
        }
    }
}
