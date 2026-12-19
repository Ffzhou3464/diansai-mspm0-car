pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

ColumnLayout {
    id: root
    property var summary: serialModel.motor.summary
    property var controls: serialModel.motorControl.view
    property var grayscale: serialModel.grayscale.snapshot
    property var trajectoryPoints: []

    signal clearTrajectoryRequested(bool waitForReset)

    readonly property string distanceValue: summary.odomDistMm == null ? "—" : (summary.odomDistMm / 10).toFixed(1)
    readonly property string xValue: summary.odomXMm == null ? "—" : (summary.odomXMm / 10).toFixed(1)
    readonly property string yValue: summary.odomYMm == null ? "—" : (summary.odomYMm / 10).toFixed(1)
    readonly property string yawValue: !summary.odomValid || summary.odomYawDeg == null ? "—" : Number(summary.odomYawDeg).toFixed(2)

    function repaintTrajectory() {
        if (visible) trajectoryCanvas.requestPaint()
    }

    onVisibleChanged: if (visible) trajectoryCanvas.requestPaint()

    spacing: Theme.Theme.spaceSm

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceMd

        // 左侧 KPI + 快捷清零 + 折叠脉冲标定
        Components.SurfaceCard {
            Layout.fillWidth: true
            Layout.fillHeight: true
            padding: 12

            RowLayout {
                Layout.fillWidth: true
                spacing: 24
                ColumnLayout {
                    Layout.minimumWidth: 108
                    spacing: 2
                    Text { text: "累计里程"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { text: root.distanceValue + " cm"; color: Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontKpi; font.weight: Font.DemiBold }
                }
                Rectangle { width: 1; Layout.preferredHeight: 32; Layout.alignment: Qt.AlignVCenter; color: Theme.Theme.border }
                ColumnLayout {
                    Layout.minimumWidth: 140
                    spacing: 2
                    Text { text: "平面坐标 (X / Y)"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { text: root.xValue + " / " + root.yValue + " cm"; color: Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontSection; font.weight: Font.DemiBold }
                }
                Rectangle { width: 1; Layout.preferredHeight: 32; Layout.alignment: Qt.AlignVCenter; color: Theme.Theme.border }
                ColumnLayout {
                    Layout.minimumWidth: 112
                    spacing: 2
                    Text { text: "IMU 航向 Yaw"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { text: root.yawValue + " °"; color: Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontKpi; font.weight: Font.DemiBold }
                }
                Item { Layout.fillWidth: true }
                ColumnLayout {
                    spacing: 2
                    Text { text: root.summary.motionStateText || "待机"; color: root.summary.motionActive ? Theme.Theme.warning : Theme.Theme.accent; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontText; font.weight: Font.DemiBold }
                    Text { text: root.summary.motionReasonText || ""; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                }
            }

            RowLayout {
                Layout.fillWidth: true
                spacing: 8
                Components.ActionButton {
                    objectName: "odometryResetButton"
                    text: "里程计清零"
                    variant: "secondary"
                    enabled: root.controls.canRunMotion
                    onClicked: {
                        root.clearTrajectoryRequested(true)
                        serialModel.motorControl.resetOdometry()
                    }
                }
                Components.ActionButton {
                    objectName: "attitudeResetButton"
                    text: "IMU 姿态归零"
                    variant: "secondary"
                    enabled: serialModel.connected
                    onClicked: serialModel.calibration.resetAttitude()
                }
                Item { Layout.fillWidth: true }
                Text {
                    text: "8 路灰度"
                    color: Theme.Theme.secondary
                    font.family: Theme.Theme.fontBody
                    font.pixelSize: Theme.Theme.fontCaption
                }
                Repeater {
                    model: 8
                    delegate: Rectangle {
                        id: gCell
                        required property int index
                        readonly property int level: root.grayscale.channels[gCell.index]
                        width: 14
                        height: 10
                        radius: 3
                        color: gCell.level < 0 ? Theme.Theme.raised
                              : gCell.level === (serialModel.grayscale.activeHigh ? 1 : 0) ? Theme.Theme.accent : "#CBD5E1"
                        border.width: 1
                        border.color: Theme.Theme.border
                    }
                }
                Text {
                    text: root.grayscale.trackState || "待机"
                    color: root.grayscale.trackState === "丢线" ? Theme.Theme.error : Theme.Theme.secondary
                    font.family: Theme.Theme.fontBody
                    font.pixelSize: Theme.Theme.fontCaption
                }
            }

            Components.AdvancedToggleSection {
                objectName: "motionDistanceCalToggle"
                Layout.fillWidth: true
                title: "距离脉冲标定"
                expanded: false
                RowLayout {
                    Layout.fillWidth: true
                    spacing: 8
                    Components.CompactField {
                        id: actualDistanceInput
                        objectName: "actualDistanceInput"
                        label: "实测距离 (cm)"
                        text: String(serialModel.uiSettings.actualDistance || "100")
                        fieldWidth: 78
                        validator: DoubleValidator { bottom: 5; top: 1000; decimals: 1 }
                        onTextEdited: serialModel.saveUiSetting("actualDistance", text)
                        onAccepted: calDistBtn.clicked()
                    }
                    Components.ActionButton {
                        id: calDistBtn
                        objectName: "calibrateEncoderByDistanceButton"
                        text: "校准脉冲并保存"
                        variant: "primary"
                        enabled: root.controls.canEdit && root.summary.odomDistMm != null && Math.abs(Number(root.summary.odomDistMm)) >= 50
                        onClicked: {
                            serialModel.motorControl.calibrateEncoderByDistance(
                                Number(root.summary.odomDistMm), Number(actualDistanceInput.text))
                        }
                    }
                    Item { Layout.fillWidth: true }
                }
            }
        }

        // 右侧：实时平面轨迹图
        Components.SurfaceCard {
            Layout.preferredWidth: 280
            Layout.fillHeight: true
            padding: 10

            RowLayout {
                Layout.fillWidth: true
                Text {
                    text: "实时轨迹 · " + root.trajectoryPoints.length + " 点"
                    color: Theme.Theme.secondary
                    font.family: Theme.Theme.fontBody
                    font.pixelSize: Theme.Theme.fontCaption
                }
                Item { Layout.fillWidth: true }
                Components.ActionButton {
                    objectName: "clearTrajectoryButton"
                    text: "清除"
                    variant: "ghost"
                    onClicked: root.clearTrajectoryRequested(false)
                }
            }

            Canvas {
                id: trajectoryCanvas
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.minimumHeight: 96
                antialiasing: true
                onPaint: {
                    const ctx = getContext("2d")
                    ctx.clearRect(0, 0, width, height)
                    const pts = root.trajectoryPoints
                    if (pts.length === 0) return
                    let minX = pts[0].x, maxX = minX, minY = pts[0].y, maxY = minY
                    for (let i = 1; i < pts.length; ++i) {
                        minX = Math.min(minX, pts[i].x); maxX = Math.max(maxX, pts[i].x)
                        minY = Math.min(minY, pts[i].y); maxY = Math.max(maxY, pts[i].y)
                    }
                    const span = Math.max(100, Math.max(maxX - minX, maxY - minY))
                    const pad = 10
                    const scale = Math.min((width - pad * 2) / span, (height - pad * 2) / span)
                    const cx = (minX + maxX) / 2
                    const cy = (minY + maxY) / 2
                    ctx.strokeStyle = "#1D4ED8"
                    ctx.lineWidth = 2
                    ctx.beginPath()
                    for (let j = 0; j < pts.length; ++j) {
                        const px = width / 2 + (pts[j].x - cx) * scale
                        const py = height / 2 - (pts[j].y - cy) * scale
                        if (j === 0) ctx.moveTo(px, py)
                        else ctx.lineTo(px, py)
                    }
                    ctx.stroke()
                }
                onWidthChanged: requestPaint()
                onHeightChanged: requestPaint()
            }
        }
    }
}
