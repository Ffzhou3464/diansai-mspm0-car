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

        // 左侧 KPI + 快捷清零 + 折叠脉冲标定（收紧垂直留白）
        Components.SurfaceCard {
            Layout.fillWidth: true
            Layout.fillHeight: true
            padding: 10

            RowLayout {
                Layout.fillWidth: true
                spacing: 24
                ColumnLayout {
                    Layout.minimumWidth: 108
                    spacing: 1
                    Text { text: "累计里程"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { text: root.distanceValue + " cm"; color: Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontKpi; font.weight: Font.DemiBold }
                }
                Rectangle { width: 1; Layout.preferredHeight: 28; Layout.alignment: Qt.AlignVCenter; color: Theme.Theme.border }
                ColumnLayout {
                    Layout.minimumWidth: 140
                    spacing: 1
                    Text { text: "平面坐标 (X / Y)"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { text: root.xValue + " / " + root.yValue + " cm"; color: Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontKpi; font.weight: Font.DemiBold }
                }
                Rectangle { width: 1; Layout.preferredHeight: 28; Layout.alignment: Qt.AlignVCenter; color: Theme.Theme.border }
                ColumnLayout {
                    Layout.minimumWidth: 112
                    spacing: 1
                    Text { text: "IMU 航向 Yaw"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
                    Text { text: root.yawValue + " °"; color: Theme.Theme.text; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontKpi; font.weight: Font.DemiBold }
                }
                Item { Layout.fillWidth: true }
                ColumnLayout {
                    spacing: 1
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
                    enabled: root.controls.canEdit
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
                        id: gCell; required property int index
                        readonly property int lv: root.grayscale.channels[gCell.index]
                        width: 14; height: 10; radius: 3; border.width: 1; border.color: Theme.Theme.border
                        color: gCell.lv < 0 ? Theme.Theme.raised : gCell.lv === (serialModel.grayscale.activeHigh ? 1 : 0) ? Theme.Theme.accent : "#CBD5E1"
                    }
                }
                Text {
                    text: root.grayscale.trackState || "待机"
                    color: root.grayscale.trackState === "丢线" ? Theme.Theme.error : Theme.Theme.secondary
                    font.family: Theme.Theme.fontBody
                    font.pixelSize: Theme.Theme.fontCaption
                }
            }

            Text {
                objectName: "odomDiagnosticText"
                Layout.fillWidth: true
                text: {
                    const a = root.summary.odomDistAMm == null ? "—" : (root.summary.odomDistAMm / 10).toFixed(1)
                    const b = root.summary.odomDistBMm == null ? "—" : (root.summary.odomDistBMm / 10).toFixed(1)
                    const d = root.summary.odomWheelDiffMm == null ? "—" : ((root.summary.odomWheelDiffMm >= 0 ? "+" : "") + (root.summary.odomWheelDiffMm / 10).toFixed(1))
                    const base = "轮里程 A " + a + " / B " + b + " cm · 轮差 " + d + " cm"
                    if (root.summary.odomFresh && !root.summary.odomValid)
                        return base + " · IMU 未校准：仅累计里程，X/Y 轨迹暂停"
                    return base
                }
                color: (root.summary.odomFresh && !root.summary.odomValid) ? Theme.Theme.warning : Theme.Theme.secondary
                font.family: Theme.Theme.fontMono
                font.pixelSize: Theme.Theme.fontCaption
                elide: Text.ElideRight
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

        // 右侧：实时平面轨迹图（加宽显示比例，低对比度网格 + 自动比例尺 + 起点/当前点）
        Components.SurfaceCard {
            Layout.preferredWidth: 380
            Layout.minimumWidth: 320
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

            Rectangle {
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.minimumHeight: 112
                radius: Theme.Theme.radiusSmall
                color: Theme.Theme.plotArea
                border.width: 1
                border.color: Theme.Theme.border

                Canvas {
                    id: trajectoryCanvas
                    anchors.fill: parent
                    anchors.margins: 1
                    antialiasing: true
                    onPaint: {
                        const ctx = getContext("2d")
                        ctx.clearRect(0, 0, width, height)
                        if (width <= 8 || height <= 8) return
                        const pts = root.trajectoryPoints
                        let minX = 0, maxX = 0, minY = 0, maxY = 0
                        if (pts.length > 0) {
                            minX = maxX = pts[0].x; minY = maxY = pts[0].y
                            for (let i = 1; i < pts.length; ++i) {
                                minX = Math.min(minX, pts[i].x); maxX = Math.max(maxX, pts[i].x)
                                minY = Math.min(minY, pts[i].y); maxY = Math.max(maxY, pts[i].y)
                            }
                        }
                        const span = Math.max(400, Math.max(maxX - minX, maxY - minY))
                        const pad = 16
                        const scale = Math.min((width - pad * 2) / span, (height - pad * 2) / span)
                        const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2
                        const steps = [100, 200, 500, 1000, 2000]
                        let barMm = 500
                        for (let c = 0; c < steps.length; ++c) {
                            const pxLen = steps[c] * scale
                            if (pxLen >= 38 && pxLen <= width * 0.42) { barMm = steps[c]; break }
                        }
                        ctx.strokeStyle = Theme.Theme.grid; ctx.lineWidth = 1
                        const halfW = (width / 2) / scale, halfH = (height / 2) / scale
                        const gx0 = Math.floor((cx - halfW) / barMm) * barMm, gx1 = Math.ceil((cx + halfW) / barMm) * barMm
                        const gy0 = Math.floor((cy - halfH) / barMm) * barMm, gy1 = Math.ceil((cy + halfH) / barMm) * barMm
                        ctx.beginPath()
                        for (let gx = gx0; gx <= gx1; gx += barMm) {
                            const px = Math.round(width / 2 + (gx - cx) * scale) + 0.5
                            ctx.moveTo(px, 0); ctx.lineTo(px, height)
                        }
                        for (let gy = gy0; gy <= gy1; gy += barMm) {
                            const py = Math.round(height / 2 - (gy - cy) * scale) + 0.5
                            ctx.moveTo(0, py); ctx.lineTo(width, py)
                        }
                        ctx.stroke()
                        if (pts.length > 0) {
                            ctx.strokeStyle = Theme.Theme.yaw; ctx.lineWidth = 2; ctx.beginPath()
                            for (let j = 0; j < pts.length; ++j) {
                                const px = width / 2 + (pts[j].x - cx) * scale
                                const py = height / 2 - (pts[j].y - cy) * scale
                                if (j === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py)
                            }
                            ctx.stroke()
                            const sx = width / 2 + (pts[0].x - cx) * scale, sy = height / 2 - (pts[0].y - cy) * scale
                            ctx.fillStyle = Theme.Theme.success; ctx.beginPath(); ctx.arc(sx, sy, 3.5, 0, Math.PI * 2); ctx.fill()
                            const last = pts[pts.length - 1]
                            const lx = width / 2 + (last.x - cx) * scale, ly = height / 2 - (last.y - cy) * scale
                            ctx.save(); ctx.translate(lx, ly); ctx.rotate(-(Number(last.yaw) || 0) * Math.PI / 180)
                            ctx.fillStyle = Theme.Theme.accent; ctx.strokeStyle = Theme.Theme.text; ctx.lineWidth = 1.2
                            ctx.beginPath(); ctx.moveTo(8, 0); ctx.lineTo(-5, -4.5); ctx.lineTo(-3, 0); ctx.lineTo(-5, 4.5); ctx.closePath()
                            ctx.fill(); ctx.stroke(); ctx.restore()
                        }
                        const barPx = Math.max(24, Math.min(width - 20, barMm * scale))
                        const bx2 = width - 10, bx1 = bx2 - barPx, by = height - 10
                        ctx.strokeStyle = Theme.Theme.muted; ctx.lineWidth = 1.5
                        ctx.beginPath(); ctx.moveTo(bx1, by - 3); ctx.lineTo(bx1, by); ctx.lineTo(bx2, by); ctx.lineTo(bx2, by - 3); ctx.stroke()
                        const label = barMm >= 1000 ? (barMm / 1000).toFixed(0) + " m" : (barMm / 10).toFixed(0) + " cm"
                        ctx.fillStyle = Theme.Theme.secondary; ctx.font = "11px \"Cascadia Mono\", \"Microsoft YaHei UI\""; ctx.textAlign = "right"
                        ctx.fillText(label, bx2, by - 6)
                    }
                    onWidthChanged: requestPaint()
                    onHeightChanged: requestPaint()
                }
            }
        }
    }
}
