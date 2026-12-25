import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

Components.SurfaceCard {
    id: root
    title: "操场跑道 2D 俯视图"
    property var summary: serialModel.motor.summary
    property string highlightMode: "full" // "full" | "ab"
    property var points: []

    function repaintIfVisible() {
        if (visible) canvas.requestPaint()
    }

    function clearTrack() {
        points = []
        repaintIfVisible()
    }

    onVisibleChanged: repaintIfVisible()
    onHighlightModeChanged: repaintIfVisible()

    Connections {
        target: serialModel.motor
        function onChanged() {
            const s = serialModel.motor.summary
            if (s.odomValid && s.odomXMm != null && s.odomYMm != null) {
                const x = Number(s.odomXMm) / 1000.0
                const y = Number(s.odomYMm) / 1000.0
                const pts = root.points.slice()
                if (pts.length === 0 || Math.hypot(x - pts[pts.length - 1].x, y - pts[pts.length - 1].y) >= 0.015) {
                    pts.push({x: x, y: y})
                    if (pts.length > 600) pts.shift()
                    root.points = pts
                }
            }
            root.repaintIfVisible()
        }
    }

    Connections {
        target: serialModel.motorControl
        function onOdometryReset() { root.clearTrack() }
    }

    RowLayout {
        Layout.fillWidth: true
        Text {
            text: root.highlightMode === "ab" ? "高亮：AB 直线段 (1.5 m)" : "高亮：整圈跑道 (6.14 m)"
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontCaption
        }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            objectName: "hClearTrackCanvasButton"
            text: "清除轨迹"
            variant: "secondary"
            onClicked: root.clearTrack()
        }
    }

    Canvas {
        id: canvas
        objectName: "hTrackCanvas"
        Layout.fillWidth: true
        Layout.fillHeight: true
        Layout.minimumHeight: 160

        onPaint: {
            const ctx = getContext("2d")
            ctx.reset()
            ctx.fillStyle = Theme.Theme.plotArea
            ctx.fillRect(0, 0, width, height)

            const pad = 26
            const scale = Math.min((width - pad * 2) / 2.6, (height - pad * 2) / 1.15)
            const cx = width * 0.5
            const cy = height * 0.5
            const halfL = 0.75 * scale
            const rad = 0.5 * scale

            function pt(mx, my) { return { x: cx + mx * scale, y: cy - my * scale } }

            // 跑道底线
            ctx.lineWidth = 3
            ctx.strokeStyle = Theme.Theme.borderHover
            ctx.beginPath()
            ctx.moveTo(cx - halfL, cy - rad)
            ctx.lineTo(cx + halfL, cy - rad)
            ctx.arc(cx + halfL, cy, rad, -Math.PI / 2, Math.PI / 2, false)
            ctx.lineTo(cx - halfL, cy + rad)
            ctx.arc(cx - halfL, cy, rad, Math.PI / 2, -Math.PI / 2, false)
            ctx.stroke()

            // 高亮段
            ctx.lineWidth = 4
            ctx.strokeStyle = Theme.Theme.accent
            ctx.beginPath()
            if (root.highlightMode === "ab") {
                ctx.moveTo(cx - halfL, cy - rad)
                ctx.lineTo(cx + halfL, cy - rad)
            } else {
                ctx.moveTo(cx - halfL, cy - rad)
                ctx.lineTo(cx + halfL, cy - rad)
                ctx.arc(cx + halfL, cy, rad, -Math.PI / 2, Math.PI / 2, false)
                ctx.lineTo(cx - halfL, cy + rad)
                ctx.arc(cx - halfL, cy, rad, Math.PI / 2, -Math.PI / 2, false)
            }
            ctx.stroke()

            // A 启停基准线与顺时针箭头
            ctx.strokeStyle = Theme.Theme.warning
            ctx.lineWidth = 2
            ctx.beginPath()
            ctx.moveTo(cx - halfL, cy - rad - 10)
            ctx.lineTo(cx - halfL, cy - rad + 10)
            ctx.stroke()

            ctx.fillStyle = Theme.Theme.accent
            ctx.beginPath()
            ctx.moveTo(cx + 8, cy - rad)
            ctx.lineTo(cx - 2, cy - rad - 5)
            ctx.lineTo(cx - 2, cy - rad + 5)
            ctx.closePath()
            ctx.fill()

            // A/B/C/D 标注
            ctx.fillStyle = Theme.Theme.text
            ctx.font = "11px sans-serif"
            ctx.fillText("A", cx - halfL - 4, cy - rad - 13)
            ctx.fillText("B", cx + halfL - 4, cy - rad - 13)
            ctx.fillText("C", cx + halfL - 4, cy + rad + 16)
            ctx.fillText("D", cx - halfL - 4, cy + rad + 16)

            // 实时轨迹折线 (原点 A 处出发，+X 向 B，+Y 向上)
            if (root.points.length > 1) {
                ctx.strokeStyle = Theme.Theme.success
                ctx.lineWidth = 2
                ctx.beginPath()
                for (let i = 0; i < root.points.length; ++i) {
                    const p = pt(root.points[i].x - 0.75, root.points[i].y + 0.5)
                    if (i === 0) ctx.moveTo(p.x, p.y)
                    else ctx.lineTo(p.x, p.y)
                }
                ctx.stroke()
            }

            // 小车朝向三角
            const sx = root.summary.odomXMm != null ? Number(root.summary.odomXMm) / 1000.0 : 0.0
            const sy = root.summary.odomYMm != null ? Number(root.summary.odomYMm) / 1000.0 : 0.0
            const yaw = (root.summary.odomYawDeg != null ? Number(root.summary.odomYawDeg) : 0.0) * Math.PI / 180.0
            const car = pt(sx - 0.75, sy + 0.5)
            ctx.save()
            ctx.translate(car.x, car.y)
            ctx.rotate(-yaw)
            ctx.fillStyle = Theme.Theme.error
            ctx.beginPath()
            ctx.moveTo(8, 0)
            ctx.lineTo(-5, -5)
            ctx.lineTo(-5, 5)
            ctx.closePath()
            ctx.fill()
            ctx.restore()
        }
    }
}
