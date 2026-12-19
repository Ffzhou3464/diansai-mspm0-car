import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

Components.SurfaceCard {
    id: root
    title: "摆杆滚球 2D 侧视图 (25 cm)"
    property real targetCm: 0.0
    property real actualCm: 0.0
    property real angleDeg: 0.0
    property bool showTriTargets: false
    property string visionOverlayText: ""

    function repaintIfVisible() {
        if (visible) canvas.requestPaint()
    }

    onVisibleChanged: repaintIfVisible()
    onTargetCmChanged: repaintIfVisible()
    onActualCmChanged: repaintIfVisible()
    onAngleDegChanged: repaintIfVisible()
    onShowTriTargetsChanged: repaintIfVisible()
    onVisionOverlayTextChanged: repaintIfVisible()

    Canvas {
        id: canvas
        objectName: "hBeamCanvas"
        Layout.fillWidth: true
        Layout.fillHeight: true
        Layout.minimumHeight: 115

        onPaint: {
            const ctx = getContext("2d")
            ctx.reset()
            ctx.fillStyle = Theme.Theme.plotArea
            ctx.fillRect(0, 0, width, height)

            const cx = width * 0.5
            const cy = height * 0.54
            const beamHalfW = Math.min(width * 0.42, 180)
            const pxPerCm = beamHalfW / 12.5
            const rad = -root.angleDeg * Math.PI / 180.0

            // ±1 cm 容差高亮区
            ctx.save()
            ctx.translate(cx, cy)
            ctx.rotate(rad)

            const tolX = root.targetCm * pxPerCm
            ctx.fillStyle = Theme.Theme.accentSoft
            ctx.fillRect(tolX - pxPerCm, -18, pxPerCm * 2, 26)

            // 摆杆主体
            ctx.fillStyle = Theme.Theme.borderHover
            ctx.fillRect(-beamHalfW, -2, beamHalfW * 2, 5)

            // -12..+12 cm 刻度尺
            ctx.strokeStyle = Theme.Theme.secondary
            ctx.fillStyle = Theme.Theme.secondary
            ctx.font = "10px monospace"
            ctx.lineWidth = 1
            for (let cm = -12; cm <= 12; cm += 2) {
                const tx = cm * pxPerCm
                ctx.beginPath()
                ctx.moveTo(tx, 3)
                ctx.lineTo(tx, cm === 0 ? 12 : 8)
                ctx.stroke()
                if (cm % 4 === 0) ctx.fillText(String(cm), tx - 7, 22)
            }

            // 中心 O 与第 3 题三点标记 (+5 / 0 / -5)
            ctx.fillStyle = Theme.Theme.text
            ctx.fillText("O", -4, -22)
            if (root.showTriTargets) {
                ctx.fillStyle = Theme.Theme.warning
                for (const m of [-5, 5]) {
                    const mx = m * pxPerCm
                    ctx.fillRect(mx - 1, -12, 2, 10)
                    ctx.fillText((m > 0 ? "+" : "") + m, mx - 8, -16)
                }
            }

            // 目标球位虚线标记
            ctx.strokeStyle = Theme.Theme.accent
            ctx.lineWidth = 2
            ctx.beginPath()
            ctx.moveTo(tolX, -20)
            ctx.lineTo(tolX, 4)
            ctx.stroke()

            // 钢球
            const bx = root.actualCm * pxPerCm
            ctx.fillStyle = Theme.Theme.success
            ctx.beginPath()
            ctx.arc(bx, -9, 7, 0, Math.PI * 2)
            ctx.fill()
            ctx.restore()

            // 支点三角
            ctx.fillStyle = Theme.Theme.secondary
            ctx.beginPath()
            ctx.moveTo(cx, cy + 5)
            ctx.lineTo(cx - 8, cy + 20)
            ctx.lineTo(cx + 8, cy + 20)
            ctx.closePath()
            ctx.fill()

            // 左上角角度读数与可选图传覆盖提示
            ctx.fillStyle = Theme.Theme.secondary
            ctx.font = "11px monospace"
            ctx.fillText("目标 " + root.targetCm.toFixed(1) + " cm · 倾角 " + root.angleDeg.toFixed(1) + "°", 10, 16)
            if (root.visionOverlayText.length > 0) {
                ctx.fillStyle = Theme.Theme.warning
                ctx.font = "12px sans-serif"
                ctx.fillText(root.visionOverlayText, 12, height - 12)
            }
        }
    }
}
