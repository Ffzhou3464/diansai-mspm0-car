import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

ColumnLayout {
    id: root
    property var summary: serialModel.motor.summary
    property var controls: serialModel.motorControl.view
    property var grayscale: serialModel.grayscale.snapshot
    property var trackStepProvider: null
    property var customSteps: []

    function startSequence(turnDegrees, waitMs) {
        const trackStep = root.trackStepProvider ? root.trackStepProvider() : {
            type: "TRACK", speedCms: 25, kp: 12.0, kd: 1.0,
            activeHigh: serialModel.grayscale.activeHigh, invertSteer: false,
            adaptive: false, lostMs: 600, stopJunctions: 1
        }
        const steps = [trackStep]
        if (waitMs > 0)
            steps.push({ type: "WAIT", durationMs: waitMs })
        else
            steps.push({ type: "MOVE", distanceMm: 100, speedCms: 20 })
        steps.push({ type: "TURN", deltaDeg: turnDegrees, maxRpm: 35 })
        steps.push(trackStep)
        serialModel.motorControl.runSequence(steps)
    }

    function appendStep(step) {
        if (root.customSteps.length >= 8) {
            serialModel.motorControl.bad_input("自定义序列最多 8 步")
            return
        }
        const next = root.customSteps.slice()
        next.push(step)
        root.customSteps = next
    }

    function formatStepsPreview() {
        if (root.customSteps.length === 0) return "尚未添加步骤（最多 8 步）"
        const parts = []
        for (let i = 0; i < root.customSteps.length; ++i) {
            const s = root.customSteps[i]
            if (s.type === "MOVE") parts.push("直行 " + (s.distanceMm / 10).toFixed(0) + "cm")
            else if (s.type === "TURN") parts.push((s.deltaDeg > 0 ? "左转 " : "右转 ") + Math.abs(s.deltaDeg) + "°")
            else if (s.type === "WAIT") parts.push("等待 " + s.durationMs + "ms")
            else if (s.type === "TRACK") parts.push("循迹 " + s.speedCms + "cm/s")
            else parts.push(String(s.type))
        }
        return "步骤预览：" + parts.join(" → ")
    }

    spacing: Theme.Theme.spaceMd

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Text {
            text: "组合任务序列 · " + (root.summary.seqStateText || "空闲")
            color: Theme.Theme.text
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontSection
            font.weight: Font.DemiBold
        }
        Item { Layout.fillWidth: true }
        Text {
            objectName: "motionSequenceProgressText"
            text: root.summary.seqProgressText || "0 / 0"
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.ActionButton {
            objectName: "sequenceLeftPresetButton"
            text: "循迹 → 前进 10 cm → 左转 → 循迹停车"
            variant: "secondary"
            enabled: root.controls.canRunMotion && root.grayscale.status === "live" && root.summary.odomValid
            onClicked: root.startSequence(90, 0)
        }
        Components.ActionButton {
            objectName: "sequenceRightPresetButton"
            text: "循迹 → 前进 10 cm → 右转 → 循迹停车"
            variant: "secondary"
            enabled: root.controls.canRunMotion && root.grayscale.status === "live" && root.summary.odomValid
            onClicked: root.startSequence(-90, 0)
        }
        Components.ActionButton {
            objectName: "sequenceReturnPresetButton"
            text: "循迹 → 停顿 300 ms → 掉头 → 循迹回程"
            variant: "secondary"
            enabled: root.controls.canRunMotion && root.grayscale.status === "live" && root.summary.odomValid
            onClicked: root.startSequence(180, 300)
        }
        Item { Layout.fillWidth: true }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.ActionButton {
            objectName: "sequenceAddStepButton"
            text: "直行 20cm"
            variant: "ghost"
            enabled: root.customSteps.length < 8
            onClicked: root.appendStep({ type: "MOVE", distanceMm: 200, speedCms: 20 })
        }
        Components.ActionButton {
            objectName: "sequenceAddTrackButton"
            text: "追加循迹"
            variant: "ghost"
            enabled: root.customSteps.length < 8
            onClicked: {
                const trackStep = root.trackStepProvider ? root.trackStepProvider() : {
                    type: "TRACK", speedCms: 25, kp: 12.0, kd: 1.0,
                    activeHigh: serialModel.grayscale.activeHigh, invertSteer: false,
                    adaptive: false, trackMode: 0, cornerAdvanceMm: 70, lostMs: 600, stopJunctions: 1
                }
                root.appendStep(trackStep)
            }
        }
        Components.ActionButton {
            objectName: "sequenceAddLeftTurnButton"
            text: "左转 90°"
            variant: "ghost"
            enabled: root.customSteps.length < 8
            onClicked: root.appendStep({ type: "TURN", deltaDeg: 90, maxRpm: 35 })
        }
        Components.ActionButton {
            objectName: "sequenceAddRightTurnButton"
            text: "右转 90°"
            variant: "ghost"
            enabled: root.customSteps.length < 8
            onClicked: root.appendStep({ type: "TURN", deltaDeg: -90, maxRpm: 35 })
        }
        Components.ActionButton {
            objectName: "sequenceAddWaitButton"
            text: "等待 300ms"
            variant: "ghost"
            enabled: root.customSteps.length < 8
            onClicked: root.appendStep({ type: "WAIT", durationMs: 300 })
        }
        Components.ActionButton {
            objectName: "sequenceClearButton"
            text: "清空"
            variant: "ghost"
            onClicked: root.customSteps = []
        }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            objectName: "sequenceStartCustomButton"
            text: "启动序列 (" + root.customSteps.length + "/8)"
            variant: "primary"
            enabled: root.controls.canRunMotion && root.customSteps.length > 0
            onClicked: serialModel.motorControl.runSequence(root.customSteps)
        }
    }

    Text {
        objectName: "sequencePreviewText"
        Layout.fillWidth: true
        text: root.formatStepsPreview()
        color: Theme.Theme.secondary
        font.family: Theme.Theme.fontMono
        font.pixelSize: Theme.Theme.fontCaption
        elide: Text.ElideRight
    }

    Text {
        Layout.fillWidth: true
        text: (root.summary.seqState === 3 || root.summary.seqState === 4)
              ? ("异常原因：" + (root.summary.seqReasonText || ""))
              : "每段循迹均使用当前速度、PD 与极性设置；运行中可按空格或 F12 急停。"
        color: (root.summary.seqState === 3 || root.summary.seqState === 4) ? Theme.Theme.error : Theme.Theme.secondary
        font.family: Theme.Theme.fontBody
        font.pixelSize: Theme.Theme.fontCaption
    }

    Item { Layout.fillHeight: true }
}
