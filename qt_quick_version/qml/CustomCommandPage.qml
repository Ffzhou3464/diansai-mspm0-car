import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "theme" as Theme
import "components" as Components

Item {
    id: root
    objectName: "customCommandPage"
    signal toastRequested(string msg)

    readonly property var summary: serialModel.motor.summary
    readonly property var controls: serialModel.motorControl.view
    readonly property int maxSteps: 16

    property bool resetOdomBeforeRun: false
    property int selectedIndex: -1

    ListModel { id: stepModel }

    function defaultStep(kind) {
        return {
            type: kind,
            distanceMm: 500,
            speedCms: kind === "ARC" ? 20 : 25,
            radiusMm: 300,
            deltaDeg: 90,
            maxRpm: 60,
            durationMs: 500,
            kp: 10.0,
            kd: 0.0,
            lostMs: 600,
            stopJunctions: 1,
            activeHigh: true,
            invertSteer: false,
            adaptive: true,
            trackMode: 0
        }
    }

    function addStep(kind) {
        if (stepModel.count >= root.maxSteps) {
            root.toastRequested("最多支持 " + root.maxSteps + " 步")
            return
        }
        stepModel.append(defaultStep(kind))
        selectedIndex = stepModel.count - 1
    }

    function serializeStep(item) {
        if (item.type === "MOVE") return { type: "MOVE", distanceMm: Math.round(item.distanceMm), speedCms: Math.round(item.speedCms) }
        if (item.type === "TURN") return { type: "TURN", deltaDeg: Number(item.deltaDeg), maxRpm: Math.round(item.maxRpm) }
        if (item.type === "ARC") return { type: "ARC", radiusMm: Math.round(item.radiusMm), deltaDeg: Number(item.deltaDeg), speedCms: Math.round(item.speedCms) }
        if (item.type === "WAIT") return { type: "WAIT", durationMs: Math.round(item.durationMs) }
        return {
            type: "TRACK", speedCms: Math.round(item.speedCms), kp: Number(item.kp), kd: Number(item.kd),
            activeHigh: Boolean(item.activeHigh), invertSteer: Boolean(item.invertSteer),
            adaptive: Boolean(item.adaptive), trackMode: Math.round(item.trackMode || 0),
            lostMs: Math.round(item.lostMs), stopJunctions: Math.round(item.stopJunctions)
        }
    }

    function exportStepsArray() {
        const list = []
        for (let i = 0; i < stepModel.count; ++i) list.push(serializeStep(stepModel.get(i)))
        return list
    }

    function applyImportedSteps(list) {
        if (!list || list.length === 0) return
        stepModel.clear()
        for (let i = 0; i < list.length && i < root.maxSteps; ++i) {
            const raw = list[i]
            const merged = defaultStep(raw.type || "WAIT")
            for (const k in raw) merged[k] = raw[k]
            stepModel.append(merged)
        }
        selectedIndex = stepModel.count > 0 ? 0 : -1
    }

    function stepLabel(kind) {
        if (kind === "MOVE") return "直线"
        if (kind === "TURN") return "旋转"
        if (kind === "ARC") return "圆弧"
        if (kind === "WAIT") return "停顿"
        if (kind === "TRACK") return "循迹"
        return kind
    }

    function stepSummary(item) {
        if (item.type === "MOVE") return item.distanceMm + " mm @ " + item.speedCms + " cm/s"
        if (item.type === "TURN") return item.deltaDeg + " deg @ " + item.maxRpm + " RPM"
        if (item.type === "ARC") return "R=" + item.radiusMm + " mm, " + item.deltaDeg + " deg @ " + item.speedCms + " cm/s"
        if (item.type === "WAIT") return item.durationMs + " ms"
        return item.speedCms + " cm/s, kp=" + item.kp + ", 路口=" + item.stopJunctions
    }

    function runSingleSelected() {
        if (selectedIndex < 0 || selectedIndex >= stepModel.count) return
        const s = serializeStep(stepModel.get(selectedIndex))
        if (s.type === "MOVE") serialModel.motorControl.startMoveDistance(s.distanceMm, s.speedCms, "")
        else if (s.type === "TURN") serialModel.motorControl.startTurnAngle(s.deltaDeg, s.maxRpm)
        else if (s.type === "ARC") serialModel.motorControl.startArc(s.radiusMm, s.deltaDeg, s.speedCms)
        else serialModel.motorControl.runSequence([s], root.resetOdomBeforeRun)
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 16
        spacing: 12

        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            Text {
                text: "自定义指令序列"
                color: Theme.Theme.text
                font.family: Theme.Theme.fontBody
                font.pixelSize: Theme.Theme.fontTitle
                font.weight: Font.DemiBold
            }
            Item { Layout.fillWidth: true }
            CheckBox {
                id: resetOdomCheck
                objectName: "customResetOdomCheck"
                text: "执行前里程归零"
                checked: root.resetOdomBeforeRun
                onToggled: root.resetOdomBeforeRun = checked
            }
            Components.ActionButton {
                objectName: "customSingleRunButton"
                text: "单步试跑"
                variant: "secondary"
                enabled: root.controls.canRunMotion && root.selectedIndex >= 0
                onClicked: root.runSingleSelected()
            }
            Components.ActionButton {
                objectName: "customRunAllButton"
                text: "顺序执行"
                variant: "primary"
                enabled: root.controls.canRunMotion && stepModel.count > 0
                onClicked: serialModel.motorControl.runSequence(root.exportStepsArray(), root.resetOdomBeforeRun)
            }
            Components.ActionButton {
                objectName: "customStopButton"
                text: "急停"
                variant: "danger"
                enabled: serialModel.connected
                onClicked: serialModel.motorControl.stop()
            }
        }

        Components.SurfaceCard {
            Layout.fillWidth: true
            RowLayout {
                width: parent.width
                spacing: 16
                Text {
                    objectName: "customSeqStatusText"
                    text: "序列状态：" + (root.summary.seqStateText || "待机")
                          + "  ·  " + (root.summary.seqProgressText || "等待组合任务")
                          + (root.summary.motionModeText ? "  ·  当前原语：" + root.summary.motionModeText : "")
                    color: Theme.Theme.text
                    font.family: Theme.Theme.fontMono
                    font.pixelSize: Theme.Theme.fontCaption
                }
                Item { Layout.fillWidth: true }
                Text {
                    text: "步骤 " + stepModel.count + " / " + root.maxSteps
                    color: Theme.Theme.secondary
                    font.family: Theme.Theme.fontMono
                    font.pixelSize: Theme.Theme.fontCaption
                }
            }
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            Text { text: "添加指令："; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
            Components.ActionButton { objectName: "addMoveBtn"; text: "直线 MOVE"; variant: "secondary"; onClicked: root.addStep("MOVE") }
            Components.ActionButton { objectName: "addTurnBtn"; text: "旋转 TURN"; variant: "secondary"; onClicked: root.addStep("TURN") }
            Components.ActionButton { objectName: "addArcBtn"; text: "圆弧 ARC"; variant: "secondary"; onClicked: root.addStep("ARC") }
            Components.ActionButton { objectName: "addWaitBtn"; text: "停顿 WAIT"; variant: "secondary"; onClicked: root.addStep("WAIT") }
            Components.ActionButton { objectName: "addTrackBtn"; text: "循迹 TRACK"; variant: "secondary"; onClicked: root.addStep("TRACK") }
            Item { Layout.fillWidth: true }
            Components.ActionButton {
                objectName: "clearStepsBtn"; text: "清空"; variant: "ghost"
                enabled: stepModel.count > 0
                onClicked: { stepModel.clear(); root.selectedIndex = -1 }
            }
        }

        RowLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 12

            Components.SurfaceCard {
                Layout.fillWidth: true
                Layout.fillHeight: true
                ListView {
                    id: stepList
                    objectName: "customStepList"
                    anchors.fill: parent
                    model: stepModel
                    clip: true
                    spacing: 6
                    delegate: Rectangle {
                        required property int index
                        required property string type
                        width: stepList.width
                        height: 40
                        radius: Theme.Theme.radiusSmall
                        color: root.selectedIndex === index ? Theme.Theme.surfaceHover : Theme.Theme.surface
                        border.width: 1
                        border.color: root.selectedIndex === index ? Theme.Theme.accent : Theme.Theme.border

                        MouseArea { anchors.fill: parent; onClicked: root.selectedIndex = index }

                        RowLayout {
                            anchors.fill: parent
                            anchors.leftMargin: 10
                            anchors.rightMargin: 6
                            spacing: 8
                            Text {
                                text: (index + 1) + ". " + root.stepLabel(type)
                                color: Theme.Theme.text
                                font.family: Theme.Theme.fontBody
                                font.pixelSize: Theme.Theme.fontCaption
                                font.weight: Font.DemiBold
                            }
                            Text {
                                Layout.fillWidth: true
                                text: root.stepSummary(stepModel.get(index))
                                color: Theme.Theme.secondary
                                font.family: Theme.Theme.fontMono
                                font.pixelSize: Theme.Theme.fontCaption
                                elide: Text.ElideRight
                            }
                            Components.ActionButton {
                                text: "上移"; variant: "ghost"; implicitWidth: 44
                                enabled: index > 0
                                onClicked: { stepModel.move(index, index - 1, 1); root.selectedIndex = index - 1 }
                            }
                            Components.ActionButton {
                                text: "下移"; variant: "ghost"; implicitWidth: 44
                                enabled: index < stepModel.count - 1
                                onClicked: { stepModel.move(index, index + 1, 1); root.selectedIndex = index + 1 }
                            }
                            Components.ActionButton {
                                text: "删除"; variant: "ghost"; implicitWidth: 44
                                onClicked: {
                                    stepModel.remove(index)
                                    if (root.selectedIndex >= stepModel.count) root.selectedIndex = stepModel.count - 1
                                }
                            }
                        }
                    }
                }
            }

            CustomCommandEditor {
                id: editorCard
                Layout.preferredWidth: 300
                Layout.fillHeight: true
                stepModel: stepModel
                selectedIndex: root.selectedIndex
                onExportRequested: {
                    const text = serialModel.motorControl.exportCustomSequenceJson(root.exportStepsArray())
                    if (text) editorCard.presetJsonText = text
                }
                onImportRequested: function(rawText) {
                    const list = serialModel.motorControl.importCustomSequenceJson(rawText)
                    if (list && list.length > 0) root.applyImportedSteps(list)
                }
            }
        }
    }
}
