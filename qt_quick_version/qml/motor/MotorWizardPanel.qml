import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme
import "../components" as Components

ColumnLayout {
    id: root
    property var summary: serialModel.motor.summary
    property var controls: serialModel.motorControl.view

    spacing: Theme.Theme.spaceSm

    RowLayout {
        Layout.fillWidth: true
        spacing: 4
        Repeater {
            model: ["1 死区", "2 转向", "3 辨识", "4 保存"]
            delegate: Rectangle {
                required property int index
                required property string modelData
                readonly property int stepNum: index + 1
                readonly property bool active: serialModel.motorControl.wizardStep === stepNum
                readonly property bool done: serialModel.motorControl.wizardStep > stepNum || serialModel.motorControl.wizardState === "done"

                Layout.fillWidth: true
                height: 24
                radius: 4
                color: active ? Theme.Theme.accentSoft : (done ? Theme.Theme.successSoft : Theme.Theme.raised)
                border.width: 1
                border.color: active ? Theme.Theme.accent : (done ? Theme.Theme.success : Theme.Theme.border)

                Text {
                    anchors.centerIn: parent
                    text: modelData
                    font.family: Theme.Theme.fontBody
                    font.pixelSize: Theme.Theme.fontCaption
                    font.weight: active ? Font.DemiBold : Font.Normal
                    color: active ? Theme.Theme.accent : (done ? Theme.Theme.success : Theme.Theme.secondary)
                }
            }
        }
    }

    RowLayout {
        Layout.fillWidth: true
        Text {
            text: "小场地防撞（STEPID 前暂停）"
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontText
            Layout.fillWidth: true
        }
        Switch {
            id: pauseSwitch
            objectName: "wizardPauseSwitch"
            checked: true
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm

        Components.ActionButton {
            objectName: "wizardPrimaryButton"
            Layout.fillWidth: true
            variant: "primary"
            text: {
                if (serialModel.motorControl.wizardState === "paused") return "继续辨识"
                if (serialModel.motorControl.wizardState === "done" && root.summary.pidTuneReady)
                    return Boolean(root.summary.pidTuneApplicable) ? "应用并保存" : "重新标定"
                return "开始标定"
            }
            enabled: root.controls.canEdit && serialModel.motorControl.wizardState !== "running"
            onClicked: {
                if (serialModel.motorControl.wizardState === "paused") {
                    serialModel.motorControl.continueCalibrationWizard()
                } else if (serialModel.motorControl.wizardState === "done" && root.summary.pidTuneReady && Boolean(root.summary.pidTuneApplicable)) {
                    const rec = root.summary.pidTuneRecommendation
                    const models = root.summary.stepIdModels || {}
                    const mA = models.a || {}
                    const mB = models.b || {}
                    const ffA = mA.kv > 0 ? Number(mA.kv) : 2.8
                    const ffB = mB.kv > 0 ? Number(mB.kv) : 2.8
                    const boardPid = root.controls.pid || []
                    const dutyLim = boardPid.length >= 4 && Number(boardPid[3]) > 0 ? Number(boardPid[3]) : 800.0
                    const speedLim = boardPid.length >= 5 && Number(boardPid[4]) > 0
                        ? (Number(boardPid[4]) / 100.0) * (Math.PI * 65.0 / 600.0)
                        : 75.0
                    serialModel.motorControl.applyAllAndSave(
                        Number(rec.kp), Number(rec.ki), Number(rec.kd),
                        dutyLim, speedLim, ffA, ffB
                    )
                } else {
                    serialModel.motorControl.startMotorCalibrationWizard(pauseSwitch.checked, 40, 160)
                }
            }
        }

        Components.ActionButton {
            objectName: "wizardCancelButton"
            text: "取消"
            variant: "ghost"
            enabled: serialModel.motorControl.wizardState === "running" || serialModel.motorControl.wizardState === "paused"
            onClicked: serialModel.motorControl.cancelCalibrationWizard()
        }
    }

    Text {
        Layout.fillWidth: true
        visible: serialModel.motorControl.wizardMessage.length > 0
        text: serialModel.motorControl.wizardMessage
        color: serialModel.motorControl.wizardState === "failed" ? Theme.Theme.error : Theme.Theme.secondary
        font.family: Theme.Theme.fontBody
        font.pixelSize: Theme.Theme.fontCaption
        wrapMode: Text.WordWrap
    }

    Rectangle {
        Layout.fillWidth: true
        implicitHeight: fitCol.implicitHeight + 16
        color: Theme.Theme.raised
        radius: Theme.Theme.radiusSmall
        border.width: 1
        border.color: Theme.Theme.border

        ColumnLayout {
            id: fitCol
            anchors.fill: parent
            anchors.margins: 8
            spacing: 4
            Text {
                text: {
                    const models = root.summary.stepIdModels || {}
                    const mA = models.a
                    return mA && mA.r2 !== undefined
                        ? ("左轮 R²=" + Number(mA.r2).toFixed(3) + "  Kv=" + Number(mA.kv).toFixed(2)
                           + "  摩擦=" + Number(mA.coulomb || 0).toFixed(1) + "‰ ("
                           + Math.round(Number(mA.coulomb_ratio || 0) * 100) + "% 仅诊断参考/未下发)")
                        : "左轮：等待辨识"
                }
                color: Theme.Theme.text
                font.family: Theme.Theme.fontMono
                font.pixelSize: Theme.Theme.fontCaption
            }
            Text {
                text: {
                    const models = root.summary.stepIdModels || {}
                    const mB = models.b
                    return mB && mB.r2 !== undefined
                        ? ("右轮 R²=" + Number(mB.r2).toFixed(3) + "  Kv=" + Number(mB.kv).toFixed(2)
                           + "  摩擦=" + Number(mB.coulomb || 0).toFixed(1) + "‰ ("
                           + Math.round(Number(mB.coulomb_ratio || 0) * 100) + "% 仅诊断参考/未下发)")
                        : "右轮：等待辨识"
                }
                color: Theme.Theme.text
                font.family: Theme.Theme.fontMono
                font.pixelSize: Theme.Theme.fontCaption
            }
            Text {
                text: {
                    const rec = root.summary.pidTuneRecommendation
                    return root.summary.pidTuneReady && rec
                        ? ("均衡推荐 Kp=" + Number(rec.kp).toFixed(3) + "  Ki=" + Number(rec.ki).toFixed(3))
                        : "推荐 PID：--"
                }
                color: Theme.Theme.accent
                font.family: Theme.Theme.fontMono
                font.pixelSize: Theme.Theme.fontCaption
                font.weight: Font.DemiBold
            }
            Text {
                visible: (root.summary.stepIdResultText || "").length > 0 && !root.summary.pidTuneReady
                text: root.summary.stepIdResultText || ""
                color: Theme.Theme.error
                font.family: Theme.Theme.fontBody
                font.pixelSize: Theme.Theme.fontCaption
                wrapMode: Text.WordWrap
                Layout.fillWidth: true
            }
            Text {
                visible: root.summary.pidTuneReady && !root.summary.pidTuneApplicable && (root.summary.pidTuneRejectText || "").length > 0
                text: "不可应用：" + (root.summary.pidTuneRejectText || "")
                color: Theme.Theme.error
                font.family: Theme.Theme.fontBody
                font.pixelSize: Theme.Theme.fontCaption
                wrapMode: Text.WordWrap
                Layout.fillWidth: true
            }
        }
    }

    Text {
        visible: (root.summary.closedLoopHistory || []).length > 0
        text: {
            const entry = (root.summary.closedLoopHistory || [])[0]
            if (!entry) return ""
            return "最近闭环阶跃：" + (entry.channel || "") + " " + (entry.diagnosis || "")
                   + " · 上升 " + (entry.riseText || "—") + " · 调节 " + (entry.settlingText || "—")
        }
        color: Theme.Theme.secondary
        font.family: Theme.Theme.fontBody
        font.pixelSize: Theme.Theme.fontCaption
        wrapMode: Text.WordWrap
        Layout.fillWidth: true
    }

    Item { Layout.fillHeight: true }
}
