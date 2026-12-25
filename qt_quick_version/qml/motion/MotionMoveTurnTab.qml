import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

RowLayout {
    id: root
    property var summary: serialModel.motor.summary
    property var controls: serialModel.motorControl.view

    function startMove(distanceCm, speedCms, targetYawText) {
        const distanceMm = Number(distanceCm) * 10
        const speed = Number(speedCms)
        if (!isFinite(distanceMm) || Math.abs(distanceMm - Math.round(distanceMm)) > 0.001
                || !isFinite(speed) || Math.floor(speed) !== speed) {
            serialModel.motorControl.bad_input("定距距离须为 0.1 cm 精度且速度为整数 cm/s")
            return
        }
        const yawStr = targetYawText === undefined ? "" : String(targetYawText).trim()
        if (yawStr.length > 0) {
            serialModel.motorControl.startMoveDistance(Math.round(distanceMm), speed, yawStr)
        } else {
            serialModel.motorControl.startMoveDistance(Math.round(distanceMm), speed)
        }
    }

    function startTurn(degrees, rpm) {
        serialModel.motorControl.startTurnAngle(Number(degrees), Number(rpm))
    }

    spacing: Theme.Theme.spaceMd

    // 左卡：定距移动 (MOVE)
    Components.SurfaceCard {
        Layout.fillWidth: true
        Layout.alignment: Qt.AlignTop
        title: "IMU 航向矫正直线 · MOVE"

        RowLayout {
            Layout.fillWidth: true
            spacing: Theme.Theme.spaceSm
            Components.CompactField {
                id: moveDistanceInput
                objectName: "moveDistanceInput"
                label: "距离 (cm)"
                text: String(serialModel.uiSettings.moveDistance || "20")
                fieldWidth: 80
                validator: DoubleValidator { bottom: -500; top: 500; decimals: 1 }
                onTextEdited: serialModel.saveUiSetting("moveDistance", text)
                onAccepted: startMoveBtn.clicked()
            }
            Components.CompactField {
                id: moveSpeedInput
                objectName: "moveSpeedInput"
                label: "速度 (cm/s)"
                text: String(serialModel.uiSettings.moveSpeed || "5")
                fieldWidth: 64
                validator: IntValidator { bottom: 5; top: 120 }
                onTextEdited: serialModel.saveUiSetting("moveSpeed", text)
                onAccepted: startMoveBtn.clicked()
            }
            Components.CompactField {
                id: moveTargetYawInput
                objectName: "moveTargetYawInput"
                label: "目标航向 (°)"
                text: ""
                placeholderText: "沿当前"
                fieldWidth: 70
                validator: DoubleValidator { bottom: -360; top: 360; decimals: 2 }
                onAccepted: startMoveBtn.clicked()
            }
            Item { Layout.fillWidth: true }
            Components.ActionButton {
                id: startMoveBtn
                objectName: "startMoveButton"
                text: "开始定距直行"
                variant: "primary"
                enabled: root.controls.canRunMotion
                onClicked: root.startMove(moveDistanceInput.text, moveSpeedInput.text, moveTargetYawInput.text)
            }
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: Theme.Theme.spaceSm
            Components.ActionButton {
                objectName: "movePreset50Button"
                text: "+50 cm"
                variant: "secondary"
                enabled: root.controls.canRunMotion
                onClicked: root.startMove(50, 20)
            }
            Components.ActionButton {
                objectName: "movePreset100Button"
                text: "+100 cm"
                variant: "secondary"
                enabled: root.controls.canRunMotion
                onClicked: root.startMove(100, 20)
            }
            Components.ActionButton {
                objectName: "movePresetBack30Button"
                text: "-30 cm"
                variant: "secondary"
                enabled: root.controls.canRunMotion
                onClicked: root.startMove(-30, 20)
            }
            Item { Layout.fillWidth: true }
        }

        Rectangle { Layout.fillWidth: true; height: 1; color: Theme.Theme.border }

        Text {
            Layout.fillWidth: true
            text: (serialModel.motor.summary.headingState || "待机") + " · " + (serialModel.motor.summary.headingAdjustmentText || "航向纠偏待命")
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontCaption
        }

        Text {
            Layout.fillWidth: true
            text: root.summary.motionMode === 1
                  ? ("进度 " + root.summary.motionProgressText + " · 剩余 " + root.summary.motionErrorText)
                  : "进度 — · 剩余 —"
            color: Theme.Theme.accent
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
        }

        Text {
            objectName: "lastMoveReviewText"
            Layout.fillWidth: true
            text: (root.summary.lastMoveReview && root.summary.lastMoveReview.valid)
                  ? ("上次复盘：" + root.summary.lastMoveReview.stateText
                     + " · 距残差 " + root.summary.lastMoveReview.distErrorMm + " mm"
                     + " · 最大侧偏 " + root.summary.lastMoveReview.maxCteMm + " mm"
                     + " · 航向残差 " + root.summary.lastMoveReview.yawErrorDeg + "°"
                     + (root.summary.lastMoveReview.imuValid === false ? "（无有效 IMU）" : ""))
                  : "上次复盘：待执行"
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
        }
    }

    // 右卡：原地转向 (TURN)
    Components.SurfaceCard {
        Layout.fillWidth: true
        Layout.alignment: Qt.AlignTop
        title: "IMU 定角转向 · TURN"

        RowLayout {
            Layout.fillWidth: true
            spacing: Theme.Theme.spaceSm
            Components.CompactField {
                id: turnAngleInput
                objectName: "turnAngleInput"
                label: "角度 (°)"
                text: String(serialModel.uiSettings.turnAngle || "90")
                fieldWidth: 78
                validator: DoubleValidator { bottom: -360; top: 360; decimals: 2 }
                onTextEdited: serialModel.saveUiSetting("turnAngle", text)
                onAccepted: startTurnBtn.clicked()
            }
            Components.CompactField {
                id: turnRpmInput
                objectName: "turnRpmInput"
                label: "上限 (RPM)"
                text: String(serialModel.uiSettings.turnRpm || "18")
                fieldWidth: 68
                validator: IntValidator { bottom: 10; top: 150 }
                onTextEdited: serialModel.saveUiSetting("turnRpm", text)
                onAccepted: startTurnBtn.clicked()
            }
            Item { Layout.fillWidth: true }
            Components.ActionButton {
                id: startTurnBtn
                objectName: "startTurnButton"
                text: "开始定角转向"
                variant: "primary"
                enabled: root.controls.canRunMotion && root.summary.odomValid
                onClicked: root.startTurn(turnAngleInput.text, turnRpmInput.text)
            }
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: Theme.Theme.spaceSm
            Components.ActionButton {
                objectName: "turnLeft90Button"
                text: "左转 90°"
                variant: "secondary"
                enabled: root.controls.canRunMotion && root.summary.odomValid
                onClicked: root.startTurn(90, 35)
            }
            Components.ActionButton {
                objectName: "turnRight90Button"
                text: "右转 90°"
                variant: "secondary"
                enabled: root.controls.canRunMotion && root.summary.odomValid
                onClicked: root.startTurn(-90, 35)
            }
            Components.ActionButton {
                objectName: "turn180Button"
                text: "掉头 180°"
                variant: "secondary"
                enabled: root.controls.canRunMotion && root.summary.odomValid
                onClicked: root.startTurn(180, 35)
            }
            Item { Layout.fillWidth: true }
        }

        Rectangle { Layout.fillWidth: true; height: 1; color: Theme.Theme.border }

        Text {
            Layout.fillWidth: true
            text: "转向极性：" + (root.summary.turnProbeHeadingInvertText || "未知") + " · " + (root.summary.turnProbeStateText || "未探测")
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontCaption
        }

        Text {
            Layout.fillWidth: true
            text: root.summary.motionMode === 2 ? ("角度误差 " + root.summary.motionErrorText) : "角度误差 —"
            color: Theme.Theme.accent
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
        }
    }
}
