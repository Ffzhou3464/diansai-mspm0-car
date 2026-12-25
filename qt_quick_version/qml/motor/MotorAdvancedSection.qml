import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme
import "../components" as Components

ColumnLayout {
    id: root
    property var controls: serialModel.motorControl.view
    property alias kdValue: kdField.text
    property alias dutyLimitValue: dutyField.text
    property alias speedLimitValue: speedField.text

    function syncFromBoard() {
        const pid = root.controls.pid
        if (pid && pid.length >= 5) {
            if (!kdField.activeFocus) kdField.text = (Number(pid[2]) / 1000.0).toFixed(3)
            if (!dutyField.activeFocus) dutyField.text = String(pid[3])
            if (!speedField.activeFocus) {
                const cmPerS = (Number(pid[4]) / 100.0) * (Math.PI * 65.0 / 600.0)
                if (isFinite(cmPerS) && cmPerS > 0) speedField.text = cmPerS.toFixed(0)
            }
        }
        const enc = root.controls.encoder
        if (enc && enc.length >= 4) {
            if (!cprField.activeFocus) cprField.text = String(enc[0])
            invertACheck.checked = Boolean(enc[2])
            invertBCheck.checked = Boolean(enc[3])
        }
    }

    Component.onCompleted: root.syncFromBoard()
    Connections {
        target: serialModel.motorControl
        function onChanged() { root.syncFromBoard() }
    }

    spacing: Theme.Theme.spaceSm

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.CompactField {
            id: kdField
            objectName: "advKdField"
            label: "Kd"
            text: "0.000"
            fieldWidth: 82
            validator: DoubleValidator { bottom: 0; top: 1; decimals: 3 }
        }
        Item { Layout.fillWidth: true }
        Components.CompactField {
            id: dutyField
            objectName: "advDutyLimitField"
            label: "PWM 上限"
            text: "800"
            fieldWidth: 72
            validator: IntValidator { bottom: 1; top: 1000 }
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.CompactField {
            id: speedField
            objectName: "advSpeedLimitField"
            label: "速度上限"
            text: "75"
            fieldWidth: 72
            validator: IntValidator { bottom: 4; top: 223 }
        }
        Item { Layout.fillWidth: true }
        Components.CompactField {
            id: cprField
            objectName: "advCprField"
            label: "CPR"
            text: "1768"
            fieldWidth: 72
            validator: IntValidator { bottom: 100; top: 10000 }
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.CompactField {
            id: baseDeltaField
            objectName: "advBaseDeltaField"
            label: "基准"
            text: "40"
            fieldWidth: 64
            validator: IntValidator { bottom: 10; top: 600 }
        }
        Components.CompactField {
            id: stepDeltaField
            objectName: "advStepDeltaField"
            label: "阶跃"
            text: "160"
            fieldWidth: 64
            validator: IntValidator { bottom: 40; top: 600 }
        }
        Item { Layout.fillWidth: true }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        CheckBox {
            id: invertACheck
            objectName: "advInvertACheck"
            text: "A 反向"
        }
        CheckBox {
            id: invertBCheck
            objectName: "advInvertBCheck"
            text: "B 反向"
        }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            objectName: "advSaveEncoderButton"
            text: "写编码器"
            variant: "ghost"
            enabled: root.controls.canEdit
            onClicked: serialModel.motorControl.setEncoder(
                String(cprField.text || "1768"),
                String(cprField.text || "1768"),
                invertACheck.checked,
                invertBCheck.checked,
                false
            )
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: 6
        Components.ActionButton {
            objectName: "advProbeDzButton"
            Layout.fillWidth: true
            text: "测死区"
            variant: "secondary"
            enabled: root.controls.canEdit
            onClicked: serialModel.motorControl.probeDeadzone()
        }
        Components.ActionButton {
            objectName: "advProbeTurnButton"
            Layout.fillWidth: true
            text: "测转向"
            variant: "secondary"
            enabled: root.controls.canEdit
            onClicked: serialModel.motorControl.probeTurnDirection()
        }
        Components.ActionButton {
            objectName: "advStepIdButton"
            Layout.fillWidth: true
            text: "STEPID"
            variant: "secondary"
            enabled: root.controls.canEdit
            onClicked: serialModel.motorControl.startStepId(Number(baseDeltaField.text || 40), Number(stepDeltaField.text || 160))
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: 6
        Components.ActionButton {
            objectName: "advReadBoardButton"
            Layout.fillWidth: true
            text: "读取板端"
            variant: "ghost"
            enabled: root.controls.canQuery
            onClicked: serialModel.motorControl.query()
        }
        Components.ActionButton {
            objectName: "advRestoreLocalButton"
            Layout.fillWidth: true
            text: "恢复本机"
            variant: "ghost"
            enabled: root.controls.canEdit
            onClicked: serialModel.motorControl.restore("")
        }
    }
}
