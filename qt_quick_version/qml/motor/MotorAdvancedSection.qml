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
        }
        Item { Layout.fillWidth: true }
        Components.CompactField {
            id: dutyField
            objectName: "advDutyLimitField"
            label: "PWM 上限"
            text: "600"
            fieldWidth: 72
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.CompactField {
            id: speedField
            objectName: "advSpeedLimitField"
            label: "速度上限"
            text: "40"
            fieldWidth: 72
        }
        Item { Layout.fillWidth: true }
        Components.CompactField {
            id: cprField
            objectName: "advCprField"
            label: "CPR"
            text: "1768"
            fieldWidth: 72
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
        }
        Components.CompactField {
            id: stepDeltaField
            objectName: "advStepDeltaField"
            label: "阶跃"
            text: "160"
            fieldWidth: 64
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
                Number(cprField.text || 1768),
                Number(cprField.text || 1768),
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
