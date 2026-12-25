import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

ColumnLayout {
    id: root
    property var controls: serialModel.motorControl.view
    property bool advancedOpen: false

    function syncFromBoard() {
        const pid = root.controls.pid
        if (pid && pid.length >= 3) {
            if (!kpField.activeFocus) kpField.text = (Number(pid[0]) / 1000.0).toFixed(3)
            if (!kiField.activeFocus) kiField.text = (Number(pid[1]) / 1000.0).toFixed(3)
        }
        const ff = root.controls.feedforward
        if (ff && ff.length >= 2) {
            if (!ffAField.activeFocus) ffAField.text = (Number(ff[0]) / 1000.0).toFixed(2)
            if (!ffBField.activeFocus) ffBField.text = (Number(ff[1]) / 1000.0).toFixed(2)
        }
        const dz = root.controls.deadzone
        if (dz && dz.length >= 4) {
            if (!dzAField.activeFocus) dzAField.text = String(dz[0])
            if (!dzBField.activeFocus) dzBField.text = String(dz[2])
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
            id: kpField
            objectName: "tuningKpField"
            label: "Kp"
            text: "0.800"
            fieldWidth: 96
            validator: DoubleValidator { bottom: 0; top: 20; decimals: 3 }
        }
        Item { Layout.fillWidth: true }
        Components.CompactField {
            id: kiField
            objectName: "tuningKiField"
            label: "Ki"
            text: "4.500"
            fieldWidth: 96
            validator: DoubleValidator { bottom: 0; top: 50; decimals: 3 }
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.CompactField {
            id: ffAField
            objectName: "tuningFfAField"
            label: "前馈 A"
            text: "2.80"
            fieldWidth: 82
            validator: DoubleValidator { bottom: 0.3; top: 8.0; decimals: 2 }
        }
        Item { Layout.fillWidth: true }
        Components.CompactField {
            id: ffBField
            objectName: "tuningFfBField"
            label: "前馈 B"
            text: "2.80"
            fieldWidth: 82
            validator: DoubleValidator { bottom: 0.3; top: 8.0; decimals: 2 }
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.CompactField {
            id: dzAField
            objectName: "tuningDzAField"
            label: "死区 A"
            text: "50"
            fieldWidth: 82
            validator: IntValidator { bottom: 0; top: 999 }
        }
        Item { Layout.fillWidth: true }
        Components.CompactField {
            id: dzBField
            objectName: "tuningDzBField"
            label: "死区 B"
            text: "50"
            fieldWidth: 82
            validator: IntValidator { bottom: 0; top: 999 }
        }
    }

    Components.ActionButton {
        objectName: "tuningApplyAndSaveButton"
        Layout.fillWidth: true
        text: "应用并保存"
        variant: "primary"
        enabled: root.controls.canEdit
        onClicked: {
            const dzA = Number(dzAField.text || 50)
            const dzB = Number(dzBField.text || 50)
            const boardDz = root.controls.deadzone
            const dzARev = (boardDz && boardDz.length >= 4) ? Number(boardDz[1]) : dzA
            const dzBRev = (boardDz && boardDz.length >= 4) ? Number(boardDz[3]) : dzB
            serialModel.motorControl.applyAllAndSave(
                Number(kpField.text || 0.8),
                Number(kiField.text || 4.5),
                Number(advancedSection.kdValue || 0.0),
                Number(advancedSection.dutyLimitValue || 800),
                Number(advancedSection.speedLimitValue || 75),
                Number(ffAField.text || 2.8),
                Number(ffBField.text || 2.8),
                dzA, dzARev, dzB, dzBRev
            )
        }
    }

    Rectangle {
        Layout.fillWidth: true
        height: 1
        color: Theme.Theme.border
    }

    Components.AdvancedToggleSection {
        id: advancedToggle
        objectName: "tuningAdvancedToggle"
        Layout.fillWidth: true
        title: "高级选项"
        expanded: root.advancedOpen
        onExpandedChanged: root.advancedOpen = expanded

        MotorAdvancedSection {
            id: advancedSection
            Layout.fillWidth: true
            controls: root.controls
        }
    }

    Item { Layout.fillHeight: true }
}
