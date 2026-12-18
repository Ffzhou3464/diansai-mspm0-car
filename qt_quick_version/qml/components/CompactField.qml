import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme

RowLayout {
    id: root
    property string label: ""
    property alias text: input.text
    property alias placeholderText: input.placeholderText
    property alias validator: input.validator
    property alias readOnly: input.readOnly
    property int fieldWidth: 84

    signal accepted()
    signal textEdited()

    spacing: Theme.Theme.spaceSm
    implicitHeight: Theme.Theme.controlHeight

    Text {
        visible: root.label.length > 0
        text: root.label
        color: Theme.Theme.secondary
        font.family: Theme.Theme.fontBody
        font.pixelSize: Theme.Theme.fontText
        Layout.alignment: Qt.AlignVCenter
    }

    TextField {
        id: input
        Layout.preferredWidth: root.fieldWidth
        Layout.preferredHeight: Theme.Theme.controlHeight
        font.family: Theme.Theme.fontMono
        font.pixelSize: Theme.Theme.fontText
        color: Theme.Theme.text
        verticalAlignment: Text.AlignVCenter
        leftPadding: 8
        rightPadding: 8
        selectByMouse: true
        onAccepted: root.accepted()
        onTextEdited: root.textEdited()

        background: Rectangle {
            radius: Theme.Theme.radiusSmall
            color: input.readOnly ? Theme.Theme.raised : Theme.Theme.surface
            border.width: input.activeFocus ? 1.5 : 1
            border.color: input.activeFocus ? Theme.Theme.accent : Theme.Theme.border
        }
    }
}
