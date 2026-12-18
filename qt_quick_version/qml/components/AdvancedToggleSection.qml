import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme

ColumnLayout {
    id: root
    property string title: "高级选项"
    property bool expanded: false
    default property alias content: innerColumn.data

    spacing: Theme.Theme.spaceSm

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm

        Text {
            text: root.title
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontText
            font.weight: Font.Medium
            Layout.fillWidth: true
        }

        Switch {
            id: toggle
            checked: root.expanded
            onToggled: root.expanded = checked
        }
    }

    ColumnLayout {
        id: innerColumn
        Layout.fillWidth: true
        visible: root.expanded
        spacing: Theme.Theme.spaceSm
    }
}
