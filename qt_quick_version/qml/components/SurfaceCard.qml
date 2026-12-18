import QtQuick
import QtQuick.Layouts
import "../theme" as Theme

Rectangle {
    id: root
    property string title: ""
    property int padding: Theme.Theme.spaceMd
    default property alias content: bodyColumn.data

    color: Theme.Theme.surface
    border.color: Theme.Theme.border
    border.width: 1
    radius: Theme.Theme.radiusCard
    implicitHeight: bodyColumn.implicitHeight + padding * 2

    ColumnLayout {
        id: bodyColumn
        anchors.fill: parent
        anchors.margins: root.padding
        spacing: Theme.Theme.spaceSm

        Text {
            visible: root.title.length > 0
            text: root.title
            color: Theme.Theme.text
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontSection
            font.weight: Font.DemiBold
            Layout.fillWidth: true
        }
    }
}
