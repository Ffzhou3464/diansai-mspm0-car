import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme

Rectangle {
    id: root
    property var items: []
    property int currentIndex: 0
    property bool equalWidth: true

    signal selected(int index)

    color: Theme.Theme.raised
    border.color: Theme.Theme.border
    border.width: 1
    radius: Theme.Theme.radiusSmall
    implicitHeight: Theme.Theme.controlHeight
    implicitWidth: row.implicitWidth + 4

    RowLayout {
        id: row
        anchors.fill: parent
        anchors.margins: 2
        spacing: 2

        Repeater {
            model: root.items
            delegate: Button {
                required property int index
                required property string modelData
                readonly property bool isActive: index === root.currentIndex

                Layout.fillWidth: root.equalWidth
                Layout.fillHeight: true
                implicitWidth: Math.max(56, label.implicitWidth + 18)
                padding: 0
                hoverEnabled: true
                onClicked: {
                    root.currentIndex = index
                    root.selected(index)
                }

                contentItem: Text {
                    id: label
                    text: modelData
                    font.family: Theme.Theme.fontBody
                    font.pixelSize: Theme.Theme.fontText
                    font.weight: isActive ? Font.DemiBold : Font.Normal
                    color: isActive ? Theme.Theme.text : Theme.Theme.secondary
                    horizontalAlignment: Text.AlignHCenter
                    verticalAlignment: Text.AlignVCenter
                }

                background: Rectangle {
                    radius: Theme.Theme.radiusSmall - 2
                    color: isActive ? Theme.Theme.segmentActive
                                    : (parent.hovered ? Theme.Theme.surfaceHover : "transparent")
                    border.width: isActive ? 1 : 0
                    border.color: Theme.Theme.borderHover
                }
            }
        }
    }
}
