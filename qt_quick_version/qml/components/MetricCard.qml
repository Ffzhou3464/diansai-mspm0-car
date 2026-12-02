import QtQuick
import QtQuick.Layouts
import "../theme" as Theme

Rectangle {
    id: card

    required property string title
    required property string value
    required property string unit
    required property color accent
    property string footnote: ""

    Layout.fillWidth: true
    Layout.preferredHeight: 72
    radius: Theme.Theme.radiusCard
    color: Theme.Theme.surface
    border.width: 1
    border.color: hover.hovered ? Theme.Theme.borderHover : Theme.Theme.border
    Behavior on border.color {
        ColorAnimation { duration: 140 }
    }

    HoverHandler { id: hover }

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 12
        anchors.rightMargin: 12
        anchors.topMargin: 6
        anchors.bottomMargin: 6
        spacing: 10

        Rectangle {
            Layout.preferredWidth: 3
            Layout.preferredHeight: 40
            radius: 2
            color: card.accent
        }

        ColumnLayout {
            Layout.fillWidth: true
            spacing: 2

            Text {
                text: card.title
                color: Theme.Theme.secondary
                font.family: AppFonts.ui
                font.pointSize: 9
            }
            RowLayout {
                Layout.fillWidth: true
                spacing: 6
                Text {
                    text: card.value
                    color: Theme.Theme.text
                    font.family: AppFonts.mono
                    font.pointSize: 18
                    font.weight: Font.Medium
                    elide: Text.ElideRight
                    Layout.fillWidth: true
                    Layout.alignment: Qt.AlignBaseline
                }
                Text {
                    text: card.unit
                    color: Theme.Theme.secondary
                    font.family: AppFonts.ui
                    font.pointSize: 9
                    Layout.alignment: Qt.AlignBaseline
                }
            }
            Text {
                text: card.footnote
                color: Theme.Theme.muted
                font.family: AppFonts.mono
                font.pointSize: 8
                elide: Text.ElideRight
                Layout.fillWidth: true
            }
        }
    }
}
