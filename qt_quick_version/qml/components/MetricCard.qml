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
    Layout.preferredHeight: 82
    radius: Theme.Theme.radiusCard
    color: Theme.Theme.surface
    border.width: 1
    border.color: Theme.Theme.border

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 15
        anchors.rightMargin: 14
        spacing: 13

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
            Text {
                text: card.value
                color: Theme.Theme.text
                font.family: AppFonts.mono
                font.pointSize: 20
                font.weight: Font.Medium
                elide: Text.ElideRight
                Layout.fillWidth: true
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

        ColumnLayout {
            Layout.alignment: Qt.AlignRight | Qt.AlignVCenter
            spacing: 3
            Text {
                text: card.unit
                color: Theme.Theme.secondary
                font.family: AppFonts.ui
                font.pointSize: 9
            }
        }
    }
}
