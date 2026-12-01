import QtQuick
import "../theme" as Theme

Rectangle {
    id: badge
    required property string label
    property color tone: Theme.Theme.secondary
    property bool active: false

    implicitWidth: row.implicitWidth + 24
    implicitHeight: 30
    radius: 15
    color: Qt.rgba(tone.r, tone.g, tone.b, active ? 0.14 : 0.08)
    border.width: 1
    border.color: Qt.rgba(tone.r, tone.g, tone.b, 0.30)

    Row {
        id: row
        anchors.centerIn: parent
        spacing: 8
        Rectangle {
            width: 7
            height: 7
            radius: 4
            color: badge.tone
            anchors.verticalCenter: parent.verticalCenter
        }
        Text {
            text: badge.label
            color: badge.tone
            font.family: AppFonts.ui
            font.pointSize: 9
            anchors.verticalCenter: parent.verticalCenter
        }
    }
}
