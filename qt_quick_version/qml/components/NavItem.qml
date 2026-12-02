import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import "../theme" as Theme

ThemedButton {
    id: control

    required property string label
    required property string glyph
    property bool current: false
    property color indicatorColor: "transparent"
    property string shortcutHint: ""

    implicitHeight: 54
    implicitWidth: 188
    leftPadding: 12
    rightPadding: 12
    topPadding: 12
    bottomPadding: 12
    activeFocusOnTab: true
    Accessible.name: label
    ToolTip.visible: hovered
    ToolTip.delay: 450
    ToolTip.text: shortcutHint.length > 0 ? label + "  ·  " + shortcutHint : label

    background: Rectangle {
        radius: 9
        color: control.down ? Theme.Theme.accentSoft
             : control.current ? Theme.Theme.accentSoft
             : control.hovered ? Theme.Theme.surfaceHover
             : "transparent"
        border.width: control.current ? 1 : 0
        border.color: Theme.Theme.borderHover
    }

    contentItem: RowLayout {
        anchors.fill: parent
        spacing: 12
        anchors.leftMargin: 2

        Rectangle {
            Layout.preferredWidth: 28
            Layout.preferredHeight: 28
            radius: 7
            color: control.current ? Theme.Theme.accentSoft : Theme.Theme.raised
            Text {
                anchors.centerIn: parent
                text: control.glyph
                color: control.current ? Theme.Theme.accent : Theme.Theme.muted
                font.family: AppFonts.mono
                font.pointSize: 10
                font.weight: Font.DemiBold
            }
        }
        Text {
            id: labelText
            Layout.fillWidth: true
            Layout.minimumWidth: 0
            text: control.label
            color: control.current ? "#18365F" : "#475569"
            font.family: AppFonts.ui
            font.pointSize: 10
            font.weight: control.current ? Font.DemiBold : Font.Normal
        }
        Rectangle {
            Layout.preferredWidth: 8
            Layout.preferredHeight: 8
            visible: control.indicatorColor.a > 0
            radius: width / 2
            color: control.indicatorColor
        }
    }

    Keys.onReturnPressed: control.clicked()
    Keys.onEnterPressed: control.clicked()
}
