import QtQuick
import QtQuick.Controls.Basic
import "../theme" as Theme

Button {
    id: control
    property bool danger: false
    property bool softHighlighted: false
    implicitHeight: 36
    leftPadding: 10
    rightPadding: 10
    topPadding: 6
    bottomPadding: 6
    font.family: AppFonts.ui
    font.pointSize: 9

    background: Rectangle {
        radius: Theme.Theme.radiusSmall
        color: !control.enabled ? Theme.Theme.raised
             : control.down ? Qt.darker(control.danger ? Theme.Theme.error
                                          : control.highlighted ? Theme.Theme.accent
                                          : control.softHighlighted ? Theme.Theme.accentSoft
                                                                : Theme.Theme.raised, 1.2)
             : control.danger ? (control.hovered ? Qt.lighter(Theme.Theme.error, 1.08)
                                                 : Theme.Theme.error)
             : control.highlighted ? (control.hovered ? Qt.lighter(Theme.Theme.accent, 1.08)
                                                       : Theme.Theme.accent)
             : control.softHighlighted ? (control.hovered ? Qt.lighter(Theme.Theme.accentSoft, 1.04)
                                                           : Theme.Theme.accentSoft)
             : control.hovered ? Theme.Theme.accentSoft : Theme.Theme.raised
        border.width: control.activeFocus ? 2 : 1
        border.color: !control.enabled ? Theme.Theme.border
                     : control.activeFocus || control.hovered || control.softHighlighted ? Theme.Theme.accent
                     : control.danger ? Theme.Theme.error : Theme.Theme.border
        Behavior on color {
            ColorAnimation { duration: 110 }
        }
        Behavior on border.color {
            ColorAnimation { duration: 110 }
        }
    }

    contentItem: Text {
        text: control.text
        color: !control.enabled ? Theme.Theme.muted
               : control.danger || control.highlighted ? "#FFFFFF"
               : control.softHighlighted ? Theme.Theme.accent : Theme.Theme.text
        font: control.font
        horizontalAlignment: Text.AlignHCenter
        verticalAlignment: Text.AlignVCenter
        elide: Text.ElideRight
    }

    HoverHandler {
        cursorShape: control.enabled ? Qt.PointingHandCursor : Qt.ArrowCursor
    }
}
