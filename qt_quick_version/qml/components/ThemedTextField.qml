import QtQuick
import QtQuick.Controls.Basic
import "../theme" as Theme

TextField {
    id: control
    implicitHeight: 36
    leftPadding: 10
    rightPadding: 10
    topPadding: 6
    bottomPadding: 6
    font.family: AppFonts.ui
    font.pointSize: 9
    selectByMouse: true
    color: control.enabled ? Theme.Theme.text : Theme.Theme.muted
    placeholderTextColor: Theme.Theme.muted

    background: Rectangle {
        radius: Theme.Theme.radiusSmall
        color: !control.enabled ? Theme.Theme.raised
             : control.activeFocus ? Theme.Theme.accentSoft : Theme.Theme.surface
        border.width: control.activeFocus ? 2 : 1
        border.color: !control.enabled ? Theme.Theme.border
                     : control.activeFocus ? Theme.Theme.accent
                     : control.hovered ? Theme.Theme.borderHover : Theme.Theme.border
    }
}
