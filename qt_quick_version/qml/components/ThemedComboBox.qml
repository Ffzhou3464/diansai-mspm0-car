import QtQuick
import QtQuick.Controls.Basic
import "../theme" as Theme

ComboBox {
    id: control
    implicitHeight: 36
    leftPadding: 10
    rightPadding: 24
    topPadding: 6
    bottomPadding: 6
    font.family: AppFonts.ui
    font.pointSize: 9

    background: Rectangle {
        radius: Theme.Theme.radiusSmall
        color: control.enabled ? Theme.Theme.surface : Theme.Theme.raised
        border.width: control.activeFocus ? 2 : 1
        border.color: control.activeFocus || control.hovered ? Theme.Theme.accent : Theme.Theme.border
    }
}
