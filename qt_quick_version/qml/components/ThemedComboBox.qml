pragma ComponentBehavior: Bound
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
        border.color: !control.enabled ? Theme.Theme.border
                     : control.activeFocus ? Theme.Theme.accent
                     : control.hovered ? Theme.Theme.borderHover : Theme.Theme.border
    }

    delegate: ItemDelegate {
        id: itemDelegate
        required property int index
        width: control.width - 8
        highlighted: control.highlightedIndex === index
        hoverEnabled: true
        contentItem: Text {
            text: control.textAt(itemDelegate.index)
            color: Theme.Theme.text
            font: control.font
            verticalAlignment: Text.AlignVCenter
            elide: Text.ElideRight
        }
        background: Rectangle {
            radius: 5
            color: itemDelegate.highlighted ? Theme.Theme.accentSoft
                 : itemDelegate.hovered ? Theme.Theme.surfaceHover : "transparent"
        }
    }

    popup: Popup {
        y: control.height - 1
        width: control.width
        padding: 4
        implicitHeight: contentItem.implicitHeight + topPadding + bottomPadding
        contentItem: ListView {
            clip: true
            implicitHeight: Math.min(contentHeight, 280)
            model: control.popup.visible ? control.delegateModel : null
            currentIndex: control.highlightedIndex
            ScrollIndicator.vertical: ScrollIndicator { }
        }
        background: Rectangle {
            radius: Theme.Theme.radiusSmall
            color: Theme.Theme.surface
            border.width: 1
            border.color: Theme.Theme.border
        }
    }

    HoverHandler {
        cursorShape: control.enabled ? Qt.PointingHandCursor : Qt.ArrowCursor
    }
}
