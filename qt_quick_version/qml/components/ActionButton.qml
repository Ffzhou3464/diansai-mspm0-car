import QtQuick
import QtQuick.Controls.Basic
import "../theme" as Theme

Button {
    id: root
    // primary | secondary | ghost | danger
    property string variant: "secondary"

    implicitHeight: Theme.Theme.controlHeight
    implicitWidth: Math.max(64, contentItem.implicitWidth + 24)
    padding: 0
    hoverEnabled: true

    contentItem: Text {
        text: root.text
        font.family: Theme.Theme.fontBody
        font.pixelSize: Theme.Theme.fontText
        font.weight: variant === "primary" || variant === "danger" ? Font.DemiBold : Font.Medium
        color: {
            if (!root.enabled) return Theme.Theme.muted
            if (root.variant === "primary" || root.variant === "danger") return "#FFFFFF"
            if (root.variant === "ghost") return Theme.Theme.secondary
            return Theme.Theme.text
        }
        horizontalAlignment: Text.AlignHCenter
        verticalAlignment: Text.AlignVCenter
        elide: Text.ElideRight
    }

    background: Rectangle {
        radius: Theme.Theme.radiusSmall
        color: {
            if (!root.enabled) return Theme.Theme.raised
            if (root.variant === "primary") {
                return root.down || root.hovered ? Theme.Theme.accentHover : Theme.Theme.accent
            }
            if (root.variant === "danger") {
                return root.down || root.hovered ? "#B91C1C" : Theme.Theme.error
            }
            if (root.variant === "ghost") {
                return root.hovered ? Theme.Theme.raised : "transparent"
            }
            return root.hovered ? Theme.Theme.surfaceHover : Theme.Theme.surface
        }
        border.width: root.variant === "secondary" ? 1 : 0
        border.color: root.hovered ? Theme.Theme.borderHover : Theme.Theme.border
    }
}
