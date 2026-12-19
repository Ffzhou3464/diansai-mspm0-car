pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme
import "../components" as Components

ColumnLayout {
    id: root
    readonly property var snapshot: serialModel.grayscale.snapshot

    spacing: Theme.Theme.spaceMd

    Components.SurfaceCard {
        Layout.fillWidth: true
        title: "8 路灰度探头实时状态"

        RowLayout {
            Layout.fillWidth: true
            spacing: Theme.Theme.spaceSm
            CheckBox {
                objectName: "grayscaleActiveHighCheck"
                text: "高电平 = 黑线"
                checked: serialModel.grayscale.activeHigh
                onToggled: {
                    serialModel.grayscale.setActiveHigh(checked)
                    serialModel.saveUiSetting("activeHigh", checked)
                }
            }
            Item { Layout.fillWidth: true }
            Text {
                objectName: "grayscaleStateText"
                text: "状态：" + (root.snapshot.trackState || "待机")
                      + " · 线位：" + (root.snapshot.linePosition || "—")
                      + " · 掩码：" + (root.snapshot.maskText || "—")
                color: Theme.Theme.secondary
                font.family: Theme.Theme.fontMono
                font.pixelSize: Theme.Theme.fontCaption
            }
        }

        // X1–X8 独立探头电平指示灯
        RowLayout {
            Layout.fillWidth: true
            spacing: Theme.Theme.spaceSm
            Repeater {
                model: 8
                delegate: Rectangle {
                    id: chCard
                    required property int index
                    readonly property int level: root.snapshot.channels ? root.snapshot.channels[chCard.index] : -1
                    readonly property bool hit: chCard.level >= 0 && chCard.level === (serialModel.grayscale.activeHigh ? 1 : 0)

                    objectName: "grayscaleChannel_" + chCard.index
                    Layout.fillWidth: true
                    height: 54
                    radius: Theme.Theme.radiusSmall
                    color: chCard.hit ? Theme.Theme.accentSoft : Theme.Theme.raised
                    border.width: 1
                    border.color: chCard.hit ? Theme.Theme.accent : Theme.Theme.border

                    ColumnLayout {
                        anchors.centerIn: parent
                        spacing: 4
                        Text {
                            Layout.alignment: Qt.AlignHCenter
                            text: "X" + (chCard.index + 1)
                            color: Theme.Theme.text
                            font.family: Theme.Theme.fontMono
                            font.pixelSize: Theme.Theme.fontCaption
                            font.weight: Font.DemiBold
                        }
                        Rectangle {
                            Layout.alignment: Qt.AlignHCenter
                            width: 10; height: 10; radius: 5
                            color: chCard.level < 0 ? Theme.Theme.muted
                                  : chCard.hit ? Theme.Theme.accent : Theme.Theme.borderHover
                        }
                    }
                }
            }
        }
    }

    // 黑线中心位置刻度条 (-3.5 / 0 / +3.5)
    Components.SurfaceCard {
        Layout.fillWidth: true
        title: "黑线中心位置 (-3.5 ~ +3.5)"

        RowLayout {
            Layout.fillWidth: true
            Text { text: "-3.5 (左)"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontCaption }
            Item { Layout.fillWidth: true }
            Text { text: "0.0 (居中)"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontCaption }
            Item { Layout.fillWidth: true }
            Text { text: "+3.5 (右)"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontCaption }
        }

        Rectangle {
            Layout.fillWidth: true
            height: 12
            radius: 6
            color: Theme.Theme.raised
            border.width: 1
            border.color: Theme.Theme.border

            Rectangle {
                readonly property real pos: root.snapshot.linePositionValue != null ? Number(root.snapshot.linePositionValue) : 0.0
                readonly property real norm: Math.min(1.0, Math.max(0.0, (pos + 3.5) / 7.0))
                width: 14
                height: 14
                radius: 7
                y: -1
                x: Math.max(0, Math.min(parent.width - width, norm * (parent.width - width)))
                color: root.snapshot.status === "live" ? Theme.Theme.accent : Theme.Theme.muted
            }
        }
    }

    Item { Layout.fillHeight: true }
}
