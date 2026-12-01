pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components"

Item {
    id: page
    objectName: "grayscalePage"

    readonly property var telemetry: serialModel.grayscale.snapshot
    readonly property list<string> metricValues: [
        telemetry.sequence,
        telemetry.uptime === "—" ? "—" : telemetry.uptime + " ms",
        telemetry.rate === "—" ? "—" : telemetry.rate + " Hz",
        telemetry.missing
    ]
    readonly property string statusText: {
        if (serialModel.demoMode)
            return "离线预览";
        switch (telemetry.status) {
        case "live":
            return "实时接收";
        case "stale":
            return "数据过期";
        case "waiting":
            return "等待灰度数据";
        default:
            return "未连接";
        }
    }
    readonly property color statusColor: telemetry.status === "live" ? Theme.Theme.success
                                       : telemetry.status === "stale" ? Theme.Theme.warning
                                       : Theme.Theme.secondary

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: Theme.Theme.pagePadding
        spacing: 16

        RowLayout {
            Layout.fillWidth: true
            Text {
                text: "灰度循迹"
                color: Theme.Theme.text
                font.family: AppFonts.ui
                font.pointSize: 20
                font.weight: Font.DemiBold
            }
            Item { Layout.fillWidth: true }
            StatusBadge {
                objectName: "grayscaleStatusLabel"
                label: page.statusText
                tone: page.statusColor
                active: page.telemetry.status === "live"
            }
        }

        Rectangle {
            Layout.fillWidth: true
            implicitHeight: board.implicitHeight + 36
            radius: Theme.Theme.radiusCard
            color: Theme.Theme.surface
            border.color: Theme.Theme.border

            ColumnLayout {
                id: board
                anchors.fill: parent
                anchors.margins: 18
                spacing: 14

                Text {
                    text: "探头电平"
                    color: Theme.Theme.text
                    font.family: AppFonts.ui
                    font.pointSize: 13
                    font.weight: Font.DemiBold
                }

                Text {
                    text: "从左到右 X1–X8 · 仅显示原始电平"
                    color: Theme.Theme.secondary
                    font.family: AppFonts.ui
                    font.pointSize: 8
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 6
                    Repeater {
                        model: 8
                        delegate: ColumnLayout {
                            id: levelIndicator
                            required property int index
                            readonly property int level: page.telemetry.channels[index]
                            Layout.fillWidth: true
                            spacing: 3

                            Text {
                                Layout.alignment: Qt.AlignHCenter
                                text: "X" + (levelIndicator.index + 1)
                                color: Theme.Theme.muted
                                font.family: AppFonts.mono
                                font.pointSize: 7
                            }
                            Rectangle {
                                Layout.fillWidth: true
                                Layout.preferredHeight: 12
                                radius: 6
                                color: levelIndicator.level === 1 ? Theme.Theme.accent
                                     : levelIndicator.level === 0 ? "#CBD5E1" : "#F8FAFC"
                                border.width: 1
                                border.color: levelIndicator.level < 0 ? Theme.Theme.muted
                                             : levelIndicator.level === 1 ? Theme.Theme.accent
                                             : Theme.Theme.border
                            }
                        }
                    }
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 8

                    Repeater {
                        model: 8
                        delegate: Rectangle {
                            id: channel
                            required property int index
                            readonly property int level: page.telemetry.channels[index]
                            objectName: "grayscaleChannel" + (index + 1)
                            Layout.fillWidth: true
                            Layout.preferredWidth: 1
                            Layout.minimumWidth: channelContent.implicitWidth + 14
                            Layout.preferredHeight: 118
                            radius: Theme.Theme.radiusSmall
                            color: level === 1 ? Theme.Theme.accentSoft : Theme.Theme.raised
                            border.color: level === 1 ? Theme.Theme.accent : Theme.Theme.border

                            ColumnLayout {
                                id: channelContent
                                anchors.centerIn: parent
                                spacing: 4

                                Text {
                                    Layout.alignment: Qt.AlignHCenter
                                    text: "X" + (channel.index + 1)
                                    color: Theme.Theme.secondary
                                    font.family: AppFonts.mono
                                    font.pointSize: 11
                                }
                                Text {
                                    Layout.alignment: Qt.AlignHCenter
                                    text: channel.level < 0 ? "—" : String(channel.level)
                                    color: channel.level === 1 ? Theme.Theme.accent
                                          : channel.level === 0 ? Theme.Theme.text : Theme.Theme.muted
                                    font.family: AppFonts.mono
                                    font.pointSize: 26
                                    font.weight: Font.DemiBold
                                }
                                Text {
                                    Layout.alignment: Qt.AlignHCenter
                                    text: channel.level < 0 ? "未知" : channel.level === 1 ? "高电平" : "低电平"
                                    color: Theme.Theme.secondary
                                    font.family: AppFonts.ui
                                    font.pointSize: 10
                                }
                            }
                        }
                    }
                }
            }
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: 10
            Repeater {
                model: ["帧序号", "板端计时", "接收频率", "序号缺口"]
                delegate: Rectangle {
                    id: metric
                    required property int index
                    required property string modelData
                    Layout.fillWidth: true
                    Layout.preferredWidth: 1
                    implicitHeight: metricContent.implicitHeight + 24
                    radius: Theme.Theme.radiusSmall
                    color: Theme.Theme.surface
                    border.color: Theme.Theme.border

                    ColumnLayout {
                        id: metricContent
                        anchors.fill: parent
                        anchors.margins: 12
                        spacing: 4

                        Text {
                            text: metric.modelData
                            color: Theme.Theme.secondary
                            font.family: AppFonts.ui
                            font.pointSize: 9
                        }
                        Text {
                            text: page.metricValues[metric.index]
                            color: Theme.Theme.text
                            font.family: AppFonts.mono
                            font.pointSize: 14
                            font.weight: Font.DemiBold
                        }
                    }
                }
            }
        }

        Item { Layout.fillHeight: true }
    }
}
