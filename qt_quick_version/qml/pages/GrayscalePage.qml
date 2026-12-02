pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Controls.Basic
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
        telemetry.missing,
        telemetry.linePosition === "—" ? "—" : telemetry.linePosition,
        telemetry.activeCount === "—" ? "—" : telemetry.activeCount + " / 8"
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
            CheckBox {
                text: checked ? "高电平=黑线" : "低电平=黑线"
                checked: serialModel.grayscale.activeHigh
                onToggled: {
                    serialModel.grayscale.setActiveHigh(checked)
                    serialModel.saveUiSetting("activeHigh", checked)
                }
            }
            StatusBadge {
                label: page.telemetry.trackState
                tone: page.telemetry.trackState === "丢线" ? Theme.Theme.error
                      : page.telemetry.trackState === "偏左" || page.telemetry.trackState === "偏右"
                        ? Theme.Theme.warning : Theme.Theme.accent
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

                ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 4

                    RowLayout {
                        Layout.fillWidth: true
                        Text {
                            text: "黑线中心 " + page.telemetry.linePosition
                            color: Theme.Theme.secondary
                            font.family: AppFonts.mono
                            font.pointSize: 8
                        }
                        Item { Layout.fillWidth: true }
                        Text {
                            text: "−3.5  /  0  /  +3.5"
                            color: Theme.Theme.muted
                            font.family: AppFonts.mono
                            font.pointSize: 8
                        }
                    }

                    Item {
                        Layout.fillWidth: true
                        Layout.preferredHeight: 16
                        Rectangle {
                            id: lineTrack
                            anchors.left: parent.left
                            anchors.right: parent.right
                            anchors.verticalCenter: parent.verticalCenter
                            height: 5
                            radius: 2
                            color: Theme.Theme.raised
                            border.color: Theme.Theme.border
                        }
                        Rectangle {
                            anchors.horizontalCenter: lineTrack.horizontalCenter
                            anchors.verticalCenter: lineTrack.verticalCenter
                            width: 1
                            height: 14
                            color: Theme.Theme.secondary
                        }
                        Rectangle {
                            visible: page.telemetry.linePositionValue != null
                                     && page.telemetry.status === "live"
                            x: Math.max(lineTrack.x,
                                        Math.min(lineTrack.x + lineTrack.width - width,
                                                 lineTrack.x + ((page.telemetry.linePositionValue + 3.5) / 7.0)
                                                 * lineTrack.width - width / 2))
                            anchors.verticalCenter: lineTrack.verticalCenter
                            width: 10
                            height: 16
                            radius: 4
                            color: Theme.Theme.accent
                            border.color: Theme.Theme.surface
                        }
                    }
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
                            readonly property bool activeHit: level >= 0
                                && level === (serialModel.grayscale.activeHigh ? 1 : 0)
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
                                color: levelIndicator.activeHit ? Theme.Theme.accent
                                     : levelIndicator.level >= 0 ? "#CBD5E1" : "#F8FAFC"
                                border.width: 1
                                border.color: levelIndicator.level < 0 ? Theme.Theme.muted
                                             : levelIndicator.activeHit ? Theme.Theme.accent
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
                            readonly property bool activeHit: page.telemetry.hitChannels.indexOf(index) >= 0
                            color: activeHit ? Theme.Theme.accentSoft : Theme.Theme.raised
                            border.color: activeHit ? Theme.Theme.accent : Theme.Theme.border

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
                                    color: channel.activeHit ? Theme.Theme.accent
                                          : channel.level >= 0 ? Theme.Theme.text : Theme.Theme.muted
                                    font.family: AppFonts.mono
                                    font.pointSize: 26
                                    font.weight: Font.DemiBold
                                }
                                Text {
                                    Layout.alignment: Qt.AlignHCenter
                                    text: channel.level < 0 ? "未知" : channel.level === 1 ? "高电平" : "低电平"
                                    color: channel.activeHit ? Theme.Theme.accent : Theme.Theme.secondary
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
                model: ["帧序号", "板端计时", "接收频率", "序号缺口", "线位偏差", "命中路数"]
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
