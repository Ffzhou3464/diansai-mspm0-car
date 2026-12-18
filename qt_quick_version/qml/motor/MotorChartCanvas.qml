import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components
import "../pages" as Pages

ColumnLayout {
    id: root
    property var summary: serialModel.motor.summary
    property var controls: serialModel.motorControl.view
    property bool connected: serialModel.connected

    spacing: Theme.Theme.spaceMd

    // 顶部双 KPI 卡片（电机 A & 电机 B）
    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceMd

        Components.SurfaceCard {
            Layout.fillWidth: true
            padding: 12
            RowLayout {
                Layout.fillWidth: true
                spacing: 12
                Rectangle { width: 4; height: 32; radius: 2; color: Theme.Theme.yaw }
                ColumnLayout {
                    spacing: 2
                    Text {
                        text: "电机 A · 左轮"
                        color: Theme.Theme.secondary
                        font.family: Theme.Theme.fontBody
                        font.pixelSize: Theme.Theme.fontCaption
                    }
                    Text {
                        text: root.summary.speedTextA !== undefined ? root.summary.speedTextA : "-- cm/s"
                        color: Theme.Theme.text
                        font.family: Theme.Theme.fontMono
                        font.pixelSize: Theme.Theme.fontKpi
                        font.weight: Font.DemiBold
                    }
                }
                Item { Layout.fillWidth: true }
                ColumnLayout {
                    spacing: 2
                    Text {
                        text: "目标: " + (root.summary.targetTextA !== undefined ? root.summary.targetTextA : "--")
                        color: Theme.Theme.secondary
                        font.family: Theme.Theme.fontMono
                        font.pixelSize: Theme.Theme.fontCaption
                    }
                    Text {
                        text: "PWM: " + (root.summary.pwmTextA !== undefined ? root.summary.pwmTextA : "0 ‰")
                        color: Theme.Theme.secondary
                        font.family: Theme.Theme.fontMono
                        font.pixelSize: Theme.Theme.fontCaption
                    }
                }
            }
        }

        Components.SurfaceCard {
            Layout.fillWidth: true
            padding: 12
            RowLayout {
                Layout.fillWidth: true
                spacing: 12
                Rectangle { width: 4; height: 32; radius: 2; color: Theme.Theme.pitch }
                ColumnLayout {
                    spacing: 2
                    Text {
                        text: "电机 B · 右轮"
                        color: Theme.Theme.secondary
                        font.family: Theme.Theme.fontBody
                        font.pixelSize: Theme.Theme.fontCaption
                    }
                    Text {
                        text: root.summary.speedTextB !== undefined ? root.summary.speedTextB : "-- cm/s"
                        color: Theme.Theme.text
                        font.family: Theme.Theme.fontMono
                        font.pixelSize: Theme.Theme.fontKpi
                        font.weight: Font.DemiBold
                    }
                }
                Item { Layout.fillWidth: true }
                ColumnLayout {
                    spacing: 2
                    Text {
                        text: "目标: " + (root.summary.targetTextB !== undefined ? root.summary.targetTextB : "--")
                        color: Theme.Theme.secondary
                        font.family: Theme.Theme.fontMono
                        font.pixelSize: Theme.Theme.fontCaption
                    }
                    Text {
                        text: "PWM: " + (root.summary.pwmTextB !== undefined ? root.summary.pwmTextB : "0 ‰")
                        color: Theme.Theme.secondary
                        font.family: Theme.Theme.fontMono
                        font.pixelSize: Theme.Theme.fontCaption
                    }
                }
            }
        }
    }

    // 速度跟踪波形
    Components.SurfaceCard {
        Layout.fillWidth: true
        Layout.fillHeight: true
        title: "速度跟踪曲线 (cm/s)"
        Pages.TelemetryChart {
            Layout.fillWidth: true
            Layout.fillHeight: true
            model: serialModel.motor
            seriesMode: "speed"
        }
    }

    // PWM 输出波形
    Components.SurfaceCard {
        Layout.fillWidth: true
        Layout.preferredHeight: 190
        title: "PWM 占空比输出 (‰)"
        Pages.TelemetryChart {
            Layout.fillWidth: true
            Layout.fillHeight: true
            model: serialModel.motor
            seriesMode: "pwm"
        }
    }
}
