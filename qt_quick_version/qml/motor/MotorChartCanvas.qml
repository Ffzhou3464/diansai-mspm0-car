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
                        text: isFinite(Number(root.summary.a)) ? Number(root.summary.a).toFixed(1) + " cm/s" : "-- cm/s"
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
                        text: "目标: " + (isFinite(Number(root.summary.targetA)) ? Number(root.summary.targetA).toFixed(1) : "--")
                        color: Theme.Theme.secondary
                        font.family: Theme.Theme.fontMono
                        font.pixelSize: Theme.Theme.fontCaption
                    }
                    Text {
                        text: "PWM: " + (root.summary.dutyA !== undefined ? root.summary.dutyA + " ‰" : "0 ‰")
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
                        text: isFinite(Number(root.summary.b)) ? Number(root.summary.b).toFixed(1) + " cm/s" : "-- cm/s"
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
                        text: "目标: " + (isFinite(Number(root.summary.targetB)) ? Number(root.summary.targetB).toFixed(1) : "--")
                        color: Theme.Theme.secondary
                        font.family: Theme.Theme.fontMono
                        font.pixelSize: Theme.Theme.fontCaption
                    }
                    Text {
                        text: "PWM: " + (root.summary.dutyB !== undefined ? root.summary.dutyB + " ‰" : "0 ‰")
                        color: Theme.Theme.secondary
                        font.family: Theme.Theme.fontMono
                        font.pixelSize: Theme.Theme.fontCaption
                    }
                }
            }
        }
    }

    Components.SurfaceCard {
        Layout.fillWidth: true
        Layout.fillHeight: true
        title: "速度跟踪曲线 (cm/s)"
        Pages.TelemetryChart {
            Layout.fillWidth: true
            Layout.fillHeight: true
            plotSource: serialModel.motor
            plotData: serialModel.motor.plotAxes
            axisLabel: "时间 / s     ·     速度 / cm/s"
        }
    }

    Components.SurfaceCard {
        Layout.fillWidth: true
        Layout.preferredHeight: 190
        title: "PWM 占空比输出 (‰)"
        Pages.TelemetryChart {
            Layout.fillWidth: true
            Layout.fillHeight: true
            plotSource: serialModel.motor
            plotData: serialModel.motor.pwmPlotAxes
            axisLabel: "时间 / s     ·     PWM / ‰"
            pwmPlot: true
            externalPlot: true
        }
    }
}
