import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import QtQuick.Dialogs
import "../theme" as Theme
import "../components" as Components
import "../pages" as Pages

Components.SurfaceCard {
    id: root
    property var readings: imuModel.latest
    property string chartMode: "angle"
    property real windowSeconds: 10
    property string verticalScale: "自动"
    property var selectedChannels: [true, true, true]
    property bool unwrapYaw: true
    property bool smoothDisplay: true

    function toggleChannel(idx) {
        const next = root.selectedChannels.slice()
        next[idx] = !next[idx]
        root.selectedChannels = next
    }

    FileDialog {
        id: exportDialog
        title: "导出 IMU 遥测 CSV"
        fileMode: FileDialog.SaveFile
        nameFilters: ["CSV 文件 (*.csv)"]
        onAccepted: imuModel.exportCsvUrl(selectedFile)
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceMd

        Text {
            text: "Roll " + (isFinite(Number(root.readings.roll)) ? Number(root.readings.roll).toFixed(2) : "—") + "°"
            color: Theme.Theme.roll
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontSection
            font.weight: Font.DemiBold
        }
        Text {
            text: "Pitch " + (isFinite(Number(root.readings.pitch)) ? Number(root.readings.pitch).toFixed(2) : "—") + "°"
            color: Theme.Theme.pitch
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontSection
            font.weight: Font.DemiBold
        }
        Text {
            text: "Yaw " + (isFinite(Number(root.readings.yaw)) ? Number(root.readings.yaw).toFixed(2) : "—") + "°"
            color: Theme.Theme.yaw
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontSection
            font.weight: Font.DemiBold
        }
        Text {
            text: "Gz " + (isFinite(Number(root.readings.gz)) ? Number(root.readings.gz).toFixed(2) : "—") + " dps"
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontText
        }

        Item { Layout.fillWidth: true }

        Components.SegmentedControl {
            objectName: "imuModeSegment"
            items: ["姿态角", "角速度"]
            currentIndex: root.chartMode === "angle" ? 0 : 1
            equalWidth: false
            onSelected: function(idx) {
                root.chartMode = idx === 0 ? "angle" : "gyro"
            }
        }

        Components.ActionButton {
            objectName: "imuPauseButton"
            text: imuModel.paused ? "继续" : "暂停"
            variant: "secondary"
            onClicked: imuModel.togglePause()
        }

        Components.ActionButton {
            objectName: "imuClearButton"
            text: "清空"
            variant: "ghost"
            onClicked: imuModel.clear()
        }

        Components.ActionButton {
            objectName: "imuExportCsvButton"
            text: "导出 CSV"
            variant: "ghost"
            onClicked: exportDialog.open()
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceMd
        CheckBox {
            objectName: "imuUnwrapCheck"
            text: "航向解绕"
            checked: root.unwrapYaw
            onToggled: root.unwrapYaw = checked
        }
        CheckBox {
            objectName: "imuSmoothCheck"
            text: "显示平滑"
            checked: root.smoothDisplay
            onToggled: root.smoothDisplay = checked
        }
        Components.SegmentedControl {
            objectName: "imuScaleSegment"
            items: ["自动", "分轴自动", "±10", "±180"]
            currentIndex: Math.max(0, ["自动", "分轴自动", "±10", "±180"].indexOf(root.verticalScale))
            equalWidth: false
            onSelected: function(idx) {
                root.verticalScale = ["自动", "分轴自动", "±10", "±180"][idx]
            }
        }
        RowLayout {
            spacing: Theme.Theme.spaceXs
            Repeater {
                model: root.chartMode === "angle"
                       ? [{name: "Roll", color: Theme.Theme.roll},
                          {name: "Pitch", color: Theme.Theme.pitch},
                          {name: "Yaw", color: Theme.Theme.yaw}]
                       : [{name: "Gx", color: Theme.Theme.roll},
                          {name: "Gy", color: Theme.Theme.pitch},
                          {name: "Gz", color: Theme.Theme.yaw}]
                delegate: Rectangle {
                    required property int index
                    required property var modelData
                    readonly property bool active: Boolean(root.selectedChannels[index])
                    objectName: "imuLegend_" + index
                    implicitWidth: legendRow.implicitWidth + 14
                    implicitHeight: 24
                    radius: 6
                    color: active ? Theme.Theme.surfaceAlt : "transparent"
                    border.width: 1
                    border.color: active ? modelData.color : Theme.Theme.border
                    opacity: active ? 1.0 : 0.45
                    RowLayout {
                        id: legendRow
                        anchors.centerIn: parent
                        spacing: 5
                        Rectangle {
                            width: 8; height: 8; radius: 4
                            color: modelData.color
                        }
                        Text {
                            text: modelData.name
                            color: Theme.Theme.text
                            font.family: Theme.Theme.fontMono
                            font.pixelSize: Theme.Theme.fontCaption
                        }
                    }
                    MouseArea {
                        anchors.fill: parent
                        cursorShape: Qt.PointingHandCursor
                        onClicked: root.toggleChannel(parent.index)
                    }
                }
            }
        }
        Item { Layout.fillWidth: true }
        Text {
            text: imuModel.cursorActive ? imuModel.cursorText : ("时间窗 " + root.windowSeconds.toFixed(1) + "s · 滚轮缩放")
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
        }
    }

    Pages.TelemetryChart {
        Layout.fillWidth: true
        Layout.fillHeight: true
        plotSource: imuModel
        plotData: imuModel.plotAxes
        mode: root.chartMode
        windowSeconds: root.windowSeconds
        verticalScale: root.verticalScale
        selected: root.selectedChannels
        unwrapYaw: root.unwrapYaw
        smoothing: root.smoothDisplay
        onZoomRequested: function(zoomIn) {
            const next = zoomIn ? root.windowSeconds * 0.8 : root.windowSeconds * 1.25
            root.windowSeconds = Math.max(2, Math.min(30, Math.round(next * 10) / 10))
        }
    }
}
