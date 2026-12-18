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
    property bool unwrapYaw: true
    property bool smoothDisplay: false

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
            text: "Roll " + Number(root.readings.roll || 0).toFixed(2) + "°"
            color: Theme.Theme.roll
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontSection
            font.weight: Font.DemiBold
        }
        Text {
            text: "Pitch " + Number(root.readings.pitch || 0).toFixed(2) + "°"
            color: Theme.Theme.pitch
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontSection
            font.weight: Font.DemiBold
        }
        Text {
            text: "Yaw " + Number(root.readings.yaw || 0).toFixed(2) + "°"
            color: Theme.Theme.yaw
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontSection
            font.weight: Font.DemiBold
        }
        Text {
            text: "Gz " + Number(root.readings.gz || 0).toFixed(2) + " dps"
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
        Item { Layout.fillWidth: true }
        Text {
            text: imuModel.cursorActive ? imuModel.cursorText : "滚轮缩放时间窗 · 移动鼠标读取时刻数值"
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
    }
}
