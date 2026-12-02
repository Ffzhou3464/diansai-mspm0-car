pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import QtQuick.Dialogs
import "../theme" as Theme
import "../components"

Item {
    id: page

    property string plotMode: "angle"
    property real windowSeconds: 10
    property string angleScale: "分轴自动"
    property string gyroScale: "自动"
    property bool unwrapYaw: true
    property bool smoothWaveform: false
    property var angleSelected: [true, true, true]
    property var gyroSelected: [true, true, true]
    readonly property var readings: imuModel.latest
    readonly property var quality: imuModel.quality

    ColumnLayout {
        anchors.fill: parent
        anchors.leftMargin: Theme.Theme.pagePadding
        anchors.rightMargin: Theme.Theme.pagePadding
        anchors.topMargin: 6
        anchors.bottomMargin: 12
        spacing: 9

        RowLayout {
            Layout.fillWidth: true
            Text {
                text: "IMU 实时监控"
                color: Theme.Theme.text
                font.family: AppFonts.ui
                font.pointSize: 20
                font.weight: Font.DemiBold
            }
            Item { Layout.fillWidth: true }
            StatusBadge {
                label: imuModel.calibrationText
                tone: imuModel.calibrationText === "参数有效" ? Theme.Theme.success : Theme.Theme.warning
                active: imuModel.calibrationText === "参数有效"
            }
            StatusBadge {
                label: imuModel.attitudeText
                tone: imuModel.attitudeText === "姿态有效" ? Theme.Theme.success : Theme.Theme.secondary
                active: imuModel.attitudeText === "姿态有效"
            }
            ThemedButton {
                text: "陀螺仪校准"
                onClicked: calibrationDialog.open()
            }
            ThemedButton {
                text: "姿态归零"
                enabled: serialModel.calibration.status.canQuery
                onClicked: serialModel.calibration.resetAttitude()
            }
        }

        Text {
            Layout.fillWidth: true
            text: serialModel.connected
                  ? imuModel.statusText + " · " + serialModel.calibration.status.diagnostic
                  : imuModel.statusText
            color: Theme.Theme.secondary
            font.family: AppFonts.ui
            font.pointSize: 9
            elide: Text.ElideRight
        }

        GridLayout {
            Layout.fillWidth: true
            columns: 4
            rowSpacing: 9
            columnSpacing: 9

            Repeater {
                model: [
                    {key: "roll", title: "横滚 Roll", unit: "°", accent: Theme.Theme.roll},
                    {key: "pitch", title: "俯仰 Pitch", unit: "°", accent: Theme.Theme.pitch},
                    {key: "yaw", title: "航向 Yaw", unit: "°", accent: Theme.Theme.yaw},
                    {key: "temp", title: "温度", unit: "°C", accent: Theme.Theme.warning},
                    {key: "gx", title: "角速度 X", unit: "°/s", accent: Theme.Theme.roll},
                    {key: "gy", title: "角速度 Y", unit: "°/s", accent: Theme.Theme.pitch},
                    {key: "gz", title: "角速度 Z", unit: "°/s", accent: Theme.Theme.yaw},
                    {key: "rate", title: "采样率", unit: "Hz", accent: Theme.Theme.accent}
                ]
                delegate: MetricCard {
                    required property var modelData
                    title: modelData.title
                    value: modelData.key === "rate" ? page.quality.rate : page.readings[modelData.key]
                    unit: modelData.unit
                    accent: modelData.accent
                    footnote: modelData.key === "rate" ? "已解析" : ""
                }
            }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.fillHeight: true
            Layout.minimumHeight: 300
            radius: Theme.Theme.radiusCard
            color: Theme.Theme.surface
            border.width: 1
            border.color: Theme.Theme.border

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 14
                spacing: 8

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 8

                    Text {
                        text: "波形分析"
                        color: Theme.Theme.text
                        font.family: AppFonts.ui
                        font.pointSize: 11
                        font.weight: Font.DemiBold
                    }

                    ThemedButton {
                        text: "姿态角"
                        softHighlighted: page.plotMode === "angle"
                        onClicked: page.plotMode = "angle"
                    }
                    ThemedButton {
                        text: "角速度"
                        softHighlighted: page.plotMode === "gyro"
                        onClicked: page.plotMode = "gyro"
                    }

                    Rectangle {
                        Layout.preferredWidth: 1
                        Layout.preferredHeight: 24
                        color: Theme.Theme.border
                    }

                    Text {
                        text: "时间窗"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.ui
                        font.pointSize: 8
                    }
                    ThemedComboBox {
                        id: windowBox
                        Layout.preferredWidth: 92
                        model: ["0.2", "0.5", "1", "2", "5", "10", "30", "60"]
                        currentIndex: 5
                        onActivated: page.windowSeconds = Number(currentText)
                    }

                    Text {
                        text: "纵轴"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.ui
                        font.pointSize: 8
                    }
                    ThemedComboBox {
                        id: scaleBox
                        Layout.preferredWidth: 114
                        model: page.plotMode === "angle"
                               ? ["分轴自动", "自动", "±0.1", "±0.5", "±1", "±5", "±10", "±45", "±180", "±360"]
                               : ["自动", "±0.1", "±0.5", "±1", "±5", "±50", "±250", "±1000"]
                        currentIndex: model.indexOf(page.plotMode === "angle"
                                                   ? page.angleScale : page.gyroScale)
                        onActivated: {
                            if (page.plotMode === "angle")
                                page.angleScale = currentText
                            else
                                page.gyroScale = currentText
                        }
                    }

                    Item { Layout.fillWidth: true }

                    ThemedButton {
                        text: imuModel.paused ? "继续波形" : "暂停波形"
                        onClicked: imuModel.togglePause()
                    }
                    ThemedButton {
                        text: "清空"
                        onClicked: imuModel.clear()
                    }
                    ThemedButton {
                        text: "导出 CSV"
                        highlighted: true
                        onClicked: csvDialog.open()
                    }
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 14

                    Repeater {
                        model: page.plotMode === "angle"
                               ? [
                                   {key: "roll", label: "横滚 Roll", color: Theme.Theme.roll},
                                   {key: "pitch", label: "俯仰 Pitch", color: Theme.Theme.pitch},
                                   {key: "yaw", label: "航向 Yaw", color: Theme.Theme.yaw}
                                 ]
                               : [
                                   {key: "gx", label: "角速度 X", color: Theme.Theme.gx},
                                   {key: "gy", label: "角速度 Y", color: Theme.Theme.gy},
                                   {key: "gz", label: "角速度 Z", color: Theme.Theme.gz}
                                 ]
                        delegate: CheckBox {
                            id: channelCheck
                            required property var modelData
                            required property int index
                            text: modelData.label
                            checked: page.plotMode === "angle"
                                     ? page.angleSelected[index]
                                     : page.gyroSelected[index]
                            onToggled: {
                                const values = page.plotMode === "angle"
                                               ? page.angleSelected.slice()
                                               : page.gyroSelected.slice()
                                values[index] = checked
                                if (page.plotMode === "angle")
                                    page.angleSelected = values
                                else
                                    page.gyroSelected = values
                            }
                            contentItem: Text {
                                text: channelCheck.text
                                color: channelCheck.modelData.color
                                font.family: AppFonts.ui
                                font.pointSize: 8
                                leftPadding: channelCheck.indicator
                                             ? channelCheck.indicator.width + channelCheck.spacing : 0
                                verticalAlignment: Text.AlignVCenter
                            }
                        }
                    }

                    CheckBox {
                        visible: page.plotMode === "angle"
                        text: "航向解绕"
                        checked: page.unwrapYaw
                        onToggled: page.unwrapYaw = checked
                    }
                    CheckBox {
                        text: "显示平滑"
                        checked: page.smoothWaveform
                        onToggled: page.smoothWaveform = checked
                        ToolTip.visible: hovered
                        ToolTip.delay: 500
                        ToolTip.text: "仅平滑画线，读数和 CSV 使用原始采样。"
                    }

                    Item { Layout.fillWidth: true }
                    Text {
                        text: "滚轮缩放时间窗"
                        color: Theme.Theme.muted
                        font.family: AppFonts.ui
                        font.pointSize: 8
                    }
                }

                TelemetryChart {
                    id: chart
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    mode: page.plotMode
                    windowSeconds: page.windowSeconds
                    verticalScale: page.plotMode === "angle" ? page.angleScale : page.gyroScale
                    selected: page.plotMode === "angle" ? page.angleSelected : page.gyroSelected
                    unwrapYaw: page.unwrapYaw
                    smoothing: page.smoothWaveform
                    onZoomRequested: function(zoomIn) {
                        const values = [0.2, 0.5, 1, 2, 5, 10, 30, 60]
                        let index = values.findIndex(value => value >= page.windowSeconds)
                        if (index < 0)
                            index = values.length - 1
                        index = Math.max(0, Math.min(values.length - 1, index + (zoomIn ? -1 : 1)))
                        page.windowSeconds = values[index]
                        windowBox.currentIndex = index
                    }
                }

                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: 30
                    radius: Theme.Theme.radiusSmall
                    color: Theme.Theme.raised
                    border.width: 1
                    border.color: Theme.Theme.border
                    Text {
                        anchors.fill: parent
                        anchors.leftMargin: 10
                        anchors.rightMargin: 10
                        verticalAlignment: Text.AlignVCenter
                        text: imuModel.cursorActive ? imuModel.cursorText : "移动鼠标读取波形时刻数值"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                        elide: Text.ElideRight
                    }
                }

                GridLayout {
                    id: qualityGrid
                    Layout.fillWidth: true
                    columns: 5
                    rowSpacing: 9
                    columnSpacing: 12
                    Text {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 0
                        Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5
                        text: "接收 " + page.quality.received + " 帧"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                    Text {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 0
                        Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5
                        text: "缺号 " + page.quality.lost
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                    Text {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 0
                        Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5
                        text: "非法 " + page.quality.invalid
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                    Text {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 0
                        Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5
                        text: "重复 " + page.quality.duplicates
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                    Text {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 0
                        Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5
                        text: "乱序 " + page.quality.outOfOrder
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                    Text {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 0
                        Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5
                        text: "设备重启 " + page.quality.restarts
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                    Text {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 0
                        Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5
                        text: "Yaw 漂移 " + page.quality.yawDrift + " °/min · "
                              + page.quality.yawWindowSeconds
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                        elide: Text.ElideRight
                    }
                    Text {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 0
                        Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5
                        text: "Gz 均值 " + page.quality.gzMean + " °/s"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                    Text {
                        Layout.fillWidth: true
                        Layout.minimumWidth: 0
                        Layout.preferredWidth: (qualityGrid.width - qualityGrid.columnSpacing * 4) / 5
                        text: "Gz 标准差 " + page.quality.gzStd + " °/s"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                }
            }
        }
    }

    FileDialog {
        id: csvDialog
        title: "导出当前时间窗 IMU 数据"
        fileMode: FileDialog.SaveFile
        nameFilters: ["CSV 文件 (*.csv)"]
        defaultSuffix: "csv"
        onAccepted: imuModel.exportCsvUrl(selectedFile)
    }

    Connections {
        target: imuModel
        function onExportFinished(ok, detail) {
            serialModel.notifyUser(ok ? "IMU CSV 已导出：" + detail : detail)
        }
    }

    Dialog {
        id: calibrationDialog
        objectName: "calibrationDialog"
        title: "陀螺仪校准"
        modal: true
        anchors.centerIn: Overlay.overlay
        width: Math.min(620, page.width - 40)
        standardButtons: Dialog.Close
        onOpened: {
            stationaryCheck.checked = false
            if (serialModel.calibration.status.canQuery)
                serialModel.calibration.query()
        }
        contentItem: ColumnLayout {
            spacing: 10
            Text {
                Layout.fillWidth: true
                text: "校准状态：" + serialModel.calibration.status.state
                color: Theme.Theme.text
                font.family: AppFonts.ui
                font.pointSize: 11
                wrapMode: Text.WordWrap
            }
            Text {
                Layout.fillWidth: true
                text: "采样 " + serialModel.calibration.status.samples + " / "
                      + serialModel.calibration.status.target + " · 已用 "
                      + (serialModel.calibration.status.elapsed / 1000).toFixed(1) + " 秒\n"
                      + "开始目标：50 ms 内应答 · 采样目标：60 秒\n"
                      + serialModel.calibration.status.ack
                color: Theme.Theme.secondary
                font.family: AppFonts.ui
                wrapMode: Text.WordWrap
            }
            ProgressBar {
                Layout.fillWidth: true
                from: 0
                to: 1
                value: serialModel.calibration.status.samples
                       / Math.max(1, serialModel.calibration.status.target)
            }
            Text {
                Layout.fillWidth: true
                text: serialModel.calibration.status.diagnostic
                color: Theme.Theme.secondary
                font.family: AppFonts.ui
                wrapMode: Text.WordWrap
            }
            Text {
                Layout.fillWidth: true
                text: serialModel.calibration.status.resultKnown
                      ? "本轮结果：" + serialModel.calibration.status.state
                        + " · storage=" + serialModel.calibration.status.storage
                      : serialModel.calibration.status.loaded ? "设备已从存储加载参数"
                      : serialModel.calibration.status.storageKnown
                        ? "存储返回值：" + serialModel.calibration.status.storage
                        : "等待查询存储状态"
                color: serialModel.calibration.status.saved ? Theme.Theme.success : Theme.Theme.secondary
                font.family: AppFonts.ui
                wrapMode: Text.WordWrap
            }
            Text {
                Layout.fillWidth: true
                text: serialModel.calibration.status.transport || ""
                visible: text.length > 0
                color: Theme.Theme.warning
                font.family: AppFonts.ui
                wrapMode: Text.WordWrap
            }
            CheckBox {
                id: stationaryCheck
                text: "我已确认车辆停止、IMU 静止，可持续保持 60 秒"
                checked: false
                font.family: AppFonts.ui
            }
            RowLayout {
                ThemedButton {
                    text: "查询状态"
                    enabled: serialModel.calibration.status.canQuery
                    onClicked: serialModel.calibration.query()
                }
                ThemedButton {
                    text: "开始 60 秒校准"
                    highlighted: true
                    enabled: stationaryCheck.checked && serialModel.calibration.status.canStart
                    onClicked: {
                        serialModel.calibration.start()
                        stationaryCheck.checked = false
                    }
                }
                ThemedButton {
                    text: "取消校准"
                    enabled: serialModel.calibration.status.canCancel
                    onClicked: serialModel.calibration.cancel()
                }
            }
            Text {
                Layout.fillWidth: true
                text: "连接后先查询状态；50 ms 超时表示结果未知，请查询确认。采样结束后还需保存和回读，不能仅按倒计时判断成功。"
                color: Theme.Theme.muted
                font.family: AppFonts.ui
                font.pointSize: 8
                wrapMode: Text.WordWrap
            }
        }
    }
}
