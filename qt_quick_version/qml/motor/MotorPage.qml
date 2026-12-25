import QtQuick
import QtQuick.Layouts
import QtQuick.Dialogs
import "../theme" as Theme
import "../components" as Components

Item {
    id: page
    readonly property var summary: serialModel.motor.summary
    readonly property var controls: serialModel.motorControl.view
    property int inspectorTab: 0

    FileDialog {
        id: exportDialog
        title: "导出电机遥测 CSV"
        fileMode: FileDialog.SaveFile
        nameFilters: ["CSV 文件 (*.csv)"]
        onAccepted: serialModel.motor.exportCsv(selectedFile)
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: Theme.Theme.pagePadding
        spacing: Theme.Theme.spaceMd

        RowLayout {
            Layout.fillWidth: true
            spacing: Theme.Theme.spaceSm

            Components.SegmentedControl {
                objectName: "motorSpeedPresetSegment"
                items: ["20 cm/s", "30 cm/s", "40 cm/s"]
                currentIndex: 0
                equalWidth: false
                onSelected: function(idx) {
                    const speeds = ["20", "30", "40"]
                    targetSpeedField.text = speeds[idx]
                    if (page.controls.canTarget) {
                        serialModel.motorControl.target(speeds[idx], speeds[idx], true)
                    }
                }
            }

            Components.CompactField {
                id: targetSpeedField
                objectName: "motorTargetSpeedField"
                label: "目标"
                text: "20"
                fieldWidth: 68
                onAccepted: {
                    if (page.controls.canTarget) {
                        serialModel.motorControl.target(String(text), String(text), true)
                    }
                }
            }

            Components.ActionButton {
                objectName: "motorStartButton"
                text: "启动"
                variant: "primary"
                enabled: page.controls.canStart
                onClicked: serialModel.motorControl.start()
            }

            Item { Layout.fillWidth: true }

            Components.ActionButton {
                objectName: "motorExportCsvButton"
                text: "导出 CSV"
                variant: "ghost"
                enabled: page.summary.hasPlotData === true
                onClicked: exportDialog.open()
            }
        }

        Rectangle {
            objectName: "motorControlMessageBanner"
            Layout.fillWidth: true
            visible: Boolean(page.controls.message) || Boolean(page.controls.saveStatus)
            implicitHeight: 30
            radius: Theme.Theme.radiusSmall
            color: Theme.Theme.accentSoft
            border.width: 1
            border.color: Theme.Theme.border
            Text {
                anchors.verticalCenter: parent.verticalCenter
                anchors.left: parent.left
                anchors.right: parent.right
                anchors.leftMargin: 10
                anchors.rightMargin: 10
                elide: Text.ElideRight
                text: {
                    const msg = String(page.controls.message || "")
                    const save = String(page.controls.saveStatus || "")
                    return save && msg && save !== msg ? (msg + " · " + save) : (save || msg)
                }
                color: Theme.Theme.text
                font.family: Theme.Theme.fontBody
                font.pixelSize: Theme.Theme.fontCaption
            }
        }

        Rectangle {
            Layout.fillWidth: true
            visible: Boolean(page.controls.encoderCprMismatch)
            implicitHeight: 32
            radius: Theme.Theme.radiusSmall
            color: Theme.Theme.warningSoft
            border.width: 1
            border.color: Theme.Theme.warning
            Text {
                anchors.verticalCenter: parent.verticalCenter
                anchors.left: parent.left
                anchors.leftMargin: 10
                text: String(page.controls.encoderCprStatus || "")
                color: Theme.Theme.warning
                font.family: Theme.Theme.fontBody
                font.pixelSize: Theme.Theme.fontCaption
            }
        }

        RowLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: Theme.Theme.spaceMd

            MotorChartCanvas {
                Layout.fillWidth: true
                Layout.fillHeight: true
                summary: page.summary
                controls: page.controls
                connected: serialModel.connected
            }

            Components.SurfaceCard {
                Layout.preferredWidth: 340
                Layout.fillHeight: true
                padding: 12

                Components.SegmentedControl {
                    objectName: "motorInspectorSegment"
                    Layout.fillWidth: true
                    items: ["一键标定", "参数微调"]
                    currentIndex: page.inspectorTab
                    onSelected: function(idx) { page.inspectorTab = idx }
                }

                StackLayout {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    currentIndex: page.inspectorTab

                    MotorWizardPanel {
                        summary: page.summary
                        controls: page.controls
                    }

                    MotorTuningPanel {
                        controls: page.controls
                    }
                }
            }
        }
    }
}
