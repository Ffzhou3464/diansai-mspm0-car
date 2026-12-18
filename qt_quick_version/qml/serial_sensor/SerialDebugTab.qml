import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme
import "../components" as Components

ColumnLayout {
    id: root
    property bool hideHighFreq: true
    property bool followLatest: true

    function appendLog(text) {
        if (!text) return
        if (root.hideHighFreq) {
            const lines = text.split("\n").filter(function(l) {
                return !(l.startsWith("MPID,") || l.startsWith("IMU,") || l.startsWith("GRAY,") || l.startsWith("MODOM,"))
            })
            if (lines.length === 0) return
            terminalArea.append(lines.join("\n"))
        } else {
            terminalArea.append(text.trimEnd())
        }
        if (root.followLatest) {
            terminalArea.cursorPosition = terminalArea.length
        }
    }

    Connections {
        target: serialModel
        function onDisplayText(text) {
            if (!serialModel.displayPaused) {
                root.appendLog(text)
            }
        }
    }

    Dialog {
        id: clearLogsDialog
        objectName: "serialClearLogsDialog"
        title: "确认清理日志"
        modal: true
        standardButtons: Dialog.Ok | Dialog.Cancel
        onAccepted: serialModel.clearLogs()
        contentItem: Text {
            text: "将清理全部历史串口日志文件" + (serialModel.connected ? "\n当前连接将从新日志文件继续记录。" : "")
            color: Theme.Theme.text
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontText
        }
    }

    spacing: Theme.Theme.spaceSm

    // 顶部工具条
    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm

        CheckBox {
            objectName: "serialHideTelemetryCheck"
            text: "隐藏高频遥测"
            checked: root.hideHighFreq
            onToggled: root.hideHighFreq = checked
        }
        CheckBox {
            objectName: "serialFollowLatestCheck"
            text: "跟随最新"
            checked: root.followLatest
            onToggled: root.followLatest = checked
        }
        Components.ActionButton {
            objectName: "serialClearTerminalButton"
            text: "清空终端"
            variant: "ghost"
            onClicked: terminalArea.clear()
        }
        Components.ActionButton {
            objectName: "serialOpenLogsButton"
            text: "打开日志目录"
            variant: "ghost"
            onClicked: serialModel.openLogs()
        }
        Components.ActionButton {
            objectName: "serialClearLogsButton"
            text: serialModel.logCleanupBusy ? "清理中…" : "清理日志"
            variant: "ghost"
            enabled: !serialModel.logCleanupBusy && !serialModel.demoMode
            onClicked: clearLogsDialog.open()
        }
        Item { Layout.fillWidth: true }
        Text {
            text: "RX " + serialModel.rxBytes + " B · TX " + serialModel.txBytes + " B"
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
        }
    }

    // 实时等宽终端区
    Components.SurfaceCard {
        Layout.fillWidth: true
        Layout.fillHeight: true
        padding: 8
        ScrollView {
            Layout.fillWidth: true
            Layout.fillHeight: true
            TextArea {
                id: terminalArea
                objectName: "serialTerminalArea"
                readOnly: true
                wrapMode: TextArea.WrapAnywhere
                font.family: Theme.Theme.fontMono
                font.pixelSize: Theme.Theme.fontCaption
                color: Theme.Theme.text
                background: Item {}
            }
        }
    }

    // 底部发送区
    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm

        TextField {
            id: sendInput
            objectName: "serialSendInput"
            Layout.fillWidth: true
            Layout.preferredHeight: Theme.Theme.controlHeight
            placeholderText: "输入指令（默认 UTF-8 + LF）"
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontText
            onAccepted: sendBtn.clicked()
        }

        Components.ActionButton {
            id: sendBtn
            objectName: "serialSendButton"
            text: "发送"
            variant: "primary"
            enabled: serialModel.connected
            onClicked: {
                if (sendInput.text.trim().length > 0) {
                    serialModel.send(sendInput.text, "UTF-8", "LF")
                }
            }
        }
    }
}
