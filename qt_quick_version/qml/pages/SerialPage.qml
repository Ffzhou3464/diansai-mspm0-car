import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import "../theme" as Theme
import "../components"

Item {
    id: page
    objectName: "serialPage"
    property string sendMode: "UTF-8"
    property string lineEnding: "无"
    property string pendingText: ""
    property string filterPartialLine: ""
    property bool hideHighRate: false
    property int skippedCharacters: 0
    property bool followLatest: true
    property var sendHistory: []
    property int sendHistoryIndex: 0
    property string sendHistoryDraft: ""

    function filterDisplayChunk(chunk) {
        if (!page.hideHighRate) {
            const pending = page.filterPartialLine
            page.filterPartialLine = ""
            return pending + chunk
        }
        const lines = (page.filterPartialLine + chunk).split("\n")
        page.filterPartialLine = lines.pop()
        return lines.filter(line => !line.startsWith("IMU,")
                                   && !line.startsWith("MPID,")
                                   && !line.startsWith("MODOM,")
                                   && !line.startsWith("MTRK,")
                                   && !line.startsWith("MSEQ,")
                                   && !line.startsWith("GRAY "))
                     .map(line => line + "\n").join("")
    }

    function rememberSend(value) {
        if (page.sendHistory.length === 0
                || page.sendHistory[page.sendHistory.length - 1] !== value) {
            page.sendHistory.push(value)
            if (page.sendHistory.length > 25)
                page.sendHistory.shift()
        }
        page.sendHistoryIndex = page.sendHistory.length
        page.sendHistoryDraft = ""
    }

    function sendCurrent() {
        const value = sendInput.text
        serialModel.send(value, page.sendMode, page.lineEnding)
        if (serialModel.connected && value.trim().length > 0)
            page.rememberSend(value)
    }

    function moveSendHistory(direction) {
        if (page.sendHistory.length === 0)
            return
        if (direction < 0) {
            if (page.sendHistoryIndex === page.sendHistory.length)
                page.sendHistoryDraft = sendInput.text
            page.sendHistoryIndex = Math.max(0, page.sendHistoryIndex - 1)
            sendInput.text = page.sendHistory[page.sendHistoryIndex]
        } else if (page.sendHistoryIndex < page.sendHistory.length) {
            page.sendHistoryIndex += 1
            sendInput.text = page.sendHistoryIndex === page.sendHistory.length
                             ? page.sendHistoryDraft : page.sendHistory[page.sendHistoryIndex]
        }
        sendInput.cursorPosition = sendInput.text.length
    }

    function flushDisplay() {
        if (!page.visible || serialModel.displayPaused)
            return
        // 翻阅或选择文本期间冻结显示；原始字节仍由后台完整落盘。
        if (!page.followLatest || terminal.selectionStart !== terminal.selectionEnd)
            return
        if (!page.pendingText.length)
            return
        const prefix = page.skippedCharacters > 0
                     ? "\n[显示提示] 缓冲已保留最新内容，较早的 " + page.skippedCharacters
                       + " 个字符请在原始日志中查看。\n" : ""
        const chunk = prefix + page.pendingText
        page.pendingText = ""
        page.skippedCharacters = 0
        terminal.appendChunk(chunk)
    }

    function restoreFollowAtBottom() {
        const verticalBar = scroll.ScrollBar.vertical
        if (verticalBar.position + verticalBar.size >= 0.999
                && terminal.selectionStart === terminal.selectionEnd)
            page.followLatest = true
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: Theme.Theme.pagePadding
        spacing: 12

        RowLayout {
            Layout.fillWidth: true
            Text {
                text: "串口调试"
                color: Theme.Theme.text
                font.family: AppFonts.ui
                font.pointSize: 20
                font.weight: Font.DemiBold
            }
            StatusBadge {
                label: serialModel.demoMode ? "离线模拟"
                       : serialModel.connecting ? "连接中"
                       : serialModel.connected ? "已连接" : "未连接"
                tone: serialModel.connected ? Theme.Theme.success
                      : serialModel.demoMode ? Theme.Theme.accent : Theme.Theme.secondary
                active: serialModel.connected || serialModel.demoMode
            }
            Item { Layout.fillWidth: true }
            CheckBox {
                text: "隐藏高频遥测"
                checked: page.hideHighRate
                onToggled: page.hideHighRate = checked
            }
            Text {
                visible: page.hideHighRate
                text: "已隐藏高频遥测刷屏"
                color: Theme.Theme.accent
                font.family: AppFonts.ui
                font.pointSize: 8
                elide: Text.ElideRight
                Layout.maximumWidth: 150
            }
            CheckBox {
                text: "跟随最新"
                checked: page.followLatest
                onToggled: page.followLatest = checked
            }
            ThemedButton {
                text: serialModel.displayPaused ? "继续显示" : "暂停显示"
                onClicked: serialModel.setDisplayPaused(!serialModel.displayPaused)
            }
            ThemedButton {
                text: "清空终端"
                onClicked: {
                    page.pendingText = ""
                    page.filterPartialLine = ""
                    page.skippedCharacters = 0
                    terminal.clear()
                }
            }
            ThemedButton {
                text: "打开日志目录"
                onClicked: serialModel.openLogs()
            }
            ThemedButton {
                objectName: "clearLogsButton"
                text: serialModel.logCleanupBusy ? "正在清理日志…" : "清理全部日志"
                enabled: !serialModel.logCleanupBusy && !serialModel.demoMode
                onClicked: clearLogsDialog.open()
            }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.fillHeight: true
            Layout.minimumHeight: 300
            radius: Theme.Theme.radiusCard
            color: Theme.Theme.plotArea
            border.width: 1
            border.color: Theme.Theme.border

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 14
                spacing: 8

                RowLayout {
                    Layout.fillWidth: true
                    Text {
                        text: "实时接收"
                        color: Theme.Theme.text
                        font.family: AppFonts.ui
                        font.pointSize: 10
                        font.weight: Font.DemiBold
                    }
                    Text {
                        text: serialModel.displayPaused ? "显示已暂停 · 接收与记录继续"
                              : !page.followLatest ? "正在翻阅 · 勾选跟随最新恢复刷新"
                              : "每 100 ms 合并显示"
                        color: serialModel.displayPaused ? Theme.Theme.warning : Theme.Theme.secondary
                        font.family: AppFonts.ui
                        font.pointSize: 8
                    }
                    Item { Layout.fillWidth: true }
                    Text {
                        text: "RX " + serialModel.rxBytes + " B"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                    Text {
                        text: "TX " + serialModel.txBytes + " B"
                        color: Theme.Theme.secondary
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                    Text {
                        text: (serialModel.rxRate / 1024).toFixed(1) + " KB/s"
                        color: Theme.Theme.accent
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                }

                ScrollView {
                    id: scroll
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    clip: true

                    TextArea {
                        id: terminal
                        objectName: "serialTerminal"
                        readOnly: true
                        selectByMouse: true
                        wrapMode: TextEdit.NoWrap
                        textFormat: TextEdit.PlainText
                        color: "#172334"
                        selectionColor: "#2563EB"
                        selectedTextColor: "#FFFFFF"
                        font.family: AppFonts.mono
                        font.pointSize: 9
                        placeholderText: serialModel.demoMode
                                        ? "离线预览：终端没有连接设备"
                                        : "连接设备后，接收内容会显示在这里"
                        placeholderTextColor: Theme.Theme.muted
                        background: Rectangle { color: "transparent" }

                        function appendChunk(chunk) {
                            const flick = scroll.contentItem
                            insert(length, chunk)
                            if (length > 120000) {
                                const plain = text
                                const cut = Math.max(0, plain.length - 80000)
                                const boundary = plain.indexOf("\n", cut)
                                remove(0, boundary >= 0 ? boundary + 1 : cut)
                            }
                            if (page.followLatest)
                                Qt.callLater(function() {
                                    if (page.followLatest)
                                        flick.contentY = Math.max(0, flick.contentHeight - flick.height)
                                })
                        }

                        onSelectionStartChanged: page.restoreFollowAtBottom()
                        onSelectionEndChanged: page.restoreFollowAtBottom()
                    }
                }
            }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: 154
            radius: Theme.Theme.radiusCard
            color: Theme.Theme.surface
            border.width: 1
            border.color: Theme.Theme.border

            ColumnLayout {
                anchors.fill: parent
                anchors.margins: 13
                spacing: 8

                RowLayout {
                    Text {
                        text: "发送数据"
                        color: Theme.Theme.text
                        font.family: AppFonts.ui
                        font.pointSize: 10
                        font.weight: Font.DemiBold
                    }
                    ThemedComboBox {
                        Layout.preferredWidth: 98
                        Layout.minimumWidth: 98
                        model: ["UTF-8", "HEX"]
                        currentIndex: page.sendMode === "HEX" ? 1 : 0
                        onActivated: page.sendMode = currentText
                    }
                    ThemedComboBox {
                        Layout.preferredWidth: 96
                        Layout.minimumWidth: 96
                        model: ["无", "LF", "CRLF"]
                        currentIndex: ["无", "LF", "CRLF"].indexOf(page.lineEnding)
                        onActivated: page.lineEnding = currentText
                    }
                    Item { Layout.fillWidth: true }
                    Text {
                        text: serialModel.logPath.length > 0
                              ? "日志：" + serialModel.logPath
                              : "JSONL + RX 原始字节日志"
                        color: Theme.Theme.muted
                        font.family: AppFonts.mono
                        font.pointSize: 7
                        elide: Text.ElideMiddle
                        Layout.maximumWidth: 500
                    }
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 6
                    Repeater {
                        model: [
                            { label: "查询状态 (STATUS)", command: "STATUS" },
                            { label: "存储状态 (GETSTORE)", command: "GETSTORE" },
                            { label: "编码器计数 (GETENC)", command: "GETENC" },
                            { label: "IMU 状态 (ICAL,STATUS)", command: "ICAL,STATUS" }
                        ]
                        delegate: ThemedButton {
                            required property var modelData
                            text: modelData.label
                            enabled: serialModel.connected
                            onClicked: modelData.command === "ICAL,STATUS"
                                       ? serialModel.calibration.query()
                                       : serialModel.motorControl.sendMotorQuery(modelData.command)
                        }
                    }
                    Item { Layout.fillWidth: true }
                }

                RowLayout {
                    Layout.fillWidth: true
                    ThemedTextField {
                        id: sendInput
                        Layout.fillWidth: true
                        placeholderText: page.sendMode === "HEX"
                                         ? "输入十六进制字节，例如：AA 55 01（Enter 发送 · ↑/↓ 历史记录）"
                                         : "输入要发送的 UTF-8 文本（Enter 发送 · ↑/↓ 历史记录）"
                        font.family: page.sendMode === "HEX" ? AppFonts.mono : AppFonts.ui
                        font.pointSize: 9
                        onAccepted: page.sendCurrent()
                        Keys.onPressed: function(event) {
                            if (event.key === Qt.Key_Up) {
                                page.moveSendHistory(-1)
                                event.accepted = true
                            } else if (event.key === Qt.Key_Down) {
                                page.moveSendHistory(1)
                                event.accepted = true
                            }
                        }
                    }
                    ThemedButton {
                        text: "发送"
                        highlighted: true
                        enabled: serialModel.connected
                        onClicked: page.sendCurrent()
                    }
                }
            }
        }
    }

    Dialog {
        id: clearLogsDialog
        objectName: "clearLogsDialog"
        title: "清理全部串口日志"
        anchors.centerIn: Overlay.overlay
        width: Math.min(460, page.width - 32)
        modal: true
        closePolicy: Popup.CloseOnEscape
        standardButtons: Dialog.Ok | Dialog.Cancel
        onAccepted: serialModel.clearLogs()

        contentItem: Label {
            text: "确认后将永久删除上位机日志目录中的串口日志和采集诊断记录。"
                  + (serialModel.connected ? "\n当前连接将从新日志文件继续记录。" : "")
            wrapMode: Text.Wrap
        }
    }

    Connections {
        target: serialModel
        function onDisplayText(text) {
            if (!serialModel.displayPaused) {
                page.pendingText += page.filterDisplayChunk(text)
                if (page.pendingText.length > 100000) {
                    const cut = page.pendingText.length - 100000
                    page.skippedCharacters += cut
                    page.pendingText = page.pendingText.slice(cut)
                }
            }
        }
    }

    // 鼠标向上滚动即进入阅读模式，避免新数据将视图抢回底部。
    WheelHandler {
        parent: scroll
        target: null
        onWheel: function(event) {
            if (event.angleDelta.y > 0)
                page.followLatest = false
            event.accepted = false
        }
    }

    Connections {
        target: scroll.contentItem
        function onMovementStarted() { page.followLatest = false }
        function onMovementEnded() { page.restoreFollowAtBottom() }
    }

    Connections {
        target: scroll.ScrollBar.vertical
        function onPositionChanged() { page.restoreFollowAtBottom() }
        function onSizeChanged() { page.restoreFollowAtBottom() }
    }

    Timer {
        interval: 100
        repeat: true
        running: page.visible
        onTriggered: page.flushDisplay()
    }
}
