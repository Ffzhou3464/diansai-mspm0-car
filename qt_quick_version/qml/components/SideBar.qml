import QtQuick
import QtQuick.Layouts
import "../theme" as Theme

Rectangle {
    id: sidebar
    signal pageSelected(int index)
    property int currentIndex: 0

    Shortcut {
        objectName: "serialToggleShortcut"
        sequence: "Ctrl+D"
        context: Qt.WindowShortcut
        enabled: !serialModel.demoMode
        onActivated: serialModel.connected || serialModel.connecting
                     ? serialModel.closePort()
                     : serialModel.openPort(serialModel.selectedPort, serialModel.baudRate)
    }

    Shortcut {
        objectName: "globalMotorStopShortcut"
        sequence: "F12"
        context: Qt.ApplicationShortcut
        enabled: motorStop.enabled
        autoRepeat: false
        onActivated: motorStop.click()
    }

    Layout.preferredWidth: 220
    Layout.minimumWidth: 200
    Layout.fillHeight: true
    color: Theme.Theme.navigation
    border.color: Theme.Theme.border
    border.width: 1

    ColumnLayout {
        anchors.fill: parent
        anchors.leftMargin: 16
        anchors.rightMargin: 16
        anchors.topMargin: 14
        anchors.bottomMargin: 14
        spacing: 10

        RowLayout {
            Layout.fillWidth: true
            spacing: 12
            Rectangle {
                Layout.preferredWidth: 38
                Layout.preferredHeight: 38
                radius: 10
                color: "transparent"
                border.width: 0
                Image {
                    anchors.fill: parent
                    source: "../../assets/app_icon.svg"
                    sourceSize: Qt.size(38, 38)
                    fillMode: Image.PreserveAspectFit
                    smooth: true
                    Accessible.ignored: true
                }
            }
            ColumnLayout {
                Layout.fillWidth: true
                spacing: 1
                Text {
                    text: "咕咕嘎嘎"
                    color: Theme.Theme.text
                    font.family: AppFonts.ui
                    font.pointSize: 12
                    font.weight: Font.DemiBold
                }
                Text {
                    text: "GUGUGAGA ROVER"
                    color: Theme.Theme.muted
                    font.family: AppFonts.mono
                    font.pointSize: 7
                    font.letterSpacing: 0.7
                }
            }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: connectionControls.implicitHeight + 20
            radius: 9
            color: Theme.Theme.surface
            border.width: 1
            border.color: Theme.Theme.border

            ColumnLayout {
                id: connectionControls
                anchors.left: parent.left
                anchors.right: parent.right
                anchors.top: parent.top
                anchors.margins: 10
                spacing: 5

                Text {
                    text: "设备连接"
                    color: Theme.Theme.text
                    font.family: AppFonts.ui
                    font.pointSize: 10
                    font.weight: Font.DemiBold
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 4
                    ThemedComboBox {
                        id: portBox
                        Layout.fillWidth: true
                        model: serialModel.ports
                        currentIndex: serialModel.ports.indexOf(serialModel.selectedPort)
                        displayText: currentIndex < 0 ? "选择串口" : currentText
                        enabled: !serialModel.connected && !serialModel.connecting && !serialModel.demoMode
                        onActivated: serialModel.setSelectedPort(currentText)
                    }
                    Connections {
                        target: portBox.popup
                        function onAboutToShow() {
                            if (!serialModel.connected && !serialModel.connecting
                                    && !serialModel.demoMode)
                                serialModel.refreshPorts()
                        }
                    }
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 5
                    ThemedComboBox {
                        Layout.fillWidth: true
                        model: serialModel.baudOptions
                        currentIndex: Math.max(0, serialModel.baudOptions.indexOf(String(serialModel.baudRate)))
                        enabled: !serialModel.connected && !serialModel.connecting && !serialModel.demoMode
                        onActivated: serialModel.setBaudRate(Number(currentText))
                    }
                    ThemedButton {
                        text: "刷新"
                        Layout.preferredWidth: 54
                        Layout.minimumWidth: 54
                        enabled: !serialModel.connected && !serialModel.connecting && !serialModel.demoMode
                        onClicked: serialModel.refreshPorts()
                    }
                }

                RowLayout {
                    Layout.fillWidth: true
                    spacing: 5
                    ThemedButton {
                        Layout.fillWidth: true
                        text: serialModel.connecting ? "连接中" : "连接"
                        enabled: !serialModel.connected && !serialModel.connecting && !serialModel.demoMode
                        highlighted: true
                        onClicked: serialModel.openPort(serialModel.selectedPort, serialModel.baudRate)
                    }
                    ThemedButton {
                        Layout.fillWidth: true
                        text: "断开"
                        enabled: serialModel.connected || serialModel.connecting
                        onClicked: serialModel.closePort()
                    }
                }
                Text {
                    Layout.fillWidth: true
                    text: (serialModel.demoMode ? "离线模拟" : serialModel.statusText) + " · 8N1"
                    color: serialModel.connected ? Theme.Theme.success : Theme.Theme.secondary
                    font.family: AppFonts.ui
                    font.pointSize: 8
                    elide: Text.ElideRight
                }
            }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: 1
            color: Theme.Theme.border
        }

        Text {
            text: "工作区"
            color: Theme.Theme.muted
            font.family: AppFonts.ui
            font.pointSize: 8
            font.weight: Font.DemiBold
            leftPadding: 4
        }

        NavItem {
            label: "串口调试"
            glyph: "RX"
            shortcutHint: "Ctrl+1"
            current: sidebar.currentIndex === 0
            onClicked: sidebar.pageSelected(0)
        }

        NavItem {
            label: "IMU 监控"
            glyph: "IMU"
            shortcutHint: "Ctrl+2"
            current: sidebar.currentIndex === 1
            indicatorColor: serialModel.calibration.status.state === "采样中"
                            ? Theme.Theme.accent : "transparent"
            onClicked: sidebar.pageSelected(1)
        }

        NavItem {
            label: "电机 PID"
            glyph: "PID"
            shortcutHint: "Ctrl+3"
            current: sidebar.currentIndex === 2
            indicatorColor: serialModel.motorControl.view.statusKnown
                            && serialModel.motorControl.view.board.run
                            ? Theme.Theme.warning : "transparent"
            onClicked: sidebar.pageSelected(2)
        }

        NavItem {
            objectName: "grayscaleNavigation"
            label: "灰度循迹"
            glyph: "8路"
            shortcutHint: "Ctrl+4"
            current: sidebar.currentIndex === 3
            onClicked: sidebar.pageSelected(3)
        }

        NavItem {
            objectName: "motionNavigation"
            label: "综合测试"
            glyph: "综合"
            shortcutHint: "Ctrl+5"
            current: sidebar.currentIndex === 4
            indicatorColor: serialModel.motor.summary.motionActive
                            ? Theme.Theme.accent : "transparent"
            onClicked: sidebar.pageSelected(4)
        }

        Item { Layout.fillHeight: true }

        ThemedButton {
            id: motorStop
            objectName: "globalMotorStopButton"
            Layout.fillWidth: true
            text: "电机急停  ·  F12"
            danger: true
            enabled: serialModel.connected && serialModel.motorControl.view.connected
            onClicked: {
                serialModel.motorControl.stop()
                serialModel.notifyUser("已请求停止电机，等待板端确认")
            }
        }

        Text {
            Layout.fillWidth: true
            text: "v2.4 · 咕咕嘎嘎"
            color: Theme.Theme.muted
            font.family: AppFonts.ui
            font.pointSize: 7
            horizontalAlignment: Text.AlignHCenter
            elide: Text.ElideRight
        }
    }
}
