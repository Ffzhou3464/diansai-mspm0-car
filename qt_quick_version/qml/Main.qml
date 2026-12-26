import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "theme" as Theme
import "components" as Components
import "motor" as Motor
import "motion" as Motion
import "imu" as Imu
import "serial_sensor" as SerialSensor
import "competition_h" as CompetitionH

ApplicationWindow {
    id: root
    visible: true
    width: typeof appRuntime !== "undefined" && appRuntime ? appRuntime.windowWidth : 1180
    height: typeof appRuntime !== "undefined" && appRuntime ? appRuntime.windowHeight : 760
    minimumWidth: 1024
    minimumHeight: 680
    title: "TraceLine · 迹线"
    color: Theme.Theme.background
    palette.window: Theme.Theme.background
    palette.windowText: Theme.Theme.text
    palette.base: Theme.Theme.surface
    palette.text: Theme.Theme.text
    palette.button: Theme.Theme.surface
    palette.buttonText: Theme.Theme.text
    palette.highlight: Theme.Theme.accent
    palette.highlightedText: "#FFFFFF"
    Component.onCompleted: {
        if (typeof appRuntime !== "undefined" && appRuntime) Theme.Theme.darkMode = appRuntime.darkMode
    }

    property int currentTab: 0
    property bool forceCloseApproved: false
    property string toastMessage: ""
    readonly property var navItems: ["电机与标定", "运动与循迹", "姿态与校准", "串口与传感", "26电赛H题", "自定义指令", "24电赛"]

    function showToast(msg) { if (!msg) return; toastMessage = msg; toastTimer.restart() }
    Timer { id: toastTimer; interval: 3000; onTriggered: root.toastMessage = "" }
    Connections { target: serialModel; function onNotification(msg) { root.showToast(msg) } }
    onClosing: function(close) {
        if (typeof appRuntime !== "undefined" && appRuntime)
            appRuntime.saveWindowState(root.x, root.y, root.width, root.height, root.visibility === Window.Maximized, root.currentTab)
        const active = serialModel.connected && (serialModel.motor.summary.motionActive || serialModel.motorControl.wizardState === "running")
        if (active && !root.forceCloseApproved) { close.accepted = false; closeConfirmDialog.open() }
    }

    Dialog {
        id: closeConfirmDialog
        objectName: "closeConfirmDialog"
        title: "安全退出确认"
        modal: true
        standardButtons: Dialog.Ok | Dialog.Cancel
        onAccepted: { serialModel.motorControl.stop(); root.forceCloseApproved = true; root.close() }
        contentItem: Text { text: "电机正在运行或标定进行中，是否急停并退出 TraceLine？"; color: Theme.Theme.text; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontText }
    }

    Dialog {
        id: aboutDialog
        objectName: "aboutDialog"
        title: "关于 TraceLine · 迹线"
        modal: true
        standardButtons: Dialog.Close
        contentItem: ColumnLayout {
            spacing: 8
            Text { text: "TraceLine · 迹线控制台  v" + (typeof appRuntime !== "undefined" && appRuntime ? appRuntime.appVersion : "1.0.0"); font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontSection; font.weight: Font.DemiBold; color: Theme.Theme.text }
            Text { text: "快捷键：Space / F12 急停 · Enter 确认当前参数"; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption; color: Theme.Theme.secondary }
            Components.ActionButton { text: "打开日志目录"; variant: "secondary"; onClicked: if (typeof appRuntime !== "undefined" && appRuntime) appRuntime.openLogDir() }
        }
    }

    Shortcut {
        sequence: "Space"
        enabled: serialModel.connected && !(root.activeFocusItem instanceof TextInput) && !(root.activeFocusItem instanceof TextEdit) && !(root.activeFocusItem instanceof AbstractButton) && !(root.activeFocusItem instanceof ComboBox)
        onActivated: serialModel.motorControl.stop()
    }
    Shortcut { sequence: "F12"; enabled: serialModel.connected; onActivated: serialModel.motorControl.stop() }

    ColumnLayout {
        anchors.fill: parent
        spacing: 0

        RowLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 0

            Rectangle {
                Layout.preferredWidth: 176
                Layout.fillHeight: true
                color: Theme.Theme.sidebar

                Rectangle {
                    anchors.top: parent.top
                    anchors.bottom: parent.bottom
                    anchors.right: parent.right
                    width: 1
                    color: Theme.Theme.border
                }

                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 12
                    spacing: 12

                    ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 6

                    ComboBox {
                        id: portBox
                        objectName: "sidebarPortBox"
                        Layout.fillWidth: true
                        Layout.preferredHeight: Theme.Theme.controlHeight
                        model: serialModel.ports
                        currentIndex: Math.max(0, serialModel.ports.indexOf(serialModel.selectedPort))
                        onActivated: serialModel.setSelectedPort(currentText)
                    }

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: 6
                        ComboBox {
                            id: baudBox
                            objectName: "sidebarBaudBox"
                            Layout.fillWidth: true
                            Layout.preferredHeight: Theme.Theme.controlHeight
                            model: serialModel.baudOptions
                            currentIndex: Math.max(0, serialModel.baudOptions.indexOf(String(serialModel.baudRate)))
                            onActivated: serialModel.setBaudRate(Number(currentText))
                        }
                        Components.ActionButton {
                            objectName: "sidebarRefreshButton"
                            text: "刷新"
                            variant: "secondary"
                            implicitWidth: 48
                            onClicked: serialModel.refreshPorts()
                        }
                    }

                    Components.ActionButton {
                        objectName: "sidebarConnectButton"
                        Layout.fillWidth: true
                        text: serialModel.connected ? "断开串口" : "连接串口"
                        variant: serialModel.connected ? "secondary" : "primary"
                        onClicked: {
                            if (serialModel.connected) {
                                if (serialModel.motor.summary.motionActive || serialModel.motorControl.h24Running || serialModel.motorControl.wizardState === "running") serialModel.motorControl.stop()
                                serialModel.closePort()
                            } else serialModel.openPort(serialModel.selectedPort, serialModel.baudRate)
                        }
                    }
                }

                Rectangle { Layout.fillWidth: true; height: 1; color: Theme.Theme.border }

                ColumnLayout {
                    Layout.fillWidth: true
                    spacing: 4
                    Repeater {
                        model: root.navItems
                        delegate: Button {
                            required property int index
                            required property string modelData
                            readonly property bool active: root.currentTab === index

                            objectName: "navTab_" + index
                            Layout.fillWidth: true
                            Layout.preferredHeight: 34
                            padding: 0
                            hoverEnabled: true
                            onClicked: root.currentTab = index

                            contentItem: Text {
                                text: modelData
                                leftPadding: 10
                                font.family: Theme.Theme.fontBody
                                font.pixelSize: Theme.Theme.fontText
                                font.weight: active ? Font.DemiBold : Font.Normal
                                color: active ? Theme.Theme.text : Theme.Theme.secondary
                                verticalAlignment: Text.AlignVCenter
                            }

                            background: Rectangle {
                                radius: Theme.Theme.radiusSmall
                                color: active ? Theme.Theme.surface : (parent.hovered ? Theme.Theme.surfaceHover : "transparent")
                                border.width: active ? 1 : 0
                                border.color: Theme.Theme.border
                            }
                        }
                    }
                }

                Item { Layout.fillHeight: true }

                Components.ActionButton {
                    objectName: "themeToggleButton"
                    Layout.fillWidth: true
                    text: Theme.Theme.darkMode ? "深色外观" : "浅色外观"
                    variant: "secondary"
                    onClicked: {
                        const next = !Theme.Theme.darkMode
                        Theme.Theme.darkMode = next
                        if (typeof appRuntime !== "undefined" && appRuntime) appRuntime.setDarkMode(next)
                    }
                }

                Components.ActionButton {
                    objectName: "aboutButton"
                    Layout.fillWidth: true
                    text: "关于 TraceLine"
                    variant: "ghost"
                    onClicked: aboutDialog.open()
                }
            }
        }

            StackLayout {
                id: pageStack
                objectName: "mainPageStack"
                Layout.fillWidth: true
                Layout.fillHeight: true
                currentIndex: root.currentTab

                Motor.MotorPage { id: motorPage }
                Motion.MotionPage { id: motionPage }
                Imu.ImuPage { id: imuPage }
                SerialSensor.SerialSensorPage { id: serialSensorPage }
                CompetitionH.CompetitionHPage {
                    id: competitionHPage
                    onToastRequested: function(msg) { root.showToast(msg) }
                }
                CustomCommandPage {
                    id: customCommandPage
                    onToastRequested: function(msg) { root.showToast(msg) }
                }
                H24Page {
                    id: h24Page
                    onToastRequested: function(msg) { root.showToast(msg) }
                }
            }
        }

        Components.GlobalStatusBar {
            Layout.fillWidth: true
            connected: serialModel.connected
            portText: serialModel.connected ? serialModel.selectedPort : "未连接"
            imuReady: imuModel.ready
            turnInverted: Boolean(serialModel.motor.summary.turnProbeHeadingInvert)
            flashSaved: serialModel.motorControl.view.flashSyncStatus === "已存 Flash"
            grayscaleStatus: serialModel.grayscale.snapshot.status
            onEmergencyStop: serialModel.motorControl.stop()
        }
    }

    // 右上角 Toast 轻提示条
    Rectangle {
        id: toastBanner
        objectName: "toastBanner"
        visible: root.toastMessage.length > 0
        anchors.top: parent.top
        anchors.right: parent.right
        anchors.topMargin: 12
        anchors.rightMargin: 16
        width: Math.min(360, toastText.implicitWidth + 24)
        height: 32
        radius: Theme.Theme.radiusSmall
        color: Theme.Theme.segmentActive
        z: 100
        Text {
            id: toastText
            anchors.centerIn: parent
            text: root.toastMessage
            color: "#FFFFFF"
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontCaption
        }
    }
}
