import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "theme" as Theme
import "components" as Components
import "pages" as Pages
import "motor" as Motor
import "motion" as Motion

ApplicationWindow {
    id: root
    visible: true
    width: 1180
    height: 760
    minimumWidth: 1024
    minimumHeight: 680
    title: "咕咕嘎嘎 · 控制台"
    color: Theme.Theme.background

    property int currentTab: 0
    readonly property var navItems: ["电机与标定", "运动与循迹", "姿态与校准", "串口与传感"]

    Shortcut {
        sequence: "Space"
        enabled: serialModel.connected && !(root.activeFocusItem instanceof TextInput)
        onActivated: serialModel.motorControl.stop()
    }

    Shortcut {
        sequence: "F12"
        enabled: serialModel.connected
        onActivated: serialModel.motorControl.stop()
    }

    RowLayout {
        anchors.fill: parent
        spacing: 0

        // 左侧 176px 固定导航栏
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

                // 品牌区
                Text {
                    text: "咕咕嘎嘎 · 控制台"
                    color: Theme.Theme.text
                    font.family: Theme.Theme.fontBody
                    font.pixelSize: Theme.Theme.fontTitle
                    font.weight: Font.Bold
                    Layout.fillWidth: true
                }

                // 紧凑串口连接区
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
                        onActivated: serialModel.selectPort(currentText)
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
                                serialModel.closePort()
                            } else {
                                serialModel.openPort(serialModel.selectedPort, serialModel.baudRate)
                            }
                        }
                    }
                }

                Rectangle {
                    Layout.fillWidth: true
                    height: 1
                    color: Theme.Theme.border
                }

                // 4 项主导航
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
                                color: active ? Theme.Theme.surface
                                              : (parent.hovered ? Theme.Theme.surfaceHover : "transparent")
                                border.width: active ? 1 : 0
                                border.color: Theme.Theme.border
                            }
                        }
                    }
                }

                Item { Layout.fillHeight: true }
            }
        }

        // 右侧主体：固定 GlobalStatusBar + 页面容器
        ColumnLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 0

            Components.GlobalStatusBar {
                Layout.fillWidth: true
                connected: serialModel.connected
                portText: serialModel.connected ? serialModel.selectedPort : "未连接"
                imuReady: imuModel.ready
                turnInverted: Boolean(serialModel.motorControl.view.headingInvert)
                flashSaved: serialModel.motorControl.view.flashSyncStatus === "已同步"
                grayscaleStatus: serialModel.grayscale.status
                onEmergencyStop: serialModel.motorControl.stop()
            }

            StackLayout {
                id: pageStack
                objectName: "mainPageStack"
                Layout.fillWidth: true
                Layout.fillHeight: true
                currentIndex: root.currentTab

                Motor.MotorPage { id: motorPage }
                Motion.MotionPage { id: motionPage }
                Pages.ImuPage { id: imuPage }

                // 第 4 页：串口与传感（分段切换 SerialPage / GrayscalePage）
                ColumnLayout {
                    spacing: 0
                    Rectangle {
                        Layout.fillWidth: true
                        implicitHeight: 42
                        color: Theme.Theme.background
                        RowLayout {
                            anchors.fill: parent
                            anchors.leftMargin: Theme.Theme.space
                            anchors.rightMargin: Theme.Theme.space
                            Components.SegmentedControl {
                                id: sensorSegment
                                objectName: "sensorSegmentControl"
                                items: ["串口调试", "灰度传感"]
                                currentIndex: 0
                                equalWidth: false
                            }
                            Item { Layout.fillWidth: true }
                        }
                    }
                    StackLayout {
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        currentIndex: sensorSegment.currentIndex
                        Pages.SerialPage { id: serialPage }
                        Pages.GrayscalePage { id: grayscalePage }
                    }
                }
            }
        }
    }
}
