import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import "theme" as Theme
import "components"
import "pages"

ApplicationWindow {
    id: window
    visible: true
    width: 1500
    height: 980
    minimumWidth: 1180
    minimumHeight: 760
    title: "咕咕嘎嘎 · MSPM0 智能车控制台"
    color: Theme.Theme.background
    palette.window: Theme.Theme.background
    palette.windowText: Theme.Theme.text
    palette.base: Theme.Theme.plotArea
    palette.alternateBase: Theme.Theme.surface
    palette.text: Theme.Theme.text
    palette.button: Theme.Theme.raised
    palette.buttonText: Theme.Theme.text
    palette.highlight: Theme.Theme.accent
    palette.highlightedText: "#FFFFFF"
    palette.placeholderText: Theme.Theme.muted
    property int currentPage: 0
    readonly property color notificationTone: {
        if (messageHasAny(["失败", "错误", "超限", "超时", "拒绝"]))
            return Theme.Theme.error
        if (messageHasAny(["警告", "未保存", "断开"]))
            return Theme.Theme.warning
        if (messageHasAny(["已连接", "已保存", "已导出", "已清理", "完成"]))
            return Theme.Theme.success
        return Theme.Theme.accent
    }

    function messageHasAny(words) {
        for (let index = 0; index < words.length; ++index) {
            if (toast.message.indexOf(words[index]) >= 0)
                return true
        }
        return false
    }

    Shortcut {
        objectName: "serialPageShortcut"
        sequence: "Ctrl+1"
        context: Qt.WindowShortcut
        onActivated: window.currentPage = 0
    }
    Shortcut {
        objectName: "imuPageShortcut"
        sequence: "Ctrl+2"
        context: Qt.WindowShortcut
        onActivated: window.currentPage = 1
    }
    Shortcut {
        objectName: "motorPageShortcut"
        sequence: "Ctrl+3"
        context: Qt.WindowShortcut
        onActivated: window.currentPage = 2
    }
    Shortcut {
        objectName: "grayscalePageShortcut"
        sequence: "Ctrl+4"
        context: Qt.WindowShortcut
        onActivated: window.currentPage = 3
    }
    Shortcut {
        objectName: "motionPageShortcut"
        sequence: "Ctrl+5"
        context: Qt.WindowShortcut
        onActivated: window.currentPage = 4
    }

    RowLayout {
        anchors.fill: parent
        spacing: 0

        SideBar {
            id: navigation
            currentIndex: window.currentPage
            onPageSelected: function(index) { window.currentPage = index }
        }

        ColumnLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 0

            StackLayout {
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.leftMargin: 22
                Layout.rightMargin: 22
                Layout.bottomMargin: 8
                currentIndex: window.currentPage

                SerialPage { }
                ImuPage { }
                MotorPage { }
                GrayscalePage { }
                MotionPage {
                    onNavigateToPage: function(index) { window.currentPage = index }
                }
            }

            Rectangle {
                Layout.fillWidth: true
                Layout.preferredHeight: 34
                color: Theme.Theme.navigation
                border.color: Theme.Theme.border
                border.width: 1

                RowLayout {
                    anchors.fill: parent
                    anchors.leftMargin: 22
                    anchors.rightMargin: 22
                    spacing: 16
                    Text {
                        text: serialModel.statusText
                        color: serialModel.connected ? Theme.Theme.success : Theme.Theme.secondary
                        font.family: AppFonts.ui
                        font.pointSize: 8
                        Layout.maximumWidth: 380
                        elide: Text.ElideRight
                    }
                    Text {
                        text: "RX " + serialModel.rxBytes + " B"
                        color: Theme.Theme.muted
                        font.family: AppFonts.mono
                        font.pointSize: 8
                    }
                    Text {
                        text: window.currentPage === 0
                              ? "TX " + serialModel.txBytes + " B · RX "
                                + (serialModel.rxRate / 1024).toFixed(1) + " KB/s"
                              : window.currentPage === 1
                              ? "IMU " + imuModel.quality.received + " 帧 · " + imuModel.plotRateText
                              : window.currentPage === 2
                              ? "MPID " + serialModel.motor.summary.received + " 帧 · 绘图 "
                                + serialModel.motor.plotRate + " FPS"
                              : window.currentPage === 3
                              ? "灰度 " + serialModel.grayscale.snapshot.rate + " Hz · 缺号 "
                                + serialModel.grayscale.snapshot.missing
                              : serialModel.motor.summary.motionStateText + " · 里程 "
                                + (serialModel.motor.summary.odomDistMm === null ? "—"
                                   : (serialModel.motor.summary.odomDistMm / 10).toFixed(1))
                                + " cm · IMU Yaw "
                                + (serialModel.motor.summary.odomYawDeg === null ? "—"
                                   : Number(serialModel.motor.summary.odomYawDeg).toFixed(2)) + "°"
                        color: Theme.Theme.muted
                        font.family: AppFonts.mono
                        font.pointSize: 8
                        elide: Text.ElideRight
                    }
                    Item { Layout.fillWidth: true }
                    Text {
                        text: serialModel.lastError
                        color: Theme.Theme.error
                        font.family: AppFonts.ui
                        font.pointSize: 8
                        elide: Text.ElideRight
                        Layout.maximumWidth: 500
                    }
                }
            }
        }
    }

    Popup {
        id: toast
        property string message: ""
        x: Math.max(20, window.width - width - 28)
        y: 18
        width: Math.min(520, window.width - 40)
        height: Math.min(84, Math.max(50, toastText.implicitHeight + 24))
        padding: 12
        modal: false
        focus: false
        closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside
        enter: Transition {
            NumberAnimation {
                property: "opacity"
                from: 0
                to: 1
                duration: 120
                easing.type: Easing.OutCubic
            }
        }
        exit: Transition {
            NumberAnimation {
                property: "opacity"
                from: 1
                to: 0
                duration: 100
                easing.type: Easing.InCubic
            }
        }
        background: Rectangle {
            radius: 9
            color: "#FFFFFF"
            border.width: 1
            border.color: Theme.Theme.border
        }
        contentItem: RowLayout {
            spacing: 10
            Rectangle {
                Layout.preferredWidth: 4
                Layout.fillHeight: true
                Layout.topMargin: 3
                Layout.bottomMargin: 3
                radius: 2
                color: window.notificationTone
            }
            Text {
                id: toastText
                Layout.fillWidth: true
                text: toast.message
                color: Theme.Theme.text
                font.family: AppFonts.ui
                font.pointSize: 9
                verticalAlignment: Text.AlignVCenter
                wrapMode: Text.WrapAnywhere
                maximumLineCount: 2
                elide: Text.ElideRight
            }
        }
        Timer {
            id: toastTimer
            interval: 2800
            onTriggered: toast.close()
        }
    }

    Connections {
        target: serialModel
        function onNotification(message) {
            toast.message = message
            toast.open()
            toastTimer.restart()
        }
    }

    Timer {
        interval: 250
        repeat: true
        running: true
        onTriggered: {
            imuModel.refreshStatus()
            serialModel.motor.refreshPlotRate()
        }
    }
}
