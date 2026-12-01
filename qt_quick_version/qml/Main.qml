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
    title: "电赛检测 UI"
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
                              : "灰度 " + serialModel.grayscale.snapshot.rate + " Hz · 缺号 "
                                + serialModel.grayscale.snapshot.missing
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
        background: Rectangle {
            radius: 9
            color: "#FFFFFF"
            border.width: 1
            border.color: Theme.Theme.border
        }
        contentItem: Text {
            id: toastText
            text: toast.message
            color: Theme.Theme.text
            font.family: AppFonts.ui
            font.pointSize: 9
            verticalAlignment: Text.AlignVCenter
            wrapMode: Text.WrapAnywhere
            maximumLineCount: 2
            elide: Text.ElideRight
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
