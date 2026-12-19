import QtQuick
import QtQuick.Layouts
import "../theme" as Theme

Rectangle {
    id: root
    property bool connected: false
    property string portText: "未连接"
    property bool imuReady: false
    property bool turnInverted: false
    property bool flashSaved: false
    property string grayscaleStatus: "待机"

    signal emergencyStop()

    color: Theme.Theme.sidebar
    implicitHeight: 36

    Rectangle {
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.top: parent.top
        height: 1
        color: Theme.Theme.border
    }

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: Theme.Theme.space
        anchors.rightMargin: Theme.Theme.space
        spacing: 8

        Rectangle {
            radius: 8; color: Theme.Theme.raised; border.width: 1; border.color: Theme.Theme.border
            implicitHeight: 22; implicitWidth: rowPort.implicitWidth + 14
            RowLayout { id: rowPort; anchors.centerIn: parent; spacing: 6
                Rectangle { width: 6; height: 6; radius: 3; color: root.connected ? Theme.Theme.success : Theme.Theme.muted }
                Text { text: "串口 " + root.portText; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
            }
        }
        Rectangle {
            radius: 8; color: Theme.Theme.raised; border.width: 1; border.color: Theme.Theme.border
            implicitHeight: 22; implicitWidth: rowImu.implicitWidth + 14
            RowLayout { id: rowImu; anchors.centerIn: parent; spacing: 6
                Rectangle { width: 6; height: 6; radius: 3; color: root.imuReady ? Theme.Theme.success : Theme.Theme.warning }
                Text { text: root.imuReady ? "IMU 就绪" : "IMU 未校准"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
            }
        }
        Rectangle {
            radius: 8; color: Theme.Theme.raised; border.width: 1; border.color: Theme.Theme.border
            implicitHeight: 22; implicitWidth: rowTurn.implicitWidth + 14
            RowLayout { id: rowTurn; anchors.centerIn: parent; spacing: 6
                Rectangle { width: 6; height: 6; radius: 3; color: Theme.Theme.success }
                Text { text: "转向 " + (root.turnInverted ? "反向" : "正向"); color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
            }
        }
        Rectangle {
            radius: 8; color: Theme.Theme.raised; border.width: 1; border.color: Theme.Theme.border
            implicitHeight: 22; implicitWidth: rowFlash.implicitWidth + 14
            RowLayout { id: rowFlash; anchors.centerIn: parent; spacing: 6
                Rectangle { width: 6; height: 6; radius: 3; color: root.flashSaved ? Theme.Theme.success : Theme.Theme.warning }
                Text { text: "Flash " + (root.flashSaved ? "已同步" : "未保存"); color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
            }
        }
        Rectangle {
            radius: 8; color: Theme.Theme.raised; border.width: 1; border.color: Theme.Theme.border
            implicitHeight: 22; implicitWidth: rowGray.implicitWidth + 14
            RowLayout { id: rowGray; anchors.centerIn: parent; spacing: 6
                Rectangle { width: 6; height: 6; radius: 3; color: root.grayscaleStatus === "live" ? Theme.Theme.success : Theme.Theme.muted }
                Text { text: "灰度 " + (root.grayscaleStatus === "live" ? "在线" : "待机"); color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
            }
        }

        Item { Layout.fillWidth: true }

        ActionButton {
            objectName: "globalEmergencyStopButton"
            text: "急停 (Space / F12)"
            variant: "danger"
            enabled: root.connected
            onClicked: root.emergencyStop()
        }
    }
}
