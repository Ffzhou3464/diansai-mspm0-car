import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

Item {
    id: page
    objectName: "serialSensorPage"
    property int currentTab: 0

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: Theme.Theme.pagePadding
        spacing: Theme.Theme.spaceMd

        Components.SegmentedControl {
            id: sensorSegment
            objectName: "sensorSegmentControl"
            items: ["串口调试", "灰度详情"]
            currentIndex: page.currentTab
            equalWidth: false
            onSelected: function(idx) { page.currentTab = idx }
        }

        StackLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            currentIndex: page.currentTab

            SerialDebugTab { Layout.fillWidth: true; Layout.fillHeight: true }
            GrayscaleDetailTab { Layout.fillWidth: true; Layout.fillHeight: true }
        }
    }
}
