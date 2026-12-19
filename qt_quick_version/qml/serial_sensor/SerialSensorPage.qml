import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

Item {
    id: page
    objectName: "serialSensorPage"

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: Theme.Theme.pagePadding
        spacing: Theme.Theme.spaceMd

        GrayscaleDetailTab { Layout.fillWidth: true; Layout.fillHeight: true }
    }
}
