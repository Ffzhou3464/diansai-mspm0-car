import QtQuick
import QtQuick.Layouts
import "../theme" as Theme

Item {
    id: page
    objectName: "imuPage"

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: Theme.Theme.pagePadding
        spacing: Theme.Theme.spaceMd

        ImuCalibrationBar {
            Layout.fillWidth: true
        }

        ImuWaveformPanel {
            Layout.fillWidth: true
            Layout.fillHeight: true
        }

        ImuDiagnosticsBar {
            Layout.fillWidth: true
        }
    }
}
