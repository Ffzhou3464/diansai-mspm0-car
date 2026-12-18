import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

Components.SurfaceCard {
    id: root
    property var quality: imuModel.quality
    padding: 10

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.space

        Text {
            text: "帧质量：接收 " + (root.quality.received || 0)
                  + " · 缺号 " + (root.quality.missed || 0)
                  + " · 非法 " + (root.quality.invalid || 0)
                  + " · 重启 " + (root.quality.restarts || 0)
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
        }

        Item { Layout.fillWidth: true }

        Text {
            text: "Yaw 漂移 " + (root.quality.yawDriftText || "—")
                  + " · Gz 均值 " + (root.quality.gzMeanText || "—")
                  + " · 标准差 " + (root.quality.gzStdText || "—")
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
        }
    }
}
