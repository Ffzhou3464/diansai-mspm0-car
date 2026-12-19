import QtQuick
import QtQuick.Layouts
import "../theme" as Theme
import "../components" as Components

Components.SurfaceCard {
    id: root
    title: "主控摆杆与视觉监测（第 3 题 / 第 1 题预留）"

    signal toastRequested(string msg)

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Text {
            text: "第 3 题 · 主控静止控球 (O -> +5 -> -5 cm, <=5s / <=1cm)"
            color: Theme.Theme.text
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontText
        }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            objectName: "hTask3Button"
            text: "启动第 3 题"
            variant: "secondary"
            onClicked: root.toastRequested("待接入主控摆杆与视觉协议")
        }
        Components.ActionButton {
            objectName: "hPendulumCenterButton"
            text: "摆杆回中"
            variant: "secondary"
            onClicked: root.toastRequested("待接入主控摆杆与视觉协议")
        }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.CompactField {
            id: ampInput
            objectName: "hPendulumAmpInput"
            label: "偏移幅值 (cm)"
            text: String(serialModel.uiSettings.pendulumAmpCm || "5.0")
            fieldWidth: 62
            validator: DoubleValidator { bottom: 0.0; top: 10.0; decimals: 1 }
            onTextEdited: serialModel.saveUiSetting("pendulumAmpCm", text)
        }
        Components.CompactField {
            id: pKpInput
            objectName: "hPendulumKpInput"
            label: "摆杆 Kp"
            text: String(serialModel.uiSettings.pendulumKp || "10.0")
            fieldWidth: 62
            validator: DoubleValidator { bottom: 0.0; top: 200.0; decimals: 2 }
            onTextEdited: serialModel.saveUiSetting("pendulumKp", text)
        }
        Components.CompactField {
            id: pKiInput
            objectName: "hPendulumKiInput"
            label: "Ki"
            text: String(serialModel.uiSettings.pendulumKi || "0.0")
            fieldWidth: 58
            validator: DoubleValidator { bottom: 0.0; top: 100.0; decimals: 2 }
            onTextEdited: serialModel.saveUiSetting("pendulumKi", text)
        }
        Components.CompactField {
            id: pKdInput
            objectName: "hPendulumKdInput"
            label: "Kd"
            text: String(serialModel.uiSettings.pendulumKd || "0.5")
            fieldWidth: 58
            validator: DoubleValidator { bottom: 0.0; top: 50.0; decimals: 2 }
            onTextEdited: serialModel.saveUiSetting("pendulumKd", text)
        }
        Item { Layout.fillWidth: true }
    }

    Text {
        objectName: "hBallTelemetryText"
        Layout.fillWidth: true
        text: "目标球位 — cm · 实测球位 — cm · 误差 — cm · 摆杆角度 — °"
        color: Theme.Theme.secondary
        font.family: Theme.Theme.fontMono
        font.pixelSize: Theme.Theme.fontCaption
    }

    Rectangle { Layout.fillWidth: true; height: 1; color: Theme.Theme.border }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceMd
        Text {
            objectName: "hVisionStatusText"
            text: "第 1 题 · 摆球图传与录像回放：待接入视觉/图传模块"
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontText
        }
        Item { Layout.fillWidth: true }
        Text {
            objectName: "hVisionRateText"
            text: "帧率 — fps · 录像状态 待机"
            color: Theme.Theme.muted
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
        }
    }
}
