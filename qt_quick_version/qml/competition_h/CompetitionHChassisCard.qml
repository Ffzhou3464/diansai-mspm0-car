import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme
import "../components" as Components

Components.SurfaceCard {
    id: root
    title: "底盘循迹任务（操场跑道模式 · 第 2 / 4 / 5 / 6 题）"
    property var controls: serialModel.motorControl.view
    property var grayscale: serialModel.grayscale.snapshot
    signal taskStarted()

    function launchTask(speedCms, adaptive, stopJunctions) {
        if (resetCheck.checked && imuModel.ready) {
            serialModel.calibration.resetAttitude()
        }
        root.taskStarted()
        serialModel.motorControl.startLineTrack(
            Number(speedCms),
            Number(kpInput.text),
            Number(kdInput.text),
            serialModel.grayscale.activeHigh,
            Boolean(serialModel.uiSettings.trackInvertSteer),
            Number(serialModel.uiSettings.trackLostMs || 600),
            Number(stopJunctions),
            Boolean(adaptive),
            resetCheck.checked,
            0
        )
    }

    readonly property bool canLaunch: root.controls.canRunMotion && root.grayscale.status === "live"

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceMd
        Components.CompactField {
            id: kpInput
            objectName: "hTrackKpInput"
            label: "Kp"
            text: String(serialModel.uiSettings.trackKp || "12.0")
            fieldWidth: 68
            validator: DoubleValidator { bottom: 0; top: 50; decimals: 2 }
            onTextEdited: serialModel.saveUiSetting("trackKp", text)
        }
        Components.CompactField {
            id: kdInput
            objectName: "hTrackKdInput"
            label: "Kd"
            text: String(serialModel.uiSettings.trackKd || "1.0")
            fieldWidth: 68
            validator: DoubleValidator { bottom: 0; top: 20; decimals: 2 }
            onTextEdited: serialModel.saveUiSetting("trackKd", text)
        }
        CheckBox {
            id: resetCheck
            objectName: "hResetBeforeStartCheck"
            text: "启动前清零里程与姿态"
            checked: true
        }
        Item { Layout.fillWidth: true }
    }

    Rectangle { Layout.fillWidth: true; height: 1; color: Theme.Theme.border }

    // 第 2 题
    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Text { text: "第 2 题 · 纯跑圈停 A（<=20s / <=2cm）"; color: Theme.Theme.text; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontText; Layout.preferredWidth: 235 }
        Components.CompactField { id: t2Speed; label: "速度"; text: "38"; fieldWidth: 54; validator: IntValidator { bottom: 3; top: 100 } }
        Text { text: "自适应开 · 停 1 路口"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            objectName: "hTask2Button"
            text: "启动第 2 题"
            variant: "primary"
            enabled: root.canLaunch
            onClicked: root.launchTask(t2Speed.text, true, 1)
        }
    }

    // 第 4 题
    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Text { text: "第 4 题 · 带球 AB 直线（1.5m / <=8s）"; color: Theme.Theme.text; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontText; Layout.preferredWidth: 235 }
        Components.CompactField { id: t4Speed; label: "速度"; text: "24"; fieldWidth: 54; validator: IntValidator { bottom: 3; top: 100 } }
        Text { text: "匀速防晃 · 连续循迹"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            objectName: "hTask4Button"
            text: "启动第 4 题"
            variant: "primary"
            enabled: root.canLaunch
            onClicked: root.launchTask(t4Speed.text, false, 0)
        }
    }

    // 第 5 题
    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Text { text: "第 5 题 · 带球整圈中心 O（6.14m / <=30s）"; color: Theme.Theme.text; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontText; Layout.preferredWidth: 235 }
        Components.CompactField { id: t5Speed; label: "速度"; text: "24"; fieldWidth: 54; validator: IntValidator { bottom: 3; top: 100 } }
        Text { text: "目标球位 0.0 cm · 匀速"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            objectName: "hTask5Button"
            text: "启动第 5 题"
            variant: "primary"
            enabled: root.canLaunch
            onClicked: root.launchTask(t5Speed.text, false, 0)
        }
    }

    // 第 6 题
    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Text { text: "第 6 题 · 带球整圈任意点（6.14m / <=30s）"; color: Theme.Theme.text; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontText; Layout.preferredWidth: 235 }
        Components.CompactField { id: t6Speed; label: "速度"; text: "24"; fieldWidth: 54; validator: IntValidator { bottom: 3; top: 100 } }
        Components.CompactField {
            id: ballTargetInput
            objectName: "hBallTargetInput"
            label: "目标球位 (cm)"
            text: String(serialModel.uiSettings.ballTargetCm || "3.0")
            fieldWidth: 60
            validator: DoubleValidator { bottom: -10.0; top: 10.0; decimals: 1 }
            onTextEdited: serialModel.saveUiSetting("ballTargetCm", text)
        }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            objectName: "hTask6Button"
            text: "启动第 6 题"
            variant: "primary"
            enabled: root.canLaunch
            onClicked: root.launchTask(t6Speed.text, false, 0)
        }
    }
}
