import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme
import "../components" as Components

Components.SurfaceCard {
    id: root
    property int taskIndex: 0
    property var controls: serialModel.motorControl.view
    property var grayscale: serialModel.grayscale.snapshot
    readonly property real ballTargetCm: {
        const v = Number(ballTargetInput.text)
        return isFinite(v) ? Math.max(-10, Math.min(10, v)) : 3.0
    }

    signal taskStarted()
    signal toastRequested(string msg)

    readonly property bool canLaunch: root.controls.canRunMotion && root.grayscale.status === "live"

    function launchTrack(speedCms, adaptive, stopJunctions) {
        root.taskStarted()
        if (resetCheck.checked) {
            serialModel.resetAttitudeAndStartLineTrack(
                Number(speedCms), Number(kpInput.text), Number(kdInput.text),
                serialModel.grayscale.activeHigh, Boolean(serialModel.uiSettings.trackInvertSteer),
                Number(serialModel.uiSettings.trackLostMs || 600), Number(stopJunctions),
                Boolean(adaptive), 0, 70
            )
            return
        }
        serialModel.motorControl.startLineTrack(
            Number(speedCms), Number(kpInput.text), Number(kdInput.text),
            serialModel.grayscale.activeHigh, Boolean(serialModel.uiSettings.trackInvertSteer),
            Number(serialModel.uiSettings.trackLostMs || 600), Number(stopJunctions),
            Boolean(adaptive), false, 0
        )
    }

    title: ["第 1 题 · 摆球图传与录像回放", "第 2 题 · 纯跑圈停 A（<=20s / <=2cm）",
            "第 3 题 · 主控静止控球（<=5s / <=1cm）", "第 4 题 · 带球 AB 直线（1.5m / <=8s）",
            "第 5 题 · 带球整圈中心 O（6.14m / <=30s）", "第 6 题 · 带球整圈任意点（6.14m / <=30s）"][root.taskIndex] || ""

    // 第 1 题：图传预留
    ColumnLayout {
        visible: root.taskIndex === 0
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceMd
        Text { objectName: "hVisionStatusText"; text: "图传/录像状态：待接入视觉/图传模块"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontText; wrapMode: Text.WordWrap; Layout.fillWidth: true }
        Text { objectName: "hVisionRateText"; text: "帧率 — fps · 录像状态 待机"; color: Theme.Theme.muted; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontCaption }
    }

    // 第 3 题：主控摆杆
    ColumnLayout {
        visible: root.taskIndex === 2
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceMd
        Text { text: "控制目标：O -> +5 cm -> -5 cm（稳定时间 <= 5s，误差 <= 1cm）"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption; wrapMode: Text.WordWrap; Layout.fillWidth: true }
        GridLayout {
            columns: 2; columnSpacing: Theme.Theme.spaceMd; rowSpacing: Theme.Theme.spaceSm; Layout.fillWidth: true
            Components.CompactField {
                id: ampInput; objectName: "hPendulumAmpInput"; label: "偏移幅值 (cm)"
                text: String(serialModel.uiSettings.pendulumAmpCm || "5.0"); fieldWidth: 68
                validator: DoubleValidator { bottom: 0; top: 10; decimals: 1 }
                onTextEdited: serialModel.saveUiSetting("pendulumAmpCm", text)
            }
            Components.CompactField {
                id: pKpInput; objectName: "hPendulumKpInput"; label: "摆杆 Kp (deg/mm)"
                text: String(serialModel.uiSettings.pendulumKp || "0.08"); fieldWidth: 68
                validator: DoubleValidator { bottom: 0; top: 5; decimals: 3 }
                onTextEdited: serialModel.saveUiSetting("pendulumKp", text)
            }
            Components.CompactField {
                id: pKiInput; objectName: "hPendulumKiInput"; label: "摆杆 Ki"
                text: String(serialModel.uiSettings.pendulumKi || "0.0"); fieldWidth: 68
                validator: DoubleValidator { bottom: 0; top: 5; decimals: 3 }
                onTextEdited: serialModel.saveUiSetting("pendulumKi", text)
            }
            Components.CompactField {
                id: pKdInput; objectName: "hPendulumKdInput"; label: "摆杆 Kd"
                text: String(serialModel.uiSettings.pendulumKd || "0.035"); fieldWidth: 68
                validator: DoubleValidator { bottom: 0; top: 5; decimals: 3 }
                onTextEdited: serialModel.saveUiSetting("pendulumKd", text)
            }
        }
        Text {
            objectName: "hBallTelemetryText"
            readonly property var ms: serialModel.motor.summary
            text: "目标球位 " + (ms.ballTargetCm == null ? "—" : Number(ms.ballTargetCm).toFixed(1))
                  + " cm · 实测 " + (ms.ballValid && ms.ballPosCm != null ? Number(ms.ballPosCm).toFixed(1) : "—")
                  + " cm · 误差 " + (ms.ballErrorCm == null ? "—" : Number(ms.ballErrorCm).toFixed(1))
                  + " cm · 摆角 " + (ms.ballAngleDeg == null ? "—" : Number(ms.ballAngleDeg).toFixed(1)) + " °"
            color: Theme.Theme.secondary; font.family: Theme.Theme.fontMono; font.pixelSize: Theme.Theme.fontCaption; wrapMode: Text.WordWrap; Layout.fillWidth: true
        }
        RowLayout {
            spacing: Theme.Theme.spaceSm
            Components.ActionButton {
                objectName: "hTask3Button"; text: "启动第 3 题"; variant: "primary"
                onClicked: {
                    if (!serialModel.connected) { root.toastRequested("请先连接串口"); return }
                    serialModel.motorControl.setBallPid(Number(pKpInput.text), Number(pKdInput.text), 1.0, 1.0, 1000, 0, 1)
                    serialModel.motorControl.setBallTargetMm(Number(ampInput.text) * 10.0)
                    serialModel.motorControl.setBallEnabled(true)
                    root.taskStarted()
                }
            }
            Components.ActionButton {
                objectName: "hPendulumCenterButton"; text: "摆杆回中"; variant: "secondary"
                onClicked: {
                    if (serialModel.connected) serialModel.motorControl.homeBallBeam()
                    else root.toastRequested("请先连接串口")
                }
            }
            Components.ActionButton {
                objectName: "hPendulumZeroButton"; text: "设为水平零点"; variant: "secondary"
                onClicked: {
                    if (serialModel.connected) serialModel.motorControl.saveBallZero()
                    else root.toastRequested("请先连接串口")
                }
            }
        }
    }

    // 第 2 / 4 / 5 / 6 题：底盘循迹参数
    ColumnLayout {
        visible: root.taskIndex === 1 || root.taskIndex >= 3
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceMd

        RowLayout {
            Layout.fillWidth: true; spacing: Theme.Theme.spaceSm
            Components.CompactField {
                id: kpInput; objectName: "hTrackKpInput"; label: "Kp"
                text: String(serialModel.uiSettings.trackKp || "12.0"); fieldWidth: 64
                validator: DoubleValidator { bottom: 0; top: 50; decimals: 2 }
                onTextEdited: serialModel.saveUiSetting("trackKp", text)
            }
            Components.CompactField {
                id: kdInput; objectName: "hTrackKdInput"; label: "Kd"
                text: String(serialModel.uiSettings.trackKd || "1.0"); fieldWidth: 64
                validator: DoubleValidator { bottom: 0; top: 20; decimals: 2 }
                onTextEdited: serialModel.saveUiSetting("trackKd", text)
            }
        }
        CheckBox { id: resetCheck; objectName: "hResetBeforeStartCheck"; text: "启动前清零里程与姿态"; checked: true }

        RowLayout {
            visible: root.taskIndex === 1; Layout.fillWidth: true; spacing: Theme.Theme.spaceSm
            Components.CompactField { id: t2Speed; label: "速度 (cm/s)"; text: "38"; fieldWidth: 60; validator: IntValidator { bottom: 3; top: 100 } }
            Text { text: "自适应开 · 停 1 路口"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
            Item { Layout.fillWidth: true }
            Components.ActionButton { objectName: "hTask2Button"; text: "启动第 2 题"; variant: "primary"; enabled: root.canLaunch; onClicked: root.launchTrack(t2Speed.text, true, 1) }
        }
        RowLayout {
            visible: root.taskIndex === 3; Layout.fillWidth: true; spacing: Theme.Theme.spaceSm
            Components.CompactField { id: t4Speed; label: "速度 (cm/s)"; text: "24"; fieldWidth: 60; validator: IntValidator { bottom: 3; top: 100 } }
            Text { text: "匀速防晃 · 连续循迹"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
            Item { Layout.fillWidth: true }
            Components.ActionButton { objectName: "hTask4Button"; text: "启动第 4 题"; variant: "primary"; enabled: root.canLaunch; onClicked: root.launchTrack(t4Speed.text, false, 0) }
        }
        RowLayout {
            visible: root.taskIndex === 4; Layout.fillWidth: true; spacing: Theme.Theme.spaceSm
            Components.CompactField { id: t5Speed; label: "速度 (cm/s)"; text: "24"; fieldWidth: 60; validator: IntValidator { bottom: 3; top: 100 } }
            Text { text: "目标 0.0 cm · 匀速防晃"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
            Item { Layout.fillWidth: true }
            Components.ActionButton {
                objectName: "hTask5Button"; text: "启动第 5 题"; variant: "primary"; enabled: root.canLaunch
                onClicked: {
                    serialModel.motorControl.setBallTargetMm(0.0)
                    serialModel.motorControl.setBallEnabled(true)
                    root.launchTrack(t5Speed.text, false, 0)
                }
            }
        }
        ColumnLayout {
            visible: root.taskIndex === 5; Layout.fillWidth: true; spacing: Theme.Theme.spaceSm
            RowLayout {
                Layout.fillWidth: true; spacing: Theme.Theme.spaceSm
                Components.CompactField { id: t6Speed; label: "速度"; text: "24"; fieldWidth: 56; validator: IntValidator { bottom: 3; top: 100 } }
                Components.CompactField {
                    id: ballTargetInput; objectName: "hBallTargetInput"; label: "目标球位 (cm)"
                    text: String(serialModel.uiSettings.ballTargetCm || "3.0"); fieldWidth: 60
                    validator: DoubleValidator { bottom: -10.0; top: 10.0; decimals: 1 }
                    onTextEdited: serialModel.saveUiSetting("ballTargetCm", text)
                }
                Item { Layout.fillWidth: true }
                Components.ActionButton {
                    objectName: "hTask6Button"; text: "启动第 6 题"; variant: "primary"; enabled: root.canLaunch
                    onClicked: {
                        serialModel.motorControl.setBallTargetMm(root.ballTargetCm * 10.0)
                        serialModel.motorControl.setBallEnabled(true)
                        root.launchTrack(t6Speed.text, false, 0)
                    }
                }
            }
            Text { text: "范围 -10.0 ~ +10.0 cm · 匀速防晃"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
        }
    }

    Item { Layout.fillHeight: true }
}
