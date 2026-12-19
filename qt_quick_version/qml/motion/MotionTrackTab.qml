import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme
import "../components" as Components

ColumnLayout {
    id: root
    property var summary: serialModel.motor.summary
    property var controls: serialModel.motorControl.view
    property var grayscale: serialModel.grayscale.snapshot
    property int trackMode: Number(serialModel.uiSettings.trackMode || 0)

    signal clearTrajectoryRequested(bool waitForReset)

    function startTrack(speedCms, kp, kd, lostMs, stopJunctions) {
        if (resetBeforeTrackCheck.checked) {
            root.clearTrajectoryRequested(true)
            serialModel.resetAttitudeAndStartLineTrack(Number(speedCms), Number(kp), Number(kd),
                trackActiveHigh.checked, trackInvertSteer.checked, Number(lostMs), Number(stopJunctions),
                trackAdaptive.checked, root.trackMode, Number(cornerAdvanceInput.text))
            return
        }
        serialModel.motorControl.startLineTrack(Number(speedCms), Number(kp), Number(kd),
            trackActiveHigh.checked, trackInvertSteer.checked, Number(lostMs), Number(stopJunctions),
            trackAdaptive.checked, false, root.trackMode, Number(cornerAdvanceInput.text))
    }

    function currentTrackStep() {
        return {
            type: "TRACK",
            speedCms: Number(trackSpeedInput.text),
            kp: Number(trackKpInput.text),
            kd: Number(trackKdInput.text),
            activeHigh: trackActiveHigh.checked,
            invertSteer: trackInvertSteer.checked,
            adaptive: trackAdaptive.checked,
            trackMode: root.trackMode,
            cornerAdvanceMm: Number(cornerAdvanceInput.text),
            lostMs: Number(trackLostInput.text),
            stopJunctions: 1
        }
    }

    function exportCurrentProfile() {
        return {
            trackSpeed: trackSpeedInput.text,
            trackKp: trackKpInput.text,
            trackKd: trackKdInput.text,
            trackLostMs: trackLostInput.text,
            trackJunctions: trackJunctionInput.text,
            trackInvertSteer: trackInvertSteer.checked,
            trackAdaptive: trackAdaptive.checked,
            activeHigh: trackActiveHigh.checked,
            trackMode: root.trackMode,
            track_mode: root.trackMode,
            cornerAdvanceMm: cornerAdvanceInput.text,
            corner_advance_mm: Number(cornerAdvanceInput.text)
        }
    }

    function applyProfileData(data) {
        if (!data) return
        if (data.trackSpeed !== undefined) { trackSpeedInput.text = String(data.trackSpeed); serialModel.saveUiSetting("trackSpeed", trackSpeedInput.text) }
        if (data.trackKp !== undefined) { trackKpInput.text = String(data.trackKp); serialModel.saveUiSetting("trackKp", trackKpInput.text) }
        if (data.trackKd !== undefined) { trackKdInput.text = String(data.trackKd); serialModel.saveUiSetting("trackKd", trackKdInput.text) }
        if (data.trackLostMs !== undefined) { trackLostInput.text = String(data.trackLostMs); serialModel.saveUiSetting("trackLostMs", trackLostInput.text) }
        if (data.trackJunctions !== undefined) { trackJunctionInput.text = String(data.trackJunctions); serialModel.saveUiSetting("trackJunctions", trackJunctionInput.text) }
        if (data.trackInvertSteer !== undefined) { trackInvertSteer.checked = Boolean(data.trackInvertSteer); serialModel.saveUiSetting("trackInvertSteer", trackInvertSteer.checked) }
        if (data.trackAdaptive !== undefined) { trackAdaptive.checked = Boolean(data.trackAdaptive); serialModel.saveUiSetting("trackAdaptive", trackAdaptive.checked) }
        if (data.activeHigh !== undefined) { trackActiveHigh.checked = Boolean(data.activeHigh); serialModel.grayscale.setActiveHigh(trackActiveHigh.checked); serialModel.saveUiSetting("activeHigh", trackActiveHigh.checked) }
        const loadedMode = data.trackMode !== undefined ? Number(data.trackMode) : (data.track_mode !== undefined ? Number(data.track_mode) : 0)
        root.trackMode = (loadedMode === 1 || loadedMode === 2) ? loadedMode : 0
        serialModel.saveUiSetting("trackMode", root.trackMode)
        const loadedAdv = data.cornerAdvanceMm !== undefined ? Number(data.cornerAdvanceMm) : (data.corner_advance_mm !== undefined ? Number(data.corner_advance_mm) : 70)
        const validAdv = (isFinite(loadedAdv) && loadedAdv >= 0 && loadedAdv <= 200) ? Math.round(loadedAdv) : 70
        cornerAdvanceInput.text = String(validAdv)
        serialModel.saveUiSetting("cornerAdvanceMm", cornerAdvanceInput.text)
    }

    spacing: Theme.Theme.spaceMd

    // 参数行
    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.CompactField {
            id: trackSpeedInput
            objectName: "trackSpeedInput"
            label: "速度 (cm/s)"
            text: String(serialModel.uiSettings.trackSpeed || "5")
            fieldWidth: 68
            validator: IntValidator { bottom: 3; top: 100 }
            onTextEdited: serialModel.saveUiSetting("trackSpeed", text)
            onAccepted: startTrackBtn.clicked()
        }
        Components.CompactField {
            id: trackKpInput
            objectName: "trackKpInput"
            label: "Kp"
            text: String(serialModel.uiSettings.trackKp || "12.0")
            fieldWidth: 68
            validator: DoubleValidator { bottom: 0; top: 50; decimals: 2 }
            onTextEdited: serialModel.saveUiSetting("trackKp", text)
            onAccepted: startTrackBtn.clicked()
        }
        Components.CompactField {
            id: trackKdInput
            objectName: "trackKdInput"
            label: "Kd"
            text: String(serialModel.uiSettings.trackKd || "1.0")
            fieldWidth: 68
            validator: DoubleValidator { bottom: 0; top: 20; decimals: 2 }
            onTextEdited: serialModel.saveUiSetting("trackKd", text)
            onAccepted: startTrackBtn.clicked()
        }
        Components.CompactField {
            id: trackLostInput
            objectName: "trackLostInput"
            label: "丢线超时 (ms)"
            text: String(serialModel.uiSettings.trackLostMs || "600")
            fieldWidth: 72
            validator: IntValidator { bottom: 100; top: 3000 }
            onTextEdited: serialModel.saveUiSetting("trackLostMs", text)
            onAccepted: startTrackBtn.clicked()
        }
        Components.CompactField {
            id: trackJunctionInput
            objectName: "trackJunctionInput"
            label: "停路口"
            text: String(serialModel.uiSettings.trackJunctions || "0")
            fieldWidth: 56
            validator: IntValidator { bottom: 0; top: 20 }
            onTextEdited: serialModel.saveUiSetting("trackJunctions", text)
            onAccepted: startTrackBtn.clicked()
        }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            id: startTrackBtn
            objectName: "startLineTrackButton"
            text: "启动循迹"
            variant: "primary"
            enabled: root.controls.canRunMotion && root.grayscale.status === "live"
            onClicked: root.startTrack(trackSpeedInput.text, trackKpInput.text, trackKdInput.text, trackLostInput.text, trackJunctionInput.text)
        }
    }

    // 勾选与快捷预设行
    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceMd
        CheckBox {
            id: trackActiveHigh
            objectName: "trackActiveHighCheckBox"
            text: "高电平=黑线"
            checked: serialModel.grayscale.activeHigh
            onToggled: {
                serialModel.grayscale.setActiveHigh(checked)
                serialModel.saveUiSetting("activeHigh", checked)
            }
        }
        CheckBox {
            id: trackInvertSteer
            objectName: "trackInvertSteerCheckBox"
            text: "反向转向"
            checked: Boolean(serialModel.uiSettings.trackInvertSteer)
            onToggled: serialModel.saveUiSetting("trackInvertSteer", checked)
        }
        CheckBox {
            id: trackAdaptive
            objectName: "trackAdaptiveCheckBox"
            text: "自适应 PID"
            checked: Boolean(serialModel.uiSettings.trackAdaptive)
            onToggled: serialModel.saveUiSetting("trackAdaptive", checked)
        }
        CheckBox {
            id: resetBeforeTrackCheck
            objectName: "resetBeforeTrackCheckBox"
            text: "启动前清零里程计与姿态"
            checked: true
        }
        Item { Layout.fillWidth: true }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Text {
            text: "赛道模式"
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontCaption
        }
        Components.SegmentedControl {
            id: trackModeSegment
            objectName: "trackModeSegment"
            items: ["操场跑道", "跑道无直道", "正方形直角"]
            currentIndex: root.trackMode
            equalWidth: false
            onSelected: function(idx) {
                root.trackMode = idx
                serialModel.saveUiSetting("trackMode", idx)
            }
        }
        Components.CompactField {
            id: cornerAdvanceInput
            objectName: "cornerAdvanceInput"
            visible: root.trackMode === 2
            label: "直角前移 (mm)"
            text: String(serialModel.uiSettings.cornerAdvanceMm !== undefined ? serialModel.uiSettings.cornerAdvanceMm : "70")
            fieldWidth: 60
            validator: IntValidator { bottom: 0; top: 200 }
            onTextEdited: serialModel.saveUiSetting("cornerAdvanceMm", text)
            onAccepted: startTrackBtn.clicked()
        }
        Item { Layout.fillWidth: true }
    }

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm
        Components.ActionButton {
            objectName: "trackSlowPresetButton"
            text: "慢速调试 25 cm/s"
            variant: "secondary"
            enabled: root.controls.canRunMotion && root.grayscale.status === "live"
            onClicked: root.startTrack(25, trackKpInput.text, trackKdInput.text, trackLostInput.text, 0)
        }
        Components.ActionButton {
            objectName: "trackOneJunctionButton"
            text: "运行至 1 路口"
            variant: "secondary"
            enabled: root.controls.canRunMotion && root.grayscale.status === "live"
            onClicked: root.startTrack(trackSpeedInput.text, trackKpInput.text, trackKdInput.text, trackLostInput.text, 1)
        }
        Components.ActionButton {
            objectName: "trackTwoJunctionButton"
            text: "运行至 2 路口"
            variant: "secondary"
            enabled: root.controls.canRunMotion && root.grayscale.status === "live"
            onClicked: root.startTrack(trackSpeedInput.text, trackKpInput.text, trackKdInput.text, trackLostInput.text, 2)
        }
        Item { Layout.fillWidth: true }
    }

    Rectangle { Layout.fillWidth: true; height: 1; color: Theme.Theme.border }

    Text {
        objectName: "lineTrackTelemetryText"
        Layout.fillWidth: true
        text: "线位 " + (root.summary.trackPosText || "—")
              + " · 纠偏 " + (root.summary.trackDiffText || "—")
              + " · 丢线 " + (root.summary.trackLostMs == null ? "—" : root.summary.trackLostMs + " ms")
              + " · 路口 " + (root.summary.trackJunctions == null ? "—" : root.summary.trackJunctions)
              + " · 命中 " + (root.summary.trackActiveCount == null ? "—" : root.summary.trackActiveCount + "/8")
        color: root.summary.motionState === 3 && root.summary.motionMode === 3 ? Theme.Theme.error : Theme.Theme.secondary
        font.family: Theme.Theme.fontMono
        font.pixelSize: Theme.Theme.fontCaption
    }

    TrackAutotunePanel {
        Layout.fillWidth: true
        currentParamsProvider: root.exportCurrentProfile
        onApplyTrackParams: function(kp, kd) {
            trackKpInput.text = kp.toFixed(2)
            trackKdInput.text = kd.toFixed(2)
            serialModel.saveUiSetting("trackKp", trackKpInput.text)
            serialModel.saveUiSetting("trackKd", trackKdInput.text)
        }
        onLoadProfileData: function(data) { root.applyProfileData(data) }
    }

    Item { Layout.fillHeight: true }
}
