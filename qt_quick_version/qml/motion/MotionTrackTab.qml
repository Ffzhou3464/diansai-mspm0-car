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
    property bool _gyroAutoQueried: false

    signal clearTrajectoryRequested(bool waitForReset)

    function syncGyroFromBoard() {
        if (root.controls.trackGyroKdM != null && !trackGyroKdInput.activeFocus) {
            trackGyroKdInput.text = (Number(root.controls.trackGyroKdM) / 1000.0).toFixed(3)
        }
    }

    function maybeQueryGyro() {
        if (root.visible && serialModel.connected && !root._gyroAutoQueried
                && root.controls.trackGyroKdM == null && root.controls.trackGyroSupported !== false
                && root.controls.canQuery) {
            root._gyroAutoQueried = true
            serialModel.motorControl.queryTrackGyro()
        }
    }

    onVisibleChanged: root.maybeQueryGyro()
    Connections {
        target: serialModel.motorControl
        function onChanged() {
            root.syncGyroFromBoard()
            root.maybeQueryGyro()
        }
    }
    Connections {
        target: serialModel
        function onConnectedChanged() {
            if (!serialModel.connected) root._gyroAutoQueried = false
        }
    }

    function startTrack(speedCms, kp, kd, lostMs, stopJunctions) {
        const s = Number(speedCms), p = Number(kp), d = Number(kd)
        const lm = Number(lostMs), sj = Number(stopJunctions), adv = Number(cornerAdvanceInput.text)
        if (!isFinite(s) || !isFinite(p) || !isFinite(d) || !isFinite(lm) || !isFinite(sj) || !isFinite(adv)) {
            serialModel.motorControl.bad_input("循迹参数格式无效，请检查输入")
            return
        }
        if (resetBeforeTrackCheck.checked) {
            root.clearTrajectoryRequested(true)
            serialModel.resetAttitudeAndStartLineTrack(s, p, d,
                trackActiveHigh.checked, trackInvertSteer.checked, lm, sj,
                trackAdaptive.checked, root.trackMode, adv)
            return
        }
        serialModel.motorControl.startLineTrack(s, p, d,
            trackActiveHigh.checked, trackInvertSteer.checked, lm, sj,
            trackAdaptive.checked, false, root.trackMode, adv)
    }

    function currentTrackStep() {
        return {
            type: "TRACK", speedCms: Number(trackSpeedInput.text), kp: Number(trackKpInput.text), kd: Number(trackKdInput.text),
            activeHigh: trackActiveHigh.checked, invertSteer: trackInvertSteer.checked, adaptive: trackAdaptive.checked,
            trackMode: root.trackMode, cornerAdvanceMm: Number(cornerAdvanceInput.text), lostMs: Number(trackLostInput.text), stopJunctions: 1
        }
    }

    function exportCurrentProfile() {
        return {
            trackSpeed: trackSpeedInput.text, trackKp: trackKpInput.text, trackKd: trackKdInput.text,
            trackLostMs: trackLostInput.text, trackJunctions: trackJunctionInput.text,
            trackInvertSteer: trackInvertSteer.checked, trackAdaptive: trackAdaptive.checked, activeHigh: trackActiveHigh.checked,
            trackMode: root.trackMode, track_mode: root.trackMode, cornerAdvanceMm: cornerAdvanceInput.text,
            corner_advance_mm: Number(cornerAdvanceInput.text), trackGyroKd: trackGyroKdInput.text, track_gyro_kd: Number(trackGyroKdInput.text)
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
        if (data.trackGyroKd !== undefined || data.track_gyro_kd !== undefined) {
            const loadedGyro = Number(data.trackGyroKd !== undefined ? data.trackGyroKd : data.track_gyro_kd)
            if (isFinite(loadedGyro) && loadedGyro >= 0 && loadedGyro <= 1) {
                trackGyroKdInput.text = loadedGyro.toFixed(3)
                serialModel.saveUiSetting("trackGyroKd", trackGyroKdInput.text)
                if (root.controls.canSetTrackGyro) {
                    serialModel.motorControl.setTrackGyroKd(trackGyroKdInput.text)
                }
            }
        }
    }

    spacing: Theme.Theme.spaceMd

    RowLayout {
        Layout.fillWidth: true; spacing: Theme.Theme.spaceSm
        Components.CompactField {
            id: trackSpeedInput; objectName: "trackSpeedInput"; label: "速度 (cm/s)"; fieldWidth: 68
            text: String(serialModel.uiSettings.trackSpeed || "5"); validator: IntValidator { bottom: 3; top: 100 }
            onTextEdited: serialModel.saveUiSetting("trackSpeed", text); onAccepted: startTrackBtn.clicked()
        }
        Components.CompactField {
            id: trackKpInput; objectName: "trackKpInput"; label: "Kp"; fieldWidth: 68
            text: String(serialModel.uiSettings.trackKp || "12.0"); validator: DoubleValidator { bottom: 0; top: 50; decimals: 2 }
            onTextEdited: serialModel.saveUiSetting("trackKp", text); onAccepted: startTrackBtn.clicked()
        }
        Components.CompactField {
            id: trackKdInput; objectName: "trackKdInput"; label: "Kd"; fieldWidth: 68
            text: String(serialModel.uiSettings.trackKd || "1.0"); validator: DoubleValidator { bottom: 0; top: 20; decimals: 2 }
            onTextEdited: serialModel.saveUiSetting("trackKd", text); onAccepted: startTrackBtn.clicked()
        }
        Components.CompactField {
            id: trackLostInput; objectName: "trackLostInput"; label: "丢线超时 (ms)"; fieldWidth: 72
            text: String(serialModel.uiSettings.trackLostMs || "600"); validator: IntValidator { bottom: 100; top: 3000 }
            onTextEdited: serialModel.saveUiSetting("trackLostMs", text); onAccepted: startTrackBtn.clicked()
        }
        Components.CompactField {
            id: trackJunctionInput; objectName: "trackJunctionInput"; label: "停路口"; fieldWidth: 56
            text: String(serialModel.uiSettings.trackJunctions || "0"); validator: IntValidator { bottom: 0; top: 20 }
            onTextEdited: serialModel.saveUiSetting("trackJunctions", text); onAccepted: startTrackBtn.clicked()
        }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            id: startTrackBtn; objectName: "startLineTrackButton"; text: "启动循迹"; variant: "primary"
            enabled: root.controls.canRunMotion && root.grayscale.status === "live"
            onClicked: root.startTrack(trackSpeedInput.text, trackKpInput.text, trackKdInput.text, trackLostInput.text, trackJunctionInput.text)
        }
    }

    RowLayout {
        Layout.fillWidth: true; spacing: Theme.Theme.spaceMd
        CheckBox {
            id: trackActiveHigh; objectName: "trackActiveHighCheckBox"; text: "高电平=黑线"
            checked: serialModel.grayscale.activeHigh
            onToggled: { serialModel.grayscale.setActiveHigh(checked); serialModel.saveUiSetting("activeHigh", checked) }
        }
        CheckBox {
            id: trackInvertSteer; objectName: "trackInvertSteerCheckBox"; text: "反向转向"
            checked: Boolean(serialModel.uiSettings.trackInvertSteer); onToggled: serialModel.saveUiSetting("trackInvertSteer", checked)
        }
        CheckBox {
            id: trackAdaptive; objectName: "trackAdaptiveCheckBox"; text: "自适应 PID"
            checked: Boolean(serialModel.uiSettings.trackAdaptive); onToggled: serialModel.saveUiSetting("trackAdaptive", checked)
        }
        CheckBox { id: resetBeforeTrackCheck; objectName: "resetBeforeTrackCheckBox"; text: "启动前清零里程计与姿态"; checked: true }
        Item { Layout.fillWidth: true }
    }

    RowLayout {
        Layout.fillWidth: true; spacing: Theme.Theme.spaceSm
        Text { text: "赛道模式"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
        Components.SegmentedControl {
            id: trackModeSegment; objectName: "trackModeSegment"; items: ["操场跑道", "跑道无直道", "正方形直角"]
            currentIndex: root.trackMode; equalWidth: false
            onSelected: function(idx) { root.trackMode = idx; serialModel.saveUiSetting("trackMode", idx) }
        }
        Components.CompactField {
            id: cornerAdvanceInput; objectName: "cornerAdvanceInput"; visible: root.trackMode === 2; label: "直角前移 (mm)"; fieldWidth: 60
            text: String(serialModel.uiSettings.cornerAdvanceMm !== undefined ? serialModel.uiSettings.cornerAdvanceMm : "70")
            validator: IntValidator { bottom: 0; top: 200 }
            onTextEdited: serialModel.saveUiSetting("cornerAdvanceMm", text); onAccepted: startTrackBtn.clicked()
        }
        Item { Layout.fillWidth: true }
        Components.CompactField {
            id: trackGyroKdInput; objectName: "trackGyroKdInput"; label: "Gyro Kd"; fieldWidth: 66
            text: String(serialModel.uiSettings.trackGyroKd !== undefined ? serialModel.uiSettings.trackGyroKd : "0.060")
            validator: DoubleValidator { bottom: 0; top: 1; decimals: 3 }
            onTextEdited: serialModel.saveUiSetting("trackGyroKd", text); onAccepted: setGyroBtn.clicked()
        }
        Components.ActionButton {
            id: setGyroBtn; objectName: "setTrackGyroButton"; text: "写入"; variant: "secondary"
            enabled: root.controls.canSetTrackGyro; onClicked: serialModel.motorControl.setTrackGyroKd(trackGyroKdInput.text)
        }
        Components.ActionButton {
            id: getGyroBtn; objectName: "getTrackGyroButton"; text: "读取"; variant: "ghost"
            enabled: serialModel.connected && root.controls.trackGyroSupported !== false
            onClicked: serialModel.motorControl.queryTrackGyro()
        }
    }

    RowLayout {
        Layout.fillWidth: true; spacing: Theme.Theme.spaceSm
        Components.ActionButton {
            objectName: "trackSlowPresetButton"; text: "慢速调试 25 cm/s"; variant: "secondary"
            enabled: root.controls.canRunMotion && root.grayscale.status === "live"
            onClicked: root.startTrack(25, trackKpInput.text, trackKdInput.text, trackLostInput.text, 0)
        }
        Components.ActionButton {
            objectName: "trackOneJunctionButton"; text: "运行至 1 路口"; variant: "secondary"
            enabled: root.controls.canRunMotion && root.grayscale.status === "live"
            onClicked: root.startTrack(trackSpeedInput.text, trackKpInput.text, trackKdInput.text, trackLostInput.text, 1)
        }
        Components.ActionButton {
            objectName: "trackTwoJunctionButton"; text: "运行至 2 路口"; variant: "secondary"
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
              + " · 路段 " + (root.summary.trackSegmentText || "—")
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
}
