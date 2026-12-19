import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import QtQuick.Dialogs
import "../theme" as Theme
import "../components" as Components

ColumnLayout {
    id: root
    property var tunerView: serialModel.trackAutotuner ? serialModel.trackAutotuner.view : ({})
    property bool expanded: false
    property var currentParamsProvider
    signal applyTrackParams(real kp, real kd)
    signal loadProfileData(var data)

    spacing: Theme.Theme.spaceSm

    FileDialog {
        id: exportProfileDialog
        title: "导出场地配置档"
        fileMode: FileDialog.SaveFile
        nameFilters: ["JSON 配置 (*.json)"]
        onAccepted: {
            if (typeof profileStore !== "undefined" && profileStore && profileCombo.currentText) {
                profileStore.exportProfileUrl(profileCombo.currentText, String(selectedFile))
            }
        }
    }

    FileDialog {
        id: importProfileDialog
        title: "导入场地配置档"
        fileMode: FileDialog.OpenFile
        nameFilters: ["JSON 配置 (*.json)"]
        onAccepted: {
            if (typeof profileStore !== "undefined" && profileStore) {
                const loaded = profileStore.importProfileUrl(String(selectedFile))
                if (loaded && loaded.name) {
                    profileNameInput.text = String(loaded.name)
                    root.loadProfileData(loaded)
                }
            }
        }
    }

    // 场地配置档行
    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm

        Text {
            text: "场地配置"
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontCaption
        }
        ComboBox {
            id: profileCombo
            objectName: "trackProfileCombo"
            Layout.preferredWidth: 112
            Layout.preferredHeight: Theme.Theme.controlHeight
            model: (typeof profileStore !== "undefined" && profileStore) ? profileStore.profileNames : []
        }
        Components.CompactField {
            id: profileNameInput
            objectName: "trackProfileNameInput"
            label: ""
            text: "弧线场地"
            fieldWidth: 88
        }
        Components.ActionButton {
            objectName: "saveTrackProfileButton"
            text: "保存"
            variant: "secondary"
            onClicked: {
                if (typeof profileStore !== "undefined" && profileStore && root.currentParamsProvider) {
                    profileStore.saveProfile(profileNameInput.text, root.currentParamsProvider())
                }
            }
        }
        Components.ActionButton {
            objectName: "loadTrackProfileButton"
            text: "加载"
            variant: "secondary"
            enabled: profileCombo.currentText.length > 0
            onClicked: {
                if (typeof profileStore !== "undefined" && profileStore && profileCombo.currentText) {
                    const data = profileStore.loadProfile(profileCombo.currentText)
                    if (data) root.loadProfileData(data)
                }
            }
        }
        Components.ActionButton {
            objectName: "exportTrackProfileButton"
            text: "导出"
            variant: "secondary"
            enabled: profileCombo.currentText.length > 0
            onClicked: exportProfileDialog.open()
        }
        Components.ActionButton {
            objectName: "importTrackProfileButton"
            text: "导入"
            variant: "secondary"
            onClicked: importProfileDialog.open()
        }
        Item { Layout.fillWidth: true }
        Components.ActionButton {
            objectName: "toggleTwiddlePanelButton"
            text: root.expanded ? "收起弧线整定" : "弧线自动整定 (Twiddle)"
            variant: "secondary"
            onClicked: root.expanded = !root.expanded
        }
    }

    // 可折叠弧线 Twiddle 自动整定面板
    Rectangle {
        visible: root.expanded
        Layout.fillWidth: true
        implicitHeight: twiddleCol.implicitHeight + 16
        radius: Theme.Theme.radiusSmall
        color: Theme.Theme.raised
        border.width: 1
        border.color: Theme.Theme.border

        ColumnLayout {
            id: twiddleCol
            anchors.fill: parent
            anchors.margins: 8
            spacing: 6

            RowLayout {
                Layout.fillWidth: true
                spacing: Theme.Theme.spaceMd
                Text {
                    objectName: "twiddleScoreText"
                    text: "本趟代价 " + (root.tunerView.scoreText || "—")
                          + " · 历史最佳 " + (root.tunerView.bestScoreText || "—")
                          + " · 推荐 Kp " + Number(root.tunerView.recommendedKp || 12).toFixed(2)
                          + " / Kd " + Number(root.tunerView.recommendedKd || 1).toFixed(2)
                    color: Theme.Theme.text
                    font.family: Theme.Theme.fontMono
                    font.pixelSize: Theme.Theme.fontCaption
                    Layout.fillWidth: true
                }
                Components.ActionButton {
                    objectName: "applyTrackTwiddleButton"
                    text: "应用推荐"
                    variant: "primary"
                    onClicked: root.applyTrackParams(
                        Number(root.tunerView.recommendedKp || 12),
                        Number(root.tunerView.recommendedKd || 1)
                    )
                }
                Components.ActionButton {
                    objectName: "rollbackTrackTwiddleButton"
                    text: "回滚最佳"
                    variant: "secondary"
                    enabled: Boolean(root.tunerView.hasBest)
                    onClicked: {
                        if (serialModel.trackAutotuner) {
                            const res = serialModel.trackAutotuner.rollbackBest()
                            if (res && res.ok) root.applyTrackParams(Number(res.kp), Number(res.kd))
                        }
                    }
                }
                Components.ActionButton {
                    objectName: "resetTrackTwiddleButton"
                    text: "重置"
                    variant: "ghost"
                    onClicked: if (serialModel.trackAutotuner) serialModel.trackAutotuner.reset()
                }
            }

            Text {
                objectName: "twiddleDiagnosisText"
                Layout.fillWidth: true
                wrapMode: Text.WordWrap
                text: String(root.tunerView.diagnosis || "等待一次完整循迹运行后生成诊断")
                color: root.tunerView.unsafe ? Theme.Theme.error : Theme.Theme.secondary
                font.family: Theme.Theme.fontBody
                font.pixelSize: Theme.Theme.fontCaption
            }
        }
    }
}
