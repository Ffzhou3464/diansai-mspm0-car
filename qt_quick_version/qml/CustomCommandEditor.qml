import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "theme" as Theme
import "components" as Components

Components.SurfaceCard {
    id: editor
    required property var stepModel
    property int selectedIndex: -1
    property string presetJsonText: ""
    signal exportRequested()
    signal importRequested(string rawText)

    function stepLabel(kind) {
        if (kind === "MOVE") return "直线"
        if (kind === "TURN") return "旋转"
        if (kind === "ARC") return "圆弧"
        if (kind === "WAIT") return "停顿"
        if (kind === "TRACK") return "循迹"
        return kind
    }

    ColumnLayout {
        anchors.fill: parent
        spacing: 8

        Text {
            text: editor.selectedIndex >= 0
                  ? "步骤 " + (editor.selectedIndex + 1) + " 参数 (" + editor.stepLabel(editor.stepModel.get(editor.selectedIndex).type) + ")"
                  : "未选择步骤"
            color: Theme.Theme.text
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontSection
            font.weight: Font.DemiBold
        }

        GridLayout {
            Layout.fillWidth: true
            columns: 2
            rowSpacing: 6
            columnSpacing: 8
            visible: editor.selectedIndex >= 0

            Text { visible: editor.selectedIndex >= 0 && editor.stepModel.get(editor.selectedIndex).type === "MOVE"; text: "距离(mm)"; color: Theme.Theme.secondary }
            Components.ThemedTextField {
                visible: editor.selectedIndex >= 0 && editor.stepModel.get(editor.selectedIndex).type === "MOVE"
                Layout.fillWidth: true
                text: editor.selectedIndex >= 0 ? String(editor.stepModel.get(editor.selectedIndex).distanceMm) : ""
                onEditingFinished: if (editor.selectedIndex >= 0) editor.stepModel.setProperty(editor.selectedIndex, "distanceMm", Number(text) || 0)
            }

            Text { visible: editor.selectedIndex >= 0 && editor.stepModel.get(editor.selectedIndex).type === "ARC"; text: "半径(mm)"; color: Theme.Theme.secondary }
            Components.ThemedTextField {
                visible: editor.selectedIndex >= 0 && editor.stepModel.get(editor.selectedIndex).type === "ARC"
                Layout.fillWidth: true
                text: editor.selectedIndex >= 0 ? String(editor.stepModel.get(editor.selectedIndex).radiusMm) : ""
                onEditingFinished: if (editor.selectedIndex >= 0) editor.stepModel.setProperty(editor.selectedIndex, "radiusMm", Number(text) || 300)
            }

            Text { visible: editor.selectedIndex >= 0 && (editor.stepModel.get(editor.selectedIndex).type === "TURN" || editor.stepModel.get(editor.selectedIndex).type === "ARC"); text: "转角(deg)"; color: Theme.Theme.secondary }
            Components.ThemedTextField {
                visible: editor.selectedIndex >= 0 && (editor.stepModel.get(editor.selectedIndex).type === "TURN" || editor.stepModel.get(editor.selectedIndex).type === "ARC")
                Layout.fillWidth: true
                text: editor.selectedIndex >= 0 ? String(editor.stepModel.get(editor.selectedIndex).deltaDeg) : ""
                onEditingFinished: if (editor.selectedIndex >= 0) editor.stepModel.setProperty(editor.selectedIndex, "deltaDeg", Number(text) || 0)
            }

            Text { visible: editor.selectedIndex >= 0 && editor.stepModel.get(editor.selectedIndex).type === "TURN"; text: "限速(RPM)"; color: Theme.Theme.secondary }
            Components.ThemedTextField {
                visible: editor.selectedIndex >= 0 && editor.stepModel.get(editor.selectedIndex).type === "TURN"
                Layout.fillWidth: true
                text: editor.selectedIndex >= 0 ? String(editor.stepModel.get(editor.selectedIndex).maxRpm) : ""
                onEditingFinished: if (editor.selectedIndex >= 0) editor.stepModel.setProperty(editor.selectedIndex, "maxRpm", Number(text) || 60)
            }

            Text { visible: editor.selectedIndex >= 0 && (editor.stepModel.get(editor.selectedIndex).type === "MOVE" || editor.stepModel.get(editor.selectedIndex).type === "ARC" || editor.stepModel.get(editor.selectedIndex).type === "TRACK"); text: "速度(cm/s)"; color: Theme.Theme.secondary }
            Components.ThemedTextField {
                visible: editor.selectedIndex >= 0 && (editor.stepModel.get(editor.selectedIndex).type === "MOVE" || editor.stepModel.get(editor.selectedIndex).type === "ARC" || editor.stepModel.get(editor.selectedIndex).type === "TRACK")
                Layout.fillWidth: true
                text: editor.selectedIndex >= 0 ? String(editor.stepModel.get(editor.selectedIndex).speedCms) : ""
                onEditingFinished: if (editor.selectedIndex >= 0) editor.stepModel.setProperty(editor.selectedIndex, "speedCms", Number(text) || 20)
            }

            Text { visible: editor.selectedIndex >= 0 && editor.stepModel.get(editor.selectedIndex).type === "WAIT"; text: "时长(ms)"; color: Theme.Theme.secondary }
            Components.ThemedTextField {
                visible: editor.selectedIndex >= 0 && editor.stepModel.get(editor.selectedIndex).type === "WAIT"
                Layout.fillWidth: true
                text: editor.selectedIndex >= 0 ? String(editor.stepModel.get(editor.selectedIndex).durationMs) : ""
                onEditingFinished: if (editor.selectedIndex >= 0) editor.stepModel.setProperty(editor.selectedIndex, "durationMs", Number(text) || 500)
            }

            Text { visible: editor.selectedIndex >= 0 && editor.stepModel.get(editor.selectedIndex).type === "TRACK"; text: "路口数"; color: Theme.Theme.secondary }
            Components.ThemedTextField {
                visible: editor.selectedIndex >= 0 && editor.stepModel.get(editor.selectedIndex).type === "TRACK"
                Layout.fillWidth: true
                text: editor.selectedIndex >= 0 ? String(editor.stepModel.get(editor.selectedIndex).stopJunctions) : ""
                onEditingFinished: if (editor.selectedIndex >= 0) editor.stepModel.setProperty(editor.selectedIndex, "stopJunctions", Number(text) || 0)
            }
        }

        Rectangle { Layout.fillWidth: true; height: 1; color: Theme.Theme.border }

        Text { text: "JSON 预设"; color: Theme.Theme.secondary; font.family: Theme.Theme.fontBody; font.pixelSize: Theme.Theme.fontCaption }
        TextArea {
            id: jsonArea
            objectName: "customJsonArea"
            Layout.fillWidth: true
            Layout.fillHeight: true
            text: editor.presetJsonText
            onTextChanged: editor.presetJsonText = text
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
            wrapMode: TextArea.WrapAnywhere
            placeholderText: "在此导出或粘贴 JSON 预设..."
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            Components.ActionButton {
                objectName: "exportJsonBtn"
                Layout.fillWidth: true
                text: "生成 JSON"
                variant: "secondary"
                onClicked: editor.exportRequested()
            }
            Components.ActionButton {
                objectName: "importJsonBtn"
                Layout.fillWidth: true
                text: "加载 JSON"
                variant: "secondary"
                onClicked: editor.importRequested(editor.presetJsonText)
            }
        }
    }
}
