import QtQuick
import QtQuick.Layouts
import QtQuick.Controls.Basic
import "../theme" as Theme
import "../components" as Components

Components.SurfaceCard {
    id: root
    padding: 12

    RowLayout {
        Layout.fillWidth: true
        spacing: Theme.Theme.spaceSm

        Text {
            text: "校准：" + (serialModel.calibration.status.state || "空闲")
            color: Theme.Theme.text
            font.family: Theme.Theme.fontBody
            font.pixelSize: Theme.Theme.fontSection
            font.weight: Font.DemiBold
        }

        Text {
            text: "采样 " + (serialModel.calibration.status.samples || 0) + "/" + (serialModel.calibration.status.target || 24000)
            color: Theme.Theme.secondary
            font.family: Theme.Theme.fontMono
            font.pixelSize: Theme.Theme.fontCaption
        }

        CheckBox {
            id: stationaryCheck
            objectName: "imuStationaryCheckBox"
            text: "确认车体静置水平"
            checked: false
        }

        Components.ActionButton {
            objectName: "imuQueryCalButton"
            text: "查询状态"
            variant: "ghost"
            enabled: serialModel.calibration.status.canQuery
            onClicked: serialModel.calibration.query()
        }

        Components.ActionButton {
            objectName: "imuStartCalButton"
            text: "开始 60s 校准"
            variant: "primary"
            enabled: stationaryCheck.checked && serialModel.calibration.status.canStart
            onClicked: serialModel.calibration.start()
        }

        Components.ActionButton {
            objectName: "imuCancelCalButton"
            text: "取消校准"
            variant: "secondary"
            enabled: serialModel.calibration.status.canCancel
            onClicked: serialModel.calibration.cancel()
        }

        Components.ActionButton {
            objectName: "imuResetAttButton"
            text: "姿态归零"
            variant: "secondary"
            enabled: serialModel.calibration.status.canQuery
            onClicked: serialModel.calibration.resetAttitude()
        }

        Item { Layout.fillWidth: true }

        Components.CompactField {
            id: zscaleField
            objectName: "imuZScaleField"
            label: "ZSCALE"
            text: "1.0000"
            fieldWidth: 74
            Connections {
                target: serialModel.calibration
                function onChanged() {
                    const zs = serialModel.calibration.status.zScale
                    if (zs && !zscaleField.activeFocus) zscaleField.text = String(zs)
                }
            }
        }

        Components.ActionButton {
            objectName: "imuReadZScaleButton"
            text: "读取"
            variant: "ghost"
            enabled: serialModel.calibration.status.canQuery
            onClicked: serialModel.calibration.getZScale()
        }

        Components.ActionButton {
            objectName: "imuWriteZScaleButton"
            text: "写入"
            variant: "secondary"
            enabled: serialModel.calibration.status.canQuery
            onClicked: serialModel.calibration.setZScale(String(zscaleField.text || "1.0000"))
        }
    }
}
