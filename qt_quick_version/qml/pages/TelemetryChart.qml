pragma ComponentBehavior: Bound
import QtQuick
import CompetitionMonitor.Controls 1.0 // qmllint disable import
import "../theme" as Theme

Item {
    id: chart
    property string mode: "angle"
    property real windowSeconds: 10
    property string verticalScale: "自动"
    property var selected: [true, true, true]
    property bool unwrapYaw: true
    property bool smoothing: false
    property QtObject plotSource: imuModel
    property bool pwmPlot: false
    property var plotData: imuModel.plotAxes
    readonly property var axisLanes: plotData.lanes || []
    property bool externalPlot: false
    property bool externalCursorEnabled: false
    property real externalCursorRatio: -1
    property string axisLabel: mode === "angle" ? "时间 / s     ·     姿态角 / °"
                                                : "时间 / s     ·     角速度 / °/s"
    property real plotLeft: 78
    property real plotRight: 22
    property real plotTop: 18
    property real plotBottom: 42
    readonly property real activeCursorRatio: chart.externalPlot
                                              ? chart.externalCursorRatio : imuModel.cursorRatio
    readonly property bool cursorVisible: chart.externalPlot
                                          ? chart.externalCursorRatio >= 0 : imuModel.cursorActive
    signal zoomRequested(bool zoomIn)
    signal cursorMoved(real ratio)

    Item {
        id: plotArea
        x: chart.plotLeft
        y: chart.plotTop
        width: Math.max(1, chart.width - chart.plotLeft - chart.plotRight)
        height: Math.max(1, chart.height - chart.plotTop - chart.plotBottom)
        clip: true

        Rectangle {
            anchors.fill: parent
            color: Theme.Theme.plotArea
            border.width: 1
            border.color: Theme.Theme.border
        }

        Repeater {
            model: chart.axisLanes.length ? 0 : 5
            delegate: Rectangle {
                required property int index
                x: 1
                y: index * (plotArea.height - 2) / 4
                width: plotArea.width - 2
                height: 1
                color: Theme.Theme.grid
            }
        }

        Repeater {
            model: 6
            delegate: Rectangle {
                required property int index
                x: index * (plotArea.width - 2) / 5
                y: 1
                width: 1
                height: plotArea.height - 2
                color: Theme.Theme.grid
            }
        }
    }

    Repeater {
        model: chart.axisLanes.length ? 0 : 5
        delegate: Text {
            required property int index
            property real value: chart.plotData.yMin
                                 + index * (chart.plotData.yMax - chart.plotData.yMin) / 4
            readonly property real tickStep: (chart.plotData.yMax - chart.plotData.yMin) / 4
            readonly property int digits: tickStep <= 0 ? 3
                : Math.min(8, Math.max(chart.plotData.yMax - chart.plotData.yMin < 1 ? 3 : 2,
                                       Math.ceil(-Math.log10(tickStep))))
            x: 0
            y: chart.plotTop + plotArea.height
               - index * plotArea.height / 4 - height / 2
            width: chart.plotLeft - 10
            height: 20
            text: Number(value).toFixed(digits)
            color: Theme.Theme.secondary
            horizontalAlignment: Text.AlignRight
            verticalAlignment: Text.AlignVCenter
            font.family: AppFonts.mono
            font.pointSize: 8
        }
    }

    Repeater {
        model: chart.axisLanes.length
        delegate: Item {
            id: lane
            required property int index
            readonly property var axis: chart.axisLanes[index]
            readonly property real tickStep: (axis.yMax - axis.yMin) / 4
            readonly property int digits: tickStep <= 0 ? 3
                : Math.min(8, Math.max(axis.yMax - axis.yMin < 1 ? 3 : 2,
                                       Math.ceil(-Math.log10(tickStep))))
            readonly property string channelLabel: axis.channel === "roll" ? "横滚"
                : axis.channel === "pitch" ? "俯仰"
                : axis.channel === "yaw" ? "航向"
                : axis.channel === "gx" ? "角速度 X"
                : axis.channel === "gy" ? "角速度 Y"
                : axis.channel === "gz" ? "角速度 Z"
                : axis.channel === "heading_error" ? "航向偏差 °"
                : axis.channel === "heading_trim" ? "纠偏 cm/s" : axis.channel
            readonly property color channelTone: axis.channel === "roll" || axis.channel === "gx"
                ? Theme.Theme.roll
                : axis.channel === "pitch" || axis.channel === "gy" || axis.channel === "heading_trim" ? Theme.Theme.pitch
                : axis.channel === "yaw" || axis.channel === "gz" ? Theme.Theme.yaw
                : Theme.Theme.secondary
            y: plotArea.y + index * height
            width: chart.width
            height: plotArea.height / Math.max(1, chart.axisLanes.length)

            Rectangle {
                visible: lane.index > 0
                x: plotArea.x
                width: plotArea.width
                height: 1
                color: Theme.Theme.border
            }

            Text {
                width: chart.plotLeft - 10
                y: 2
                horizontalAlignment: Text.AlignRight
                text: lane.axis.yMax.toFixed(lane.digits)
                color: Theme.Theme.secondary
                font.family: AppFonts.mono
                font.pointSize: 8
            }
            Text {
                width: chart.plotLeft - 10
                y: (parent.height - height) / 2
                horizontalAlignment: Text.AlignRight
                text: lane.channelLabel
                color: lane.channelTone
                font.family: AppFonts.ui
                font.pointSize: 9
                font.weight: Font.DemiBold
            }
            Text {
                width: chart.plotLeft - 10
                y: parent.height - height - 2
                horizontalAlignment: Text.AlignRight
                text: lane.axis.yMin.toFixed(lane.digits)
                color: Theme.Theme.secondary
                font.family: AppFonts.mono
                font.pointSize: 8
            }
        }
    }

    Repeater {
        model: 6
        delegate: Text {
            required property int index
            property real seconds: chart.plotData.xStart
                                   + index * (chart.plotData.xEnd - chart.plotData.xStart) / 5
            x: chart.plotLeft + index * plotArea.width / 5 - 34
            y: plotArea.y + plotArea.height + 3
            width: 68
            height: 16
            text: Number(seconds).toFixed(1) + "s"
            color: Theme.Theme.secondary
            horizontalAlignment: Text.AlignHCenter
            verticalAlignment: Text.AlignVCenter
            font.family: AppFonts.mono
            font.pointSize: 8
        }
    }

    TelemetryPlot { // qmllint disable import
        id: plotItem
        x: plotArea.x
        y: plotArea.y
        width: plotArea.width
        height: plotArea.height
        visible: chart.visible
        plotSource: chart.visible ? chart.plotSource : null
        pwmPlot: chart.pwmPlot
        smoothing: chart.smoothing
        liveRefresh: chart.visible && !chart.externalPlot
        onRefreshRequested: {
            if (chart.plotSource === imuModel) {
                imuModel.updatePlot(
                    plotArea.width,
                    chart.windowSeconds,
                    chart.mode,
                    chart.selected,
                    chart.verticalScale,
                    chart.unwrapYaw
                )
            } else if (chart.plotSource && chart.plotSource.refreshPlot) {
                chart.plotSource.refreshPlot(
                    plotArea.width,
                    chart.windowSeconds,
                    "ab",
                    "PID 对照",
                    false
                )
            }
        }
    }

    onVisibleChanged: if (visible) plotItem.update()
    Rectangle {
        visible: chart.externalPlot ? chart.externalCursorRatio >= 0 : (chart.plotSource === imuModel ? imuModel.cursorActive : false)
        x: chart.plotLeft + (chart.externalPlot ? chart.externalCursorRatio : (chart.plotSource === imuModel ? imuModel.cursorRatio : 0))
           * plotArea.width
        y: chart.plotTop
        width: 1
        height: plotArea.height
        color: "#64748B"
        opacity: 0.8
        z: 3
    }

    Rectangle {
        id: cursorTimeBubble
        visible: chart.cursorVisible
        enabled: false
        x: Math.max(chart.plotLeft,
                    Math.min(chart.width - chart.plotRight - width,
                             chart.plotLeft + chart.activeCursorRatio * plotArea.width - width / 2))
        y: plotArea.y + plotArea.height + 2
        width: 56
        height: 18
        radius: 6
        color: Theme.Theme.surface
        border.width: 1
        border.color: Theme.Theme.border
        z: 5
        Text {
            anchors.fill: parent
            text: Number(chart.plotData.xStart
                         + chart.activeCursorRatio * (chart.plotData.xEnd - chart.plotData.xStart))
                  .toFixed(2) + "s"
            color: Theme.Theme.secondary
            font.family: AppFonts.mono
            font.pointSize: 8
            horizontalAlignment: Text.AlignHCenter
            verticalAlignment: Text.AlignVCenter
        }
    }

    MouseArea {
        anchors.fill: parent
        hoverEnabled: true
        enabled: !chart.externalPlot || chart.externalCursorEnabled
        acceptedButtons: Qt.NoButton
        z: 4
        onPositionChanged: function(mouse) {
            if (mouse.x < plotArea.x || mouse.x > plotArea.x + plotArea.width
                    || mouse.y < plotArea.y || mouse.y > plotArea.y + plotArea.height) {
                if (chart.externalPlot)
                    chart.cursorMoved(-1)
                else if (chart.plotSource === imuModel)
                    imuModel.clearCursor()
                return
            }
            if (chart.externalPlot) {
                chart.cursorMoved((mouse.x - plotArea.x) / plotArea.width)
                return
            }
            if (chart.plotSource === imuModel) {
                imuModel.updateCursor(
                    (mouse.x - plotArea.x) / plotArea.width,
                    chart.windowSeconds,
                    chart.mode,
                    chart.selected,
                    chart.unwrapYaw
                )
            }
        }
        onExited: {
            if (chart.externalPlot)
                chart.cursorMoved(-1)
            else if (chart.plotSource === imuModel)
                imuModel.clearCursor()
        }
    }

    WheelHandler {
        target: null
        onWheel: function(event) {
            chart.zoomRequested(event.angleDelta.y > 0)
            event.accepted = true
        }
    }

    Text {
        anchors.left: parent.left
        anchors.bottom: parent.bottom
        anchors.leftMargin: chart.plotLeft + 4
        anchors.bottomMargin: 4
        text: chart.axisLabel
        color: Theme.Theme.muted
        font.family: AppFonts.ui
        font.pointSize: 8
    }

    Rectangle {
        anchors.centerIn: plotArea
        width: Math.min(Math.max(1, plotArea.width - 16), 460)
        height: plotNotice.implicitHeight + 22
        radius: 12
        color: Theme.Theme.surface
        border.width: 1
        border.color: Theme.Theme.border
        visible: plotNotice.text.length > 0
        Text {
            id: plotNotice
            objectName: "imuPlotNotice"
            anchors.centerIn: parent
            width: Math.max(1, parent.width - 24)
            text: chart.plotData.notice || ""
            color: Theme.Theme.secondary
            font.family: AppFonts.ui
            font.pointSize: 10
            horizontalAlignment: Text.AlignHCenter
            wrapMode: Text.Wrap
        }
    }

}
