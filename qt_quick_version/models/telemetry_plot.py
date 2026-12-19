"""从活动模型读取曲线，QML 只接收坐标轴和显示状态。"""
from PySide6.QtCore import QObject, QPointF, Property, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QPainter, QPen, QPolygonF
from PySide6.QtQuick import QQuickPaintedItem


def display_points(
    segment: list[tuple[float, float]], smoothing: bool
) -> list[tuple[float, float]]:
    """折叠等值平台内部的顶点，可选对时间相邻的中间点做轻度平滑。"""
    if len(segment) < 3:
        return segment
    points = [segment[0]]
    for (left_time, left), (seconds, value), (right_time, right) in zip(
        segment, segment[1:], segment[2:]
    ):
        if left == value == right:
            continue
        if smoothing:
            span = right_time - left_time
            if 0 < span <= 0.05:
                fraction = (seconds - left_time) / span
                interpolated = left + (right - left) * fraction
                value = (value + interpolated) / 2
        points.append((seconds, value))
    points.append(segment[-1])
    return points


class TelemetryPlot(QQuickPaintedItem):
    refreshRequested = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self._source = None
        self._pwm_plot = False
        self._smoothing = False
        self._live_refresh_requested = False
        self._cached_key = None
        self._cached_polylines = []
        self._refresh_timer = QTimer(self)
        self._refresh_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self._refresh_timer.setInterval(16)
        self._refresh_timer.timeout.connect(self.refreshRequested)
        self._zero_pen = QPen(QColor('#8290A5'), 1.0, Qt.PenStyle.DotLine)
        def _curve_pen(color: str, width: float = 2.0, style: Qt.PenStyle = Qt.PenStyle.SolidLine) -> QPen:
            pen = QPen(QColor(color), width, style)
            pen.setCapStyle(Qt.PenCapStyle.RoundCap)
            pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
            return pen

        self._pens = (
            _curve_pen('#D73651'),
            _curve_pen('#008875'),
            _curve_pen('#2164C8'),
            _curve_pen('#D97706'),
            _curve_pen('#E17C8C', 2.0, Qt.PenStyle.DashLine),
            _curve_pen('#4BB5A4', 2.0, Qt.PenStyle.DashLine),
        )
        self.setAntialiasing(True)
        self.visibleChanged.connect(self._on_visible_changed)

    @Property(QObject)
    def plotSource(self):
        return self._source

    def _on_plot_source_changed(self):
        if self.isVisible():
            self.update()

    def _on_visible_changed(self):
        if self.isVisible():
            if self._live_refresh_requested and not self._refresh_timer.isActive():
                self._refresh_timer.start()
            self.update()
        else:
            self._refresh_timer.stop()

    @plotSource.setter
    def plotSource(self, source):
        if self._source is source:
            return
        if self._source is not None:
            self._source.plotDataChanged.disconnect(self._on_plot_source_changed)
        self._source = source
        if source is not None:
            source.plotDataChanged.connect(self._on_plot_source_changed)
        self._cached_key = None
        if self.isVisible():
            self.update()

    @Property(bool)
    def pwmPlot(self):
        return self._pwm_plot

    @pwmPlot.setter
    def pwmPlot(self, enabled):
        self._pwm_plot = enabled
        self.update()

    @Property(bool)
    def liveRefresh(self) -> bool:
        return self._refresh_timer.isActive()

    @liveRefresh.setter
    def liveRefresh(self, enabled: bool) -> None:
        self._live_refresh_requested = bool(enabled)
        if enabled and self.isVisible():
            self._refresh_timer.start()
        else:
            self._refresh_timer.stop()

    @Property(bool)
    def smoothing(self) -> bool:
        return self._smoothing

    @smoothing.setter
    def smoothing(self, enabled: bool) -> None:
        self._smoothing = enabled
        self._cached_key = None
        if self.isVisible():
            self.update()

    def paint(self, painter):
        source = self._source
        width, height = self.width(), self.height()
        if not self.isVisible() or source is None or width <= 0 or height <= 0:
            return
        data = source.pwmPlotData if self._pwm_plot else source.plotData
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.setClipRect(QRectF(0, 0, width, height))
        x0, x1 = data['xStart'], data['xEnd']
        scale_x = width / max(1e-9, x1 - x0)
        lanes = data.get('lanes', [])
        lane_height = height / max(1, len(lanes))
        lane_by_channel = {
            lane['channel']: (index, lane['yMin'], lane['yMax'])
            for index, lane in enumerate(lanes)
        }
        zero_axes = ([(lane['channel'], lane['yMin'], lane['yMax']) for lane in lanes]
                     if lanes else [('', data['yMin'], data['yMax'])])
        for name, y_min, y_max in zero_axes:
            if y_min < 0 < y_max:
                lane_index = lane_by_channel.get(name, (0, y_min, y_max))[0]
                top = lane_index * lane_height
                y = top + y_max * lane_height / (y_max - y_min)
                painter.setPen(self._zero_pen)
                painter.drawLine(QPointF(0, y), QPointF(width, y))
        cache_key = (id(data), width, height, self._smoothing, self._pwm_plot)
        if cache_key == self._cached_key:
            polylines = self._cached_polylines
        else:
            polylines = []
            for name, pen in zip(data.get('seriesOrder', ()), self._pens):
                lane_index, y0, y1 = lane_by_channel.get(name, (0, data['yMin'], data['yMax']))
                top = lane_index * lane_height
                scale_y = lane_height / max(1e-9, y1 - y0)
                for segment in data['curves'].get(name, []):
                    if len(segment) < 2:
                        continue
                    points = QPolygonF([
                        QPointF((x - x0) * scale_x, top + (y1 - y) * scale_y)
                        for x, y in display_points(segment, self._smoothing)
                    ])
                    polylines.append((pen, points))
            self._cached_key = cache_key
            self._cached_polylines = polylines
        for pen, points in polylines:
            painter.setPen(pen)
            painter.drawPolyline(points)
        if polylines and not self._pwm_plot:
            source.record_plot_paint()
