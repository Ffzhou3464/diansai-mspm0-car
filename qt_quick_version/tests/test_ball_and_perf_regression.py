import os
import time
from pathlib import Path
from unittest.mock import MagicMock

from PySide6.QtCore import QSettings, QObject, Signal
from PySide6.QtGui import QImage, QPainter
from PySide6.QtWidgets import QApplication

from backend.serial_worker import SerialWorker
from models.motor_control_model import MotorControlModel
from models.motor_model import MotorModel
from models.telemetry_plot import TelemetryPlot


def _ensure_app():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    return QApplication.instance() or QApplication([])


def test_ball_zero_and_home_commands_and_ok_replies(tmp_path):
    _ensure_app()
    worker = MagicMock()
    sent = []
    worker.request_motor.side_effect = lambda data, stop=False: sent.append(data)
    mc = MotorControlModel(worker)
    mc.settings = QSettings(str(tmp_path / "mctl.ini"), QSettings.Format.IniFormat)
    mc.link(True, "COM9")
    mc.receive("MCTL,1,1,STATUS,OK,1,0,1,0,0,0,0,0,500", 1.0, 0.99)
    mc.receive("MCTL,1,2,GETPID,OK,A,800,4500,0,650,10000,B,800,4500,0,650,10000", 1.1, 1.09)
    mc.receive("MCTL,1,3,GETENC,OK,1768,1768,0,0,0,0,0,0", 1.2, 1.19)
    mc.receive("MCTL,1,4,GETDZ,OK,50,50,50,50", 1.3, 1.29)
    mc.receive("MCTL,1,5,GETFF,OK,2800,2800", 1.4, 1.39)
    mc.receive("MCTL,1,6,GETSTORE,OK,1,1,1,1,0,0", 1.5, 1.49)

    sent.clear()
    mc.saveBallZero()
    assert any(b",BALLZERO\n" in p for p in sent)
    rid = mc.pending[0]
    mc.receive(f"MCTL,1,{rid},BALLZERO,OK,1,0,1,0,0,0,0,0,500", 2.0, 1.99)
    assert mc.pending is None
    assert "BALLZERO" in mc.message

    sent.clear()
    mc.homeBallBeam()
    assert any(b",BALLHOME\n" in p for p in sent)
    rid = mc.pending[0]
    mc.receive(f"MCTL,1,{rid},BALLHOME,OK,1,0,1,0,0,0,0,0,500", 2.1, 2.09)
    assert mc.pending is None
    assert "BALLHOME" in mc.message


def test_ball_commands_queue_serially_and_mbal_telemetry_parses(tmp_path):
    _ensure_app()
    worker = MagicMock()
    sent = []
    worker.request_motor.side_effect = lambda data, stop=False: sent.append(data)
    mc = MotorControlModel(worker)
    mc.settings = QSettings(str(tmp_path / "mctl2.ini"), QSettings.Format.IniFormat)
    mc.link(True, "COM9")
    mc.receive("MCTL,1,1,STATUS,OK,1,0,1,0,0,0,0,0,500", 1.0, 0.99)
    mc.receive("MCTL,1,2,GETPID,OK,A,800,4500,0,650,10000,B,800,4500,0,650,10000", 1.1, 1.09)
    mc.receive("MCTL,1,3,GETENC,OK,1768,1768,0,0,0,0,0,0", 1.2, 1.19)
    mc.receive("MCTL,1,4,GETDZ,OK,50,50,50,50", 1.3, 1.29)
    mc.receive("MCTL,1,5,GETFF,OK,2800,2800", 1.4, 1.39)
    mc.receive("MCTL,1,6,GETSTORE,OK,1,1,1,1,0,0", 1.5, 1.49)

    sent.clear()
    mc.setBallPid(0.08, 0.035, 1.0, 1.0, 1000, 0, 1)
    mc.setBallTargetMm(50.0)
    mc.setBallEnabled(True)
    # Only the first command is sent immediately; remaining 2 stay queued.
    assert len(sent) == 1 and b",BALLPID,80,35,1000,1000,1000,0,1\n" in sent[0]
    assert len(mc.flow) == 2
    rid = mc.pending[0]
    mc.receive(f"MCTL,1,{rid},BALLPID,OK,1,0,1,0,0,0,0,0,500", 2.0, 1.99)
    assert any(b",BALLSET,500\n" in p for p in sent[1:])
    rid = mc.pending[0]
    mc.receive(f"MCTL,1,{rid},BALLSET,OK,1,0,1,0,0,0,0,0,500", 2.1, 2.09)
    assert any(b",BALLEN,1\n" in p for p in sent[2:])
    rid = mc.pending[0]
    mc.receive(f"MCTL,1,{rid},BALLEN,OK,1,0,1,0,0,0,0,0,500", 2.2, 2.19)
    assert mc.pending is None and not mc.flow

    motor = MotorModel()
    motor.feed(b"MBAL,1,450,500,1,-320,1,12\n")
    s = motor.summary
    assert s["ballValid"] is True and s["ballEnabled"] is True
    assert abs(s["ballPosCm"] - 4.5) < 1e-6
    assert abs(s["ballTargetCm"] - 5.0) < 1e-6
    assert abs(s["ballErrorCm"] - 0.5) < 1e-6
    assert abs(s["ballAngleDeg"] - (-3.2)) < 1e-6
    assert s["ballFrames"] == 12


def test_serial_worker_delayed_flush_completes_on_close(tmp_path):
    class FakePort:
        def __init__(self):
            self._buf = bytearray(b"MPID,1,100,0,1,0,0,0,0,0,0,0\n")

        @property
        def in_waiting(self):
            return len(self._buf)

        def read(self, n):
            out = bytes(self._buf[:n])
            del self._buf[:n]
            return out

        def write(self, data):
            return len(data)

        def close(self):
            pass

    worker = SerialWorker(tmp_path, serial_factory=lambda *a, **kw: FakePort())
    worker._open_connection("COM1", 460800)
    assert worker._poll_serial() is True
    log_path = Path(worker.log_path)
    raw_path = log_path.with_suffix(".rx.bin")
    worker._close_connection()
    assert raw_path.read_bytes() == b"MPID,1,100,0,1,0,0,0,0,0,0,0\n"
    import base64
    expected_b64 = base64.b64encode(b"MPID,1,100,0,1,0,0,0,0,0,0,0\n").decode("ascii")
    assert expected_b64 in log_path.read_text(encoding="utf-8")


def test_motor_model_30hz_throttle_preserves_state_transitions():
    _ensure_app()
    model = MotorModel()
    model.reset()
    emits = []
    model.changed.connect(lambda: emits.append(time.monotonic()))
    emits.clear()

    line1 = b"MPID,1,1000,10000,1,0,1,100,100,0,0,0,0\n"
    line2 = b"MPID,1,1001,20000,1,0,1,100,100,0,0,0,0\n"
    model.feed_timed([(line1, 10.0)])
    model.feed_timed([(line2, 10.005)])
    # First telemetry emits immediately; second within 33 ms is throttled
    assert len(emits) == 1

    # State change (motion) emits immediately regardless of 33 ms window
    motion_line = b"MMOT,1,3,1,0,0,0,0\n"
    model.feed_timed([(motion_line, 10.01)])
    assert len(emits) == 2


class _FakePlotSource(QObject):
    plotDataChanged = Signal()

    def __init__(self):
        super().__init__()
        self.paints = 0
        self.plotData = {
            "xStart": 0.0,
            "xEnd": 10.0,
            "yMin": -10.0,
            "yMax": 10.0,
            "seriesOrder": ["roll"],
            "lanes": [{"channel": "roll", "yMin": -10.0, "yMax": 10.0}],
            "curves": {"roll": [[(0.0, 0.0), (5.0, 5.0), (10.0, -5.0)]]},
        }
        self.pwmPlotData = self.plotData

    def record_plot_paint(self):
        self.paints += 1


def test_telemetry_plot_polyline_cache_and_visibility_pause():
    _ensure_app()
    src = _FakePlotSource()
    plot = TelemetryPlot()
    plot.setWidth(300)
    plot.setHeight(150)
    plot.plotSource = src
    plot.liveRefresh = True
    assert plot.liveRefresh is True

    img = QImage(300, 150, QImage.Format.Format_ARGB32)
    painter = QPainter(img)
    plot.paint(painter)
    first_key = plot._cached_key
    first_polys = plot._cached_polylines
    assert first_key is not None
    assert len(first_polys) == 1

    # Painting again with unchanged data & size reuses cached polyline list object
    plot.paint(painter)
    assert plot._cached_polylines is first_polys
    painter.end()

    # Hiding pauses liveRefresh timer; showing resumes it when visible
    plot.setVisible(False)
    assert plot.liveRefresh is False
    plot.liveRefresh = True
    # Parentless QQuickItem without window has isVisible()==False after setVisible(False),
    # so liveRefresh stays paused until item is visible in a scene.
    assert plot.liveRefresh is False


def test_imu_auto_bounds_minimum_span_and_pen_style():
    from PySide6.QtCore import Qt
    from models.imu_model import ImuModel

    _ensure_app()
    low_a, high_a = ImuModel._auto_bounds([[(0.0, 0.005), (1.0, -0.005)]], angles=True)
    assert (high_a - low_a) >= 1.0 - 1e-9
    assert abs((low_a + high_a) * 0.5) < 1e-6

    low_g, high_g = ImuModel._auto_bounds([[(0.0, 5.01), (1.0, 4.99)]], angles=False)
    assert (high_g - low_g) >= 2.0 - 1e-9
    assert abs((low_g + high_g) * 0.5 - 5.0) < 1e-6

    plot = TelemetryPlot()
    for pen in plot._pens:
        assert pen.widthF() == 2.0
        assert pen.capStyle() == Qt.PenCapStyle.RoundCap
        assert pen.joinStyle() == Qt.PenJoinStyle.RoundJoin

    imu_panel = (Path(__file__).resolve().parents[1] / "qml" / "imu" / "ImuWaveformPanel.qml").read_text(encoding="utf-8")
    for prop in ("mode: root.chartMode", "windowSeconds: root.windowSeconds",
                 "verticalScale: root.verticalScale", "selected: root.selectedChannels",
                 "unwrapYaw: root.unwrapYaw", "smoothing: root.smoothDisplay",
                 "onZoomRequested:", "imuScaleSegment", "imuLegend_"):
        assert prop in imu_panel
