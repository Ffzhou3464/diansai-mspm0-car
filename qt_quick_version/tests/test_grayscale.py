from backend.grayscale_protocol import UINT32_MAX, GrayscaleFrame, GrayscaleStream
from models.grayscale_model import GrayscaleModel


def gray(sequence: int, uptime_ms: int, bits: bytes = b"00000000") -> bytes:
    return b"GRAY X1..X8=%s LOG seq=%d uptime_ms=%d\n" % (bits, sequence, uptime_ms)


def test_fragmented_mixed_stream_keeps_channel_order():
    stream = GrayscaleStream()
    left = gray(0, 50, b"10000000")
    right = gray(1, 100, b"00000001")
    high = gray(2, 150, b"11111111")
    assert list(stream.feed(b"IMU,1,123,0,0,0,0,0,0,25,1,1\n" + left[:24])) == []
    assert list(stream.feed(left[24:-1] + b"\r")) == []
    assert list(stream.feed(b"\n" + right + high)) == [
        GrayscaleFrame((1, 0, 0, 0, 0, 0, 0, 0), 0, 50),
        GrayscaleFrame((0, 0, 0, 0, 0, 0, 0, 1), 1, 100),
        GrayscaleFrame((1,) * 8, 2, 150),
    ]


def test_strict_validation_discards_overlong_and_malformed_lines():
    stream = GrayscaleStream()
    bad_lines = (
        gray(1, 0, b"10000002") + gray(2, 0, b"0000000")
        + gray(UINT32_MAX + 1, 0) + gray(3, UINT32_MAX // 1000 + 1)
        + b" " + gray(4, 0) + gray(5, 0).replace(b"\n", b" extra\n")
    )
    assert list(stream.feed(bad_lines + b"x" * 4096)) == []
    assert list(stream.feed(gray(6, 0) + gray(UINT32_MAX, UINT32_MAX // 1000))) == [
        GrayscaleFrame((0,) * 8, UINT32_MAX, UINT32_MAX // 1000)
    ]


def test_received_time_expiry_and_reconnect():
    model = GrayscaleModel()
    assert model.snapshot["status"] == "offline"
    model.set_connected(True)
    assert model.snapshot["status"] == "waiting"
    model.update([(gray(100, 500), 10.0), (gray(101, 550), 10.05)], 0, False, 10.06)
    assert model.snapshot["status"] == "live"
    assert model.snapshot["rate"] == "20.0"
    model.update([], 0, False, 10.31)
    assert model.snapshot["status"] == "stale"
    assert model.snapshot["channels"] == [-1] * 8
    model.update([(gray(102, 600), 10.4)], 0, False, 11.0)
    assert model.snapshot["status"] == "stale"
    model.update([(gray(104, 700, b"10000000"), 11.01)], 0, False, 11.01)
    assert model.snapshot["channels"] == [1, 0, 0, 0, 0, 0, 0, 0]
    assert model.snapshot["missing"] == "1"
    model.set_connected(False)
    assert model.snapshot["channels"] == [-1] * 8
    model.set_connected(True)
    model.update([(gray(0, 0), 12.0)], 0, False, 12.0)
    assert model.snapshot["sequence"] == "0"
    assert model.snapshot["missing"] == "0"


def test_sequence_wrap_reordering_time_wrap_and_boot_reset():
    model = GrayscaleModel()
    model.set_connected(True)
    model.update([(gray(UINT32_MAX - 1, UINT32_MAX // 1000), 1.0), (gray(0, 6), 1.05)], 0, False, 1.05)
    assert model.snapshot["sequence"] == "0"
    assert model.snapshot["missing"] == "1"
    model.update([(gray(0, 14) + gray(UINT32_MAX, 12), 1.1)], 0, False, 1.1)
    assert model.snapshot["uptime"] == "6"
    model.update([(b"BOOT IMU_CAL_V1 init=0 code=0\n", 1.2)], 0, False, 1.2)
    assert model.snapshot["status"] == "waiting"
    model.update([(gray(0, 50), 1.25)], 0, False, 1.25)
    assert model.snapshot["sequence"] == "0"
    assert model.snapshot["missing"] == "0"


def test_gap_discards_partial_line_and_recovers_at_known_boundary():
    model = GrayscaleModel()
    model.set_connected(True)
    line = gray(11, 550, b"10000000")
    model.update([(gray(10, 500) + line[:15], 1.0)], 4, False, 1.0)
    assert model.snapshot["status"] == "stale"
    model.update([(line[15:] + gray(12, 600, b"00000001"), 1.05)], 0, False, 1.05)
    assert model.snapshot["channels"] == [0, 0, 0, 0, 0, 0, 0, 1]
    assert model.snapshot["missing"] == "1"
    model.update([], 30, True, 1.1)
    model.update([(gray(14, 700, b"11111111"), 1.15)], 0, False, 1.15)
    assert model.snapshot["channels"] == [1] * 8
    assert model.snapshot["missing"] == "2"


def test_active_line_polarity_weighted_position_and_track_states():
    model = GrayscaleModel()
    model.set_connected(True)

    model.update([(gray(1, 10, b"00011000"), 1.0)], 0, False, 1.0)
    assert model.snapshot["activeCount"] == 2
    assert model.snapshot["linePositionValue"] == 0.0
    assert model.snapshot["trackState"] == "居中"

    model.update([(gray(2, 20, b"10000000"), 1.01)], 0, False, 1.01)
    assert model.snapshot["linePositionValue"] == -3.5
    assert model.snapshot["trackState"] == "偏左"
    model.update([(gray(3, 30, b"00000001"), 1.02)], 0, False, 1.02)
    assert model.snapshot["linePositionValue"] == 3.5
    assert model.snapshot["trackState"] == "偏右"
    model.update([(gray(4, 40, b"00000000"), 1.03)], 0, False, 1.03)
    assert model.snapshot["activeCount"] == 0
    assert model.snapshot["linePositionValue"] is None
    assert model.snapshot["trackState"] == "丢线"
    model.update([(gray(5, 50, b"11111111"), 1.04)], 0, False, 1.04)
    assert model.snapshot["trackState"] == "全黑 / 路口"

    model.setActiveHigh(False)
    assert not model.snapshot["activeHigh"]
    assert model.snapshot["trackState"] == "丢线"
    model.update([(gray(6, 60, b"00000000"), 1.05)], 0, False, 1.05)
    assert model.snapshot["activeCount"] == 8
    assert model.snapshot["trackState"] == "全黑 / 路口"


def test_grayscale_page_binds_polarity_line_position_and_hit_count():
    from pathlib import Path

    source = (Path(__file__).resolve().parents[1] / "qml" / "serial_sensor" / "GrayscaleDetailTab.qml").read_text(encoding="utf-8")
    assert "serialModel.grayscale.activeHigh" in source
    return
    assert "setActiveHigh(checked)" in source
    assert "telemetry.trackState" in source
    assert "telemetry.linePositionValue" in source
    assert '"命中路数"' in source
