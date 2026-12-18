"""Generate multi-resolution app_icon.ico from app_icon.svg using PySide6."""
from __future__ import annotations

import struct
from pathlib import Path
from PySide6.QtCore import QBuffer, QIODevice, Qt
from PySide6.QtGui import QGuiApplication, QImage, QPainter
from PySide6.QtSvg import QSvgRenderer

SIZES = (16, 24, 32, 48, 64, 128, 256)


def generate_ico(svg_path: Path, ico_path: Path) -> None:
    app = QGuiApplication.instance() or QGuiApplication([])
    _ = app
    renderer = QSvgRenderer(str(svg_path))
    if not renderer.isValid():
        raise ValueError(f"Invalid SVG: {svg_path}")

    png_blobs: list[tuple[int, bytes]] = []
    for size in SIZES:
        image = QImage(size, size, QImage.Format.Format_RGBA8888)
        image.fill(Qt.GlobalColor.transparent)
        painter = QPainter(image)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        renderer.render(painter)
        painter.end()

        buf = QBuffer()
        buf.open(QIODevice.OpenModeFlag.WriteOnly)
        image.save(buf, "PNG")
        png_blobs.append((size, bytes(buf.data())))

    # Pack ICO header + directory + PNG images
    count = len(png_blobs)
    header = struct.pack("<HHH", 0, 1, count)
    offset = 6 + 16 * count
    entries = bytearray()
    payload = bytearray()
    for size, blob in png_blobs:
        w = 0 if size >= 256 else size
        h = 0 if size >= 256 else size
        entries.extend(struct.pack("<BBBBHHII", w, h, 0, 0, 1, 32, len(blob), offset))
        payload.extend(blob)
        offset += len(blob)

    ico_path.parent.mkdir(parents=True, exist_ok=True)
    ico_path.write_bytes(header + entries + payload)


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1]
    generate_ico(root / "assets" / "app_icon.svg", root / "assets" / "app_icon.ico")
    print("Generated app_icon.ico successfully")
