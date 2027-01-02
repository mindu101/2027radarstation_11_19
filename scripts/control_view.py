"""Presentation helpers for the standalone Qt console."""
from functools import lru_cache

import numpy as np
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
from PyQt5.QtSvg import QSvgRenderer

from pcd_io import read_pcd_xyz

HEADING = 'font-size:17px; font-weight:bold; color:#1b3045;'
MUTED = 'font-size:13px; color:#61798e;'

GLYPHS = {
    'radar': 'M21 12a9 9 0 1 1-9-9 M17 12a5 5 0 1 1-5-5 M12 12l8-8 M12 11a1 1 0 1 0 .1 0',
    'home': 'M3 3h7v7H3z M14 3h7v7h-7z M3 14h7v7H3z M14 14h7v7h-7z',
    'camera': 'M3 7h4l2-3h6l2 3h4v13H3z M16 13a4 4 0 1 1-8 0 4 4 0 1 1 8 0',
    'map': 'M3 5l6-2 6 2 6-2v16l-6 2-6-2-6 2z M9 3v16 M15 5v16',
    'target': 'M4 9V4h5 M15 4h5v5 M20 15v5h-5 M9 20H4v-5 M16 12a4 4 0 1 1-8 0 4 4 0 1 1 8 0',
    'pulse': 'M2 12h5l3-8 4 16 3-8h5',
    'folder': 'M3 6v-2h7l3 3h8v13H3z M3 10h18',
    'play': 'M6 4l13 8-13 8z',
    'restart': 'M4 10a8 8 0 1 1 2 8 M4 4v6h6',
    'stop': 'M5 5h14v14H5z',
    'terminal': 'M4 5l7 7-7 7 M13 19h7',
    'screen': 'M3 4h18v13H3z M9 21h6 M12 17v4 M6 11h3l2-3 3 6 2-3h2',
    'save': 'M12 3v12 M7 10l5 5 5-5 M4 15v5h16v-5',
    'arrow': 'M6 18L18 6 M7 6h11v11',
    'check': 'M20 12a8 8 0 1 1-8-8 M9 11l3 3 9-10',
    'config': 'M3 6h5m4 0h9M3 12h10m4 0h4M3 18h3m4 0h11 M8 4h4v4H8z M13 10h4v4h-4z M6 16h4v4H6z',
    'book': 'M5 4h14v16H5z M9 4v16 M12 9h4 M12 13h3',
}


@lru_cache(maxsize=80)
def icon(key, color='#335168', size=20):
    pix = G.QPixmap(size * 2, size * 2)
    pix.fill(C.Qt.transparent)
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24">'
           f'<path fill="none" stroke="{color}" stroke-width="1.8" stroke-linecap="round" '
           f'stroke-linejoin="round" d="{GLYPHS[key]}"/></svg>')
    painter = G.QPainter(pix)
    QSvgRenderer(svg.encode()).render(painter)
    painter.end()
    pix.setDevicePixelRatio(2)
    return G.QIcon(pix)


def layout(parent, vertical=False, pad=0, gap=10):
    box = W.QVBoxLayout(parent) if vertical else W.QHBoxLayout(parent)
    box.setContentsMargins(*((pad,) * 4 if isinstance(pad, int) else pad))
    box.setSpacing(gap)
    return box


def label(text, style=''):
    item = W.QLabel(text)
    item.setTextFormat(C.Qt.PlainText)
    item.setStyleSheet(style)
    return item


def button(text, callback, kind='', glyph='', color='#41556b'):
    item = W.QPushButton(text)
    item.setObjectName(kind)
    item.setCursor(C.Qt.PointingHandCursor)
    if glyph:
        item.setIcon(icon(glyph, color))
        item.setIconSize(C.QSize(18, 18))
    item.clicked.connect(lambda: callback())
    return item


def point_cloud(path):
    """Oblique preview of a sampled ET3 frame or a configured static PCD."""
    cloud = np.load(path, allow_pickle=False) if path.suffix == '.npy' else read_pcd_xyz(path)
    if not len(cloud):
        raise ValueError('地图没有有效点')
    x, y, z = cloud.T
    u, v = 0.84*x - 0.54*y, 0.27*x + 0.42*y - 0.87*z
    scale = min(954 / max(np.ptp(u), 1e-6), 324 / max(np.ptp(v), 1e-6))
    px = np.rint((u - (u.min()+u.max())/2)*scale+480).astype(int)
    py = np.rint((v - (v.min()+v.max())/2)*scale+165).astype(int)
    low, high = np.percentile(z, [2, 98])
    height = np.clip((z-low)/max(high-low, 1e-6), 0, 1)[:, None]
    colors = np.array([32, 120, 176, 180]) + height * [74, 134, 38, 75]
    canvas = np.zeros((330, 960, 4), dtype=np.uint8)
    for dx, dy in [(0, 0), (1, 0), (0, 1)]:
        canvas[py+dy, px+dx] = colors
    image = G.QImage(canvas.data, 960, 330, G.QImage.Format_RGBA8888)
    return G.QPixmap.fromImage(image.copy()), len(cloud)


class MapBanner(W.QFrame):
    pixmap = None
    caption = ''

    def paintEvent(self, event):
        p = G.QPainter(self)
        p.setRenderHint(G.QPainter.Antialiasing)
        p.setRenderHint(G.QPainter.SmoothPixmapTransform)
        shape = G.QPainterPath()
        shape.addRoundedRect(C.QRectF(self.rect()), 14, 14)
        fill = G.QLinearGradient(0, 0, self.width(), self.height())
        fill.setColorAt(0, G.QColor('#102139'))
        fill.setColorAt(1, G.QColor('#10374b'))
        p.fillPath(shape, fill)
        p.setClipPath(shape)
        w, h = self.width(), self.height()
        start = max(446, int(w * .43))
        p.setClipRect(start, 0, w-start, h, C.Qt.IntersectClip)
        p.setPen(G.QPen(G.QColor(99, 203, 214, 26), 1))
        for x in range(start-h*3, w+h*3, 54):
            p.drawLine(x, 0, x+2*h, h)
            p.drawLine(x, 0, x-2*h, h)
        if self.pixmap:
            target = self.pixmap.size().scaled(w-start, h-28, C.Qt.KeepAspectRatio)
            p.drawPixmap(C.QRect((start+w-target.width())//2, (h-target.height())//2-7,
                                 target.width(), target.height()), self.pixmap)
        fade = G.QLinearGradient(start, 0, start+76, 0)
        fade.setColorAt(0, G.QColor('#102b41'))
        fade.setColorAt(1, G.QColor(16, 43, 65, 0))
        p.fillRect(start, 0, 76, h, fade)
        p.setPen(G.QColor('#aed0dc'))
        p.drawText(C.QRect(start, h-32, max(0, w-start-20), 24),
                   C.Qt.AlignRight | C.Qt.AlignVCenter, self.caption)
        p.end()


STYLE = """
QWidget {font-family: 'Noto Sans CJK SC', sans-serif; font-size:14px; color:#1c3247;}
QWidget#base {background:#eff3f7;}
QWidget#rail {background:#101f32;}
QFrame#panel, QFrame#tools {background:white; border:1px solid #dbe4ec; border-radius:13px;}
QPushButton {border:1px solid #d6e0e9; border-radius:7px; padding:8px 15px;
             background:white; color:#274359; font-weight:500;}
QPushButton:hover {background:#e3f5f4; border-color:#5abdb4; color:#00776d;}
QPushButton:pressed {background:#c7ecea;}
QPushButton#nav {text-align:left; background:transparent; color:#b2c3d4; font-size:15px;
                  border:0; padding:13px 16px;}
QPushButton#nav:hover {background:#1a3249;}
QPushButton#nav:checked {background:#19434a; color:#62ecd0; font-weight:bold;}
QPushButton#go {background:#54ebca; border:0; color:#0c363b; font-weight:bold; padding:11px 20px;}
QPushButton#go:hover {background:#81f9dc;}
QPushButton#glass, QPushButton#halt {background:#213e54; color:#edf9ff; border:1px solid #486076; padding:10px 14px;}
QPushButton#glass:hover {background:#33526a;}
QPushButton#halt {color:#ffb7b9; background:#413444; border-color:#734858;}
QPushButton#halt:hover {background:#694153;}
QPushButton#main {color:#007669; background:#e4f8f3; border-color:#a7e4d7;}
QPushButton#main:hover {background:#c0f0e4;}
QPushButton#stop {color:#b74351;}
QPushButton#quick {text-align:left; padding:14px; background:white; border-radius:10px; font-size:15px;}
QPushButton#quick:hover {background:#f6fffd; border-color:#16aa94;}
QPushButton#small {font-size:13px; padding:5px 10px;}
QPushButton#small:checked {background:#e2f6f1; color:#006e61;}
QPushButton:disabled, QPushButton#quick:disabled, QPushButton#main:disabled,
QPushButton#stop:disabled {background:#e7edf2;color:#8999a7;border-color:#d8e0e8;}
QPushButton#go:disabled, QPushButton#glass:disabled, QPushButton#halt:disabled {background:#294154;color:#8296aa;}
QCheckBox {color:#c7d9eb; spacing:7px; font-size:13px;}
QCheckBox:disabled {color:#728398;}
QCheckBox::indicator {width:14px; height:14px; border:1px solid #7894a7; border-radius:4px; background:#192f44;}
QCheckBox::indicator:checked {background:#54ebca; border:3px solid #345b65; width:10px; height:10px;}
QComboBox {background:#f6f9fc; border:1px solid #d6e0e9; border-radius:6px; padding:5px 8px;}
QComboBox QAbstractItemView {background:white; selection-background-color:#c4efe9; selection-color:#005650;}
QPlainTextEdit {background:#101d2e; color:#d3e2ef; font-family:'DejaVu Sans Mono','Noto Sans Mono CJK SC';
                font-size:14px; padding:12px; border:0; border-radius:9px;}
QScrollArea {background:transparent; border:0;}
QScrollBar:vertical {background:transparent; width:9px;}
QScrollBar::handle:vertical {background:#899dac; border-radius:4px; min-height:24px;}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {height:0;}
QToolTip {background:white; color:#173546; border:1px solid #93b2b8; padding:5px;}
"""
