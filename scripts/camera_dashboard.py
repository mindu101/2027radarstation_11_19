#!/usr/bin/env python3
"""ET3 相机 + 融合监控界面（PyQt5，ROS 1）。

容器内运行：读取宿主相机流程写出的 .logs/camera/state.json 和 frame-*.jpg，
订阅 /radar/fusion/targets，在同一个窗口显示：
  - 相机画面与检测框（track_id / class_id / 地图位置）
  - 场地小地图（field.jpg）与融合位置
  - 相机与融合链路状态

不依赖 cv2：图像用 QPixmap 加载，框用 QPainter 绘制。
"""
import json
import math
import sys
import threading
import time
from pathlib import Path

import rospy
from et3_vision_interface.msg import FusionTargetArray

from PyQt5 import QtCore, QtGui, QtWidgets

PROJECT = Path(__file__).resolve().parents[1]
STATE_FILE = PROJECT / ".logs/camera/state.json"
FRAME_DIR = PROJECT / ".logs/camera"
FIELD_IMAGE = PROJECT / "field.jpg"
FUSION_CONFIG = PROJECT / "src/fusion/kalman_filter/config/fusion.yaml"
BRIDGE_CONFIG = PROJECT / "src/camera/bridge/config/camera_bridge.yaml"

SOURCE_NAMES = {0: "none", 1: "radio", 2: "cam+lidar", 3: "camera", 4: "lidar"}
SOURCE_COLORS = {
    0: QtGui.QColor("#888888"),
    1: QtGui.QColor("#ffc83d"),
    2: QtGui.QColor("#4dff88"),
    3: QtGui.QColor("#4ea1ff"),
    4: QtGui.QColor("#d17bff"),
}


def load_yaml(path):
    try:
        import yaml
        with open(path, "r", encoding="utf-8") as handle:
            return yaml.safe_load(handle) or {}
    except Exception:
        return {}


FUSION_CFG = load_yaml(FUSION_CONFIG)
BRIDGE_CFG = load_yaml(BRIDGE_CONFIG)
FIELD_LENGTH_M = float(FUSION_CFG.get("field_length_m", 28.0))
FIELD_WIDTH_M = float(FUSION_CFG.get("field_width_m", 15.0))
ROBOT_NUMBERS = [int(value) for value in FUSION_CFG.get("robot_numbers", [1, 2, 3, 4, 5, 7])]
CLASS_IDS = BRIDGE_CFG.get("class_ids", {}) or {}
BLUE_CLASSES = [int(value) for value in CLASS_IDS.get("blue", [])]
RED_CLASSES = [int(value) for value in CLASS_IDS.get("red", [])]


def class_label(class_id):
    """把模型类别映射成 B3 / R3 / C254 这样的短标签。"""
    in_blue = class_id in BLUE_CLASSES
    in_red = class_id in RED_CLASSES
    if in_blue and not in_red:
        index = BLUE_CLASSES.index(class_id)
        robot = ROBOT_NUMBERS[index] if index < len(ROBOT_NUMBERS) else class_id
        return f"B{robot}"
    if in_red and not in_blue:
        index = RED_CLASSES.index(class_id)
        robot = ROBOT_NUMBERS[index] if index < len(ROBOT_NUMBERS) else class_id
        return f"R{robot}"
    return f"C{class_id}"


def fusion_label(target_id):
    side = "B" if target_id < 6 else "R"
    index = target_id % 6
    robot = ROBOT_NUMBERS[index] if index < len(ROBOT_NUMBERS) else target_id
    return f"{side}{robot}"


def read_state():
    try:
        return json.loads(STATE_FILE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


class CameraView(QtWidgets.QWidget):
    """相机画面 + 检测框。"""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(620, 420)
        self.pixmap = None
        self.targets = []
        self.image_size = (0, 0)
        self.sequence = -1
        self.setAutoFillBackground(False)

    def update_frame(self, pixmap, targets, image_size, sequence):
        self.pixmap = pixmap
        self.targets = targets or []
        self.image_size = image_size
        self.sequence = sequence
        self.update()

    def _image_rect(self):
        if self.pixmap is None or self.pixmap.isNull():
            return QtCore.QRect()
        pw, ph = self.pixmap.width(), self.pixmap.height()
        if pw <= 0 or ph <= 0:
            return QtCore.QRect()
        scale = min(self.width() / pw, self.height() / ph)
        width, height = int(pw * scale), int(ph * scale)
        return QtCore.QRect((self.width() - width) // 2,
                            (self.height() - height) // 2, width, height)

    def paintEvent(self, _event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.fillRect(self.rect(), QtGui.QColor("#12161d"))
        if self.pixmap is None or self.pixmap.isNull():
            painter.setPen(QtGui.QColor("#8a93a5"))
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter,
                             "等待 /camera_lidarstation 图像……")
            painter.end()
            return
        rect = self._image_rect()
        painter.drawPixmap(rect, self.pixmap)
        self._draw_boxes(painter, rect)
        painter.setPen(QtGui.QPen(QtGui.QColor("#3b4352"), 1))
        painter.drawRect(rect.adjusted(0, 0, -1, -1))
        painter.end()

    def _draw_boxes(self, painter, rect):
        if not self.targets:
            return
        state_width, state_height = self.image_size
        if state_width <= 0 or state_height <= 0:
            state_width, state_height = self.pixmap.width(), self.pixmap.height()
        scale_x = rect.width() / float(state_width)
        scale_y = rect.height() / float(state_height)
        font = QtGui.QFont(painter.font())
        font.setPointSize(9)
        painter.setFont(font)
        for target in self.targets:
            bbox = target.get("bbox")
            if not isinstance(bbox, list) or len(bbox) != 4:
                continue
            x, y, width, height = [float(value) for value in bbox]
            box = QtCore.QRectF(rect.left() + x * scale_x,
                                rect.top() + y * scale_y,
                                width * scale_x, height * scale_y)
            class_id = int(target.get("class_id", -1))
            color = QtGui.QColor("#66e0ff") if class_id >= 0 else QtGui.QColor("#b0b0b0")
            painter.setPen(QtGui.QPen(color, 2))
            painter.setBrush(QtCore.Qt.NoBrush)
            painter.drawRect(box)
            label = f"T{target.get('track_id', '?')} {class_label(class_id)}"
            position = target.get("position")
            if isinstance(position, list) and len(position) == 2:
                try:
                    label += f" ({float(position[0]):.1f},{float(position[1]):.1f})"
                except (TypeError, ValueError):
                    pass
            metrics = painter.fontMetrics()
            label_width = metrics.horizontalAdvance(label) + 8
            label_height = metrics.height() + 4
            label_x = box.left()
            label_y = max(rect.top(), box.top() - label_height - 2)
            painter.fillRect(QtCore.QRectF(label_x, label_y, label_width, label_height),
                             QtGui.QColor(0, 0, 0, 175))
            painter.setPen(QtGui.QColor("#ffffff"))
            painter.drawText(QtCore.QRectF(label_x + 4, label_y, label_width, label_height),
                             QtCore.Qt.AlignVCenter | QtCore.Qt.AlignLeft, label)


class MinimapView(QtWidgets.QWidget):
    """field.jpg 小地图 + 融合位置。"""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(460, 360)
        self.field_pixmap = QtGui.QPixmap(str(FIELD_IMAGE))
        self.fusion_targets = []
        self.camera_targets = []
        self.flip_x = False
        self.flip_y = True
        self.sequence = -1

    def set_flip(self, flip_x, flip_y):
        self.flip_x = bool(flip_x)
        self.flip_y = bool(flip_y)
        self.update()

    def set_fusion_targets(self, targets):
        self.fusion_targets = targets or []

    def set_camera_targets(self, targets):
        self.camera_targets = targets or []

    def _image_rect(self):
        if self.field_pixmap.isNull():
            return self.rect()
        pw, ph = self.field_pixmap.width(), self.field_pixmap.height()
        if pw <= 0 or ph <= 0:
            return self.rect()
        scale = min(self.width() / pw, self.height() / ph)
        width, height = int(pw * scale), int(ph * scale)
        return QtCore.QRect((self.width() - width) // 2,
                            (self.height() - height) // 2, width, height)

    def _to_widget(self, x_m, y_m):
        rect = self._image_rect()
        x_ratio = x_m / max(FIELD_LENGTH_M, 1e-6)
        y_ratio = y_m / max(FIELD_WIDTH_M, 1e-6)
        if self.flip_x:
            x_ratio = 1.0 - x_ratio
        if self.flip_y:
            y_ratio = 1.0 - y_ratio
        return QtCore.QPointF(rect.left() + x_ratio * rect.width(),
                              rect.top() + y_ratio * rect.height())

    def _inside(self, x_m, y_m):
        return 0.0 <= x_m <= FIELD_LENGTH_M and 0.0 <= y_m <= FIELD_WIDTH_M

    def paintEvent(self, _event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.fillRect(self.rect(), QtGui.QColor("#12161d"))
        rect = self._image_rect()
        if not self.field_pixmap.isNull():
            painter.drawPixmap(rect, self.field_pixmap)
        else:
            painter.setPen(QtGui.QColor("#8a93a5"))
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter,
                             f"找不到场地图片 {FIELD_IMAGE.name}")
        painter.setPen(QtGui.QPen(QtGui.QColor("#3b4352"), 1))
        painter.drawRect(rect.adjusted(0, 0, -1, -1))

        self._draw_camera_targets(painter)
        self._draw_fusion_targets(painter)
        self._draw_legend(painter, rect)
        painter.end()

    def _draw_camera_targets(self, painter):
        pen = QtGui.QPen(QtGui.QColor(220, 235, 255, 190), 2)
        painter.setPen(pen)
        painter.setBrush(QtCore.Qt.NoBrush)
        for target in self.camera_targets:
            position = target.get("position")
            if not isinstance(position, list) or len(position) != 2:
                continue
            try:
                x_m, y_m = float(position[0]), float(position[1])
            except (TypeError, ValueError):
                continue
            if not self._inside(x_m, y_m):
                continue
            point = self._to_widget(x_m, y_m)
            painter.drawEllipse(point, 4, 4)
            painter.drawLine(QtCore.QPointF(point.x() - 7, point.y()),
                             QtCore.QPointF(point.x() + 7, point.y()))
            painter.drawLine(QtCore.QPointF(point.x(), point.y() - 7),
                             QtCore.QPointF(point.x(), point.y() + 7))

    def _draw_fusion_targets(self, painter):
        font = QtGui.QFont(painter.font())
        font.setPointSize(9)
        font.setBold(True)
        painter.setFont(font)
        for target in self.fusion_targets:
            if not bool(getattr(target, "valid", False)):
                continue
            x_m, y_m = float(target.x_m), float(target.y_m)
            if not self._inside(x_m, y_m):
                continue
            point = self._to_widget(x_m, y_m)
            source = int(getattr(target, "source", 0))
            color = SOURCE_COLORS.get(source, QtGui.QColor("#ffffff"))
            painter.setPen(QtGui.QPen(QtGui.QColor("#ffffff"), 1.5))
            painter.setBrush(QtGui.QBrush(color))
            painter.drawEllipse(point, 8, 8)
            # 速度箭头：0.5 秒后的预测位置
            vx = float(getattr(target, "velocity_x_mps", 0.0))
            vy = float(getattr(target, "velocity_y_mps", 0.0))
            if math.hypot(vx, vy) > 0.15:
                end_x = x_m + vx * 0.5
                end_y = y_m + vy * 0.5
                if self._inside(end_x, end_y):
                    end = self._to_widget(end_x, end_y)
                    painter.setPen(QtGui.QPen(color, 2))
                    painter.drawLine(point, end)
            label = (f"{fusion_label(int(target.target_id))}"
                     f" {SOURCE_NAMES.get(source, source)}")
            metrics = painter.fontMetrics()
            width = metrics.horizontalAdvance(label) + 10
            height = metrics.height() + 4
            label_x = point.x() + 10
            label_y = point.y() - height / 2.0
            if label_x + width > self.width() - 4:
                label_x = point.x() - width - 10
            painter.fillRect(QtCore.QRectF(label_x, label_y, width, height),
                             QtGui.QColor(0, 0, 0, 185))
            painter.setPen(QtGui.QColor("#ffffff"))
            painter.drawText(QtCore.QRectF(label_x + 5, label_y, width, height),
                             QtCore.Qt.AlignVCenter | QtCore.Qt.AlignLeft, label)

    def _draw_legend(self, painter, rect):
        font = QtGui.QFont(painter.font())
        font.setPointSize(8)
        painter.setFont(font)
        entries = [
            ("radio", SOURCE_COLORS[1]),
            ("cam+lidar", SOURCE_COLORS[2]),
            ("camera", SOURCE_COLORS[3]),
            ("lidar", SOURCE_COLORS[4]),
        ]
        panel_width = 150
        panel_height = 22 + 16 * len(entries)
        x = rect.left() + 8
        y = rect.bottom() - panel_height - 8
        painter.fillRect(QtCore.QRectF(x, y, panel_width, panel_height),
                         QtGui.QColor(8, 12, 18, 205))
        painter.setPen(QtGui.QPen(QtGui.QColor("#46506240"), 1))
        painter.setBrush(QtCore.Qt.NoBrush)
        painter.drawRect(QtCore.QRectF(x, y, panel_width, panel_height))
        painter.setPen(QtGui.QColor("#e8edf5"))
        painter.drawText(QtCore.QRectF(x + 8, y + 4, panel_width - 12, 15),
                         QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter,
                         f"field {FIELD_LENGTH_M:.0f} × {FIELD_WIDTH_M:.0f} m")
        row_y = y + 22
        for name, color in entries:
            painter.setBrush(QtGui.QBrush(color))
            painter.setPen(QtGui.QPen(QtGui.QColor("#ffffff"), 1))
            painter.drawEllipse(QtCore.QPointF(x + 12, row_y + 6), 4, 4)
            painter.setPen(QtGui.QColor("#d8deea"))
            painter.drawText(QtCore.QRectF(x + 22, row_y, panel_width - 28, 14),
                             QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter, name)
            row_y += 16


class DashboardWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ET3 Camera + Fusion Monitor")
        self.resize(1500, 900)
        self.setStyleSheet(
            "QMainWindow { background: #171b22; }"
            "QLabel#panelTitle { color: #e8edf5; font-size: 15px; font-weight: bold; }"
            "QLabel#hint { color: #8a93a5; font-size: 11px; }"
            "QCheckBox { color: #d8deea; }"
            "QStatusBar { color: #d8deea; background: #202632; }"
        )
        self._lock = threading.Lock()
        self._fusion_targets = []
        self._last_sequence = -1
        self._last_pixmap = None
        self._last_state = {}

        self.camera_view = CameraView()
        self.minimap = MinimapView()

        camera_panel = QtWidgets.QWidget()
        camera_layout = QtWidgets.QVBoxLayout(camera_panel)
        camera_layout.setContentsMargins(8, 8, 4, 8)
        camera_title = QtWidgets.QLabel("Camera view  ·  YOLO + ByteTrack + PnP")
        camera_title.setObjectName("panelTitle")
        camera_layout.addWidget(camera_title)
        camera_layout.addWidget(self.camera_view, 1)

        map_panel = QtWidgets.QWidget()
        map_layout = QtWidgets.QVBoxLayout(map_panel)
        map_layout.setContentsMargins(4, 8, 8, 8)
        map_title = QtWidgets.QLabel("Fusion minimap  ·  field.jpg")
        map_title.setObjectName("panelTitle")
        map_layout.addWidget(map_title)
        map_layout.addWidget(self.minimap, 1)
        controls = QtWidgets.QHBoxLayout()
        self.flip_x = QtWidgets.QCheckBox("Flip X")
        self.flip_y = QtWidgets.QCheckBox("Flip Y")
        self.flip_y.setChecked(True)
        reset_view = QtWidgets.QPushButton("Reset view")
        controls.addWidget(self.flip_x)
        controls.addWidget(self.flip_y)
        controls.addWidget(reset_view)
        controls.addStretch(1)
        map_layout.addLayout(controls)
        hint = QtWidgets.QLabel("○ camera detection    ● fused target")
        hint.setObjectName("hint")
        map_layout.addWidget(hint)

        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        splitter.addWidget(camera_panel)
        splitter.addWidget(map_panel)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)
        splitter.setSizes([900, 600])
        self.setCentralWidget(splitter)

        self.status = QtWidgets.QLabel("等待相机快照……")
        self.statusBar().addWidget(self.status, 1)

        self.flip_x.toggled.connect(self._apply_flip)
        self.flip_y.toggled.connect(self._apply_flip)
        reset_view.clicked.connect(self._reset_view)
        self._apply_flip()

        self.subscriber = rospy.Subscriber(
            "/radar/fusion/targets", FusionTargetArray, self._on_fusion, queue_size=1)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._poll)
        self.timer.start(100)

    def _apply_flip(self):
        self.minimap.set_flip(self.flip_x.isChecked(), self.flip_y.isChecked())

    def _reset_view(self):
        self.flip_x.setChecked(False)
        self.flip_y.setChecked(True)

    def _on_fusion(self, message):
        with self._lock:
            self._fusion_targets = list(message.targets)

    def _poll(self):
        state = read_state()
        now = time.time()
        if state is not None:
            sequence = int(state.get("sequence", -1))
            if sequence != self._last_sequence:
                self._last_sequence = sequence
                pixmap = QtGui.QPixmap(str(FRAME_DIR / f"frame-{sequence}.jpg"))
                if not pixmap.isNull():
                    self._last_pixmap = pixmap
                self._last_state = state
                self.camera_view.update_frame(
                    self._last_pixmap, state.get("targets", []),
                    (state.get("width", 0), state.get("height", 0)), sequence)
                self.minimap.set_camera_targets(state.get("targets", []))
        with self._lock:
            fusion_targets = list(self._fusion_targets)
        self.minimap.set_fusion_targets(fusion_targets)
        self.minimap.update()

        if state is None:
            self.status.setText("等待相机快照……  (./scripts/camera-pipeline.sh start)")
            self.status.setStyleSheet("color: #ff8f8f;")
            return
        timestamp_ms = float(state.get("timestamp_ms", 0) or 0)
        age = max(0.0, now - timestamp_ms / 1000.0) if timestamp_ms > 0 else 999.0
        camera_targets = state.get("targets", []) or []
        valid_fusion = [target for target in fusion_targets if bool(getattr(target, "valid", False))]
        stale = age > 1.0
        color = "#ff8f8f" if stale else "#9fe6a0"
        self.status.setStyleSheet(f"color: {color};")
        self.status.setText(
            f"SEQ {self._last_sequence}   frame age {age:.2f}s   "
            f"calibrated={state.get('calibrated', False)}   "
            f"camera targets {len(camera_targets)}   "
            f"fusion valid {len(valid_fusion)}   "
            f"source file: .logs/camera/state.json")

    def closeEvent(self, event):
        self.timer.stop()
        try:
            rospy.signal_shutdown("dashboard closed")
        except Exception:
            pass
        super().closeEvent(event)


def main():
    rospy.init_node("camera_dashboard", anonymous=True, disable_signals=True)
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_UseHighDpiPixmaps, True)
    app = QtWidgets.QApplication(sys.argv)
    window = DashboardWindow()
    spin_thread = threading.Thread(target=rospy.spin, daemon=True)
    spin_thread.start()
    window.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
