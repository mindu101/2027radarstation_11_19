#!/usr/bin/env python3
"""ET3 相机 + 融合监控界面（PyQt5，ROS 1）。

容器内运行：读取宿主相机流程写出的 .logs/camera/state.json 和 frame-*.jpg，
订阅 /radar/fusion/targets，在同一个窗口显示：
  - 相机画面与检测框（track_id / class_id / 地图位置）
  - ET3 实时点云、雷达轨迹、相机检测和融合位置（可切换静态底图）
  - 相机与融合链路状态

不依赖 cv2：图像用 QPixmap 加载，框用 QPainter 绘制。
"""
from collections import Counter
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np
from pcd_io import read_pcd_xyz
from live_cloud import cloud_xyz
from sensor_msgs.msg import PointCloud2
import rospy
try:
    from et3_vision_interface.msg import FusionTargetArray
except Exception:  # message package not sourced / offline
    FusionTargetArray = None
try:
    from et3_radar_msgs.msg import TargetStateArray
except Exception:
    TargetStateArray = None

from PyQt5 import QtCore, QtGui, QtWidgets

PROJECT = Path(__file__).resolve().parents[1]
GLOBAL_CONFIG = PROJECT / "src/lidar/localization/config/et3.yaml"
LOCALIZATION_PACKAGE = PROJECT / "src/lidar/localization"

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


def project_path(value, fallback):
    path = Path(str(value) if value else fallback).expanduser()
    return path if path.is_absolute() else PROJECT / path


def master_reachable(timeout=1.5):
    import socket
    import xmlrpc.client

    class TimeoutTransport(xmlrpc.client.Transport):
        def make_connection(self, host):
            connection = super(TimeoutTransport, self).make_connection(host)
            connection.timeout = timeout
            return connection

    uri = os.environ.get("ROS_MASTER_URI", "http://localhost:11311")
    try:
        proxy = xmlrpc.client.ServerProxy(uri, transport=TimeoutTransport())
        code, _, _ = proxy.getSystemState("/camera_dashboard")
        return code == 1
    except Exception:
        return False


GLOBAL_CFG = load_yaml(GLOBAL_CONFIG)
DASHBOARD_CFG = GLOBAL_CFG.get("dashboard", {}) or {}
MINIMAP_CFG = DASHBOARD_CFG.get("minimap", {}) or {}
MINIMAP_SOURCE = str(MINIMAP_CFG.get("source", "field_image")).strip().lower()
CLOUD_MODES = ("live_cloud", "pcd_map")
if MINIMAP_SOURCE == "live_cloud" and GLOBAL_CFG.get("fusion", {}).get("input_mode") == "camera_radio":
    MINIMAP_SOURCE = "field_image"
if MINIMAP_SOURCE not in ("field_image", "camera_frame", *CLOUD_MODES):
    MINIMAP_SOURCE = "field_image"
LIDAR_CFG = DASHBOARD_CFG.get("lidar", {}) or {}
CLOUD_TOPIC = str(LIDAR_CFG.get("cloud_topic", "/radar/cloud_map"))
CLOUD_TIMEOUT = float(LIDAR_CFG.get("cloud_timeout_seconds", 1.0))
MAP_FRAME = GLOBAL_CFG.get("map_frame", "map")
PREVIEW = PROJECT / ".logs/live/et3_preview.npy"
LIDAR_TRACK_TOPIC = str(LIDAR_CFG.get("track_topic", "/radar/tracks"))


def resolve_pcd_path():
    configured = str(MINIMAP_CFG.get("pcd_path", "") or "").strip()
    if configured:
        path = Path(configured).expanduser()
        return path if path.is_absolute() else PROJECT / path
    localization = GLOBAL_CFG.get("localization", {}) or {}
    pcd = str(localization.get("gicp_map_pcd", "config/RM2026.pcd"))
    path = Path(pcd)
    return path if path.is_absolute() else LOCALIZATION_PACKAGE / path


PCD_PATH = resolve_pcd_path() if MINIMAP_SOURCE == "pcd_map" else None
CAMERA_CFG = DASHBOARD_CFG.get("camera", {}) or {}
FIELD_IMAGE = project_path(MINIMAP_CFG.get("field_image", "field.jpg"), "field.jpg")
STATE_FILE = project_path(CAMERA_CFG.get("state_file", ".logs/camera/state.json"),
                          ".logs/camera/state.json")
FRAME_DIR = project_path(CAMERA_CFG.get("frame_dir", ".logs/camera"),
                         ".logs/camera")

FUSION_CFG = GLOBAL_CFG.get("fusion", {}) or {}
BRIDGE_CFG = GLOBAL_CFG.get("camera_bridge", {}) or {}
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


def render_pcd_map(path, max_dimension=1400):
    """Render the PCD top-down (x-y) to a QPixmap plus map bounds."""
    points = read_pcd_xyz(path)
    if len(points) == 0:
        raise ValueError("empty PCD: %s" % path)
    return render_cloud(points, max_dimension, live=False)


def render_cloud(points, max_dimension=900, bounds=None, live=True):
    """共用同一投影绘制实时扫描和静态地图，实时模式只扩展视野以避免画面跳动。"""
    x = points[:, 0]
    y = points[:, 1]
    z = points[:, 2]
    x_min, x_max = float(x.min()), float(x.max())
    y_min, y_max = float(y.min()), float(y.max())
    pad_x = max((x_max - x_min) * 0.03, 0.2)
    pad_y = max((y_max - y_min) * 0.03, 0.2)
    x_min -= pad_x
    x_max += pad_x
    y_min -= pad_y
    y_max += pad_y
    if bounds is not None:
        x_min, x_max = min(bounds[0], x_min), max(bounds[1], x_max)
        y_min, y_max = min(bounds[2], y_min), max(bounds[3], y_max)
    dx = max(x_max - x_min, 1e-6)
    dy = max(y_max - y_min, 1e-6)
    if dx >= dy:
        width = max_dimension
        height = max(200, int(round(max_dimension * dy / dx)))
    else:
        height = max_dimension
        width = max(200, int(round(max_dimension * dx / dy)))
    width = min(width, 2000)
    height = min(height, 2000)
    image = np.zeros((height, width, 3), dtype=np.uint8)
    image[:, :] = (14, 20, 28)
    pixel_x = ((x - x_min) / dx * (width - 1)).astype(np.int32)
    pixel_y = ((y_max - y) / dy * (height - 1)).astype(np.int32)
    inside = ((pixel_x >= 0) & (pixel_x < width) &
              (pixel_y >= 0) & (pixel_y < height))
    pixel_x = pixel_x[inside]
    pixel_y = pixel_y[inside]
    values = z[inside]
    if len(values):
        low, high = np.percentile(values, [1.0, 99.0])
        if high - low < 1e-6:
            high = low + 1.0
        ratio = np.clip((values - low) / (high - low), 0.0, 1.0)
        low_color = np.array([54, 115, 174] if live else [58, 76, 104], dtype=np.float32)
        high_color = np.array([167, 242, 250] if live else [190, 205, 225], dtype=np.float32)
        colors = (low_color[None, :] +
                  ratio[:, None] * (high_color - low_color)[None, :]).astype(np.uint8)
        image[pixel_y, pixel_x] = colors
        if live:
            image[np.minimum(pixel_y + 1, height - 1), pixel_x] = colors
            image[pixel_y, np.minimum(pixel_x + 1, width - 1)] = colors
    qimage = QtGui.QImage(image.data, width, height, image.strides[0],
                          QtGui.QImage.Format_RGB888).copy()
    return QtGui.QPixmap.fromImage(qimage), (x_min, x_max, y_min, y_max)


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
                             "Waiting for /camera_lidarstation image...")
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
    """field.jpg 小地图 + 融合位置，或当前相机帧（由 YAML 配置）。"""

    def __init__(self, source="field_image"):
        super().__init__()
        self.setMinimumSize(460, 360)
        self.source = (source if source in ("field_image", "camera_frame", *CLOUD_MODES)
                       else "field_image")
        self.field_pixmap = (QtGui.QPixmap(str(FIELD_IMAGE))
                             if self.source == "field_image" else QtGui.QPixmap())
        self.camera_pixmap = None
        self.camera_sequence = -1
        self.pcd_pixmap = None
        self.pcd_bounds = None
        self.pcd_label = ""
        self.lidar_tracks = []
        self.fusion_targets = []
        self.camera_targets = []
        self.flip_x = False
        self.flip_y = True
        self.sequence = -1

    def set_camera_frame(self, pixmap, sequence=-1):
        if self.source != "camera_frame":
            return
        self.camera_pixmap = pixmap
        self.camera_sequence = sequence
        self.update()

    def set_pcd_map(self, pixmap, bounds, label=""):
        if self.source not in CLOUD_MODES:
            return
        self.pcd_pixmap = pixmap
        self.pcd_bounds = bounds
        self.pcd_label = label
        self.update()

    def set_lidar_tracks(self, tracks):
        self.lidar_tracks = tracks or []
        self.update()

    def set_flip(self, flip_x, flip_y):
        self.flip_x = bool(flip_x)
        self.flip_y = bool(flip_y)
        self.update()

    def set_fusion_targets(self, targets):
        self.fusion_targets = targets or []

    def set_camera_targets(self, targets):
        self.camera_targets = targets or []

    def _active_pixmap(self):
        if self.source == "camera_frame":
            return self.camera_pixmap
        if self.source in CLOUD_MODES:
            return self.pcd_pixmap
        return self.field_pixmap

    def _image_rect(self):
        pixmap = self._active_pixmap()
        if pixmap is None or pixmap.isNull():
            return self.rect()
        pw, ph = pixmap.width(), pixmap.height()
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
        if self.source == "camera_frame":
            if self.camera_pixmap is not None and not self.camera_pixmap.isNull():
                painter.drawPixmap(rect, self.camera_pixmap)
            else:
                painter.setPen(QtGui.QColor("#8a93a5"))
                painter.drawText(self.rect(), QtCore.Qt.AlignCenter,
                                 "Waiting for a camera frame...\n"
                                 ".logs/camera/frame-*.jpg")
            painter.setPen(QtGui.QPen(QtGui.QColor("#3b4352"), 1))
            painter.drawRect(rect.adjusted(0, 0, -1, -1))
            self._draw_camera_frame_label(painter, rect)
            self._draw_camera_count(painter, rect)
            painter.end()
            return

        if self.source in CLOUD_MODES:
            if self.pcd_pixmap is not None and not self.pcd_pixmap.isNull():
                painter.drawPixmap(rect, self.pcd_pixmap)
            else:
                painter.setPen(QtGui.QColor("#8a93a5"))
                painter.drawText(self.rect(), QtCore.Qt.AlignCenter,
                                 ("Waiting for ET3 scans...\n" + CLOUD_TOPIC)
                                 if self.source == "live_cloud" else "PCD map not available")
            painter.setPen(QtGui.QPen(QtGui.QColor("#3b4352"), 1))
            painter.drawRect(rect.adjusted(0, 0, -1, -1))
            self._draw_pcd_targets(painter)
            if self.pcd_bounds:
                self._draw_fusion_targets(painter)
            self._draw_camera_count(painter, rect)
            painter.end()
            return

        if not self.field_pixmap.isNull():
            painter.drawPixmap(rect, self.field_pixmap)
        else:
            painter.setPen(QtGui.QColor("#8a93a5"))
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter,
                             f"Field image not found: {FIELD_IMAGE.name}")
        painter.setPen(QtGui.QPen(QtGui.QColor("#3b4352"), 1))
        painter.drawRect(rect.adjusted(0, 0, -1, -1))

        self._draw_camera_targets(painter)
        self._draw_fusion_targets(painter)
        self._draw_legend(painter, rect)
        self._draw_camera_count(painter, rect)
        painter.end()

    def _draw_camera_count(self, painter, rect):
        """Show every current camera track, including targets without a recognized ID."""
        label = f"Camera vehicles: {len(self.camera_targets)}"
        font = QtGui.QFont(painter.font())
        font.setPointSize(10)
        font.setBold(True)
        painter.setFont(font)
        metrics = painter.fontMetrics()
        width = metrics.horizontalAdvance(label) + 20
        height = metrics.height() + 12
        box = QtCore.QRectF(rect.right() - width - 8, rect.top() + 8, width, height)
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(QtGui.QColor(8, 12, 18, 215))
        painter.drawRoundedRect(box, 5, 5)
        painter.setPen(QtGui.QColor("#9fe6a0"))
        painter.drawText(box, QtCore.Qt.AlignCenter, label)

    def _draw_camera_frame_label(self, painter, rect):
        label = "camera frame"
        if self.camera_sequence >= 0:
            label += f" · SEQ {self.camera_sequence}"
        label += " · map overlay off"
        font = QtGui.QFont(painter.font())
        font.setPointSize(9)
        painter.setFont(font)
        metrics = painter.fontMetrics()
        width = metrics.horizontalAdvance(label) + 16
        box = QtCore.QRectF(rect.left() + 8, rect.top() + 8, width, 22)
        painter.fillRect(box, QtGui.QColor(8, 12, 18, 200))
        painter.setPen(QtGui.QColor("#e8edf5"))
        painter.drawText(box, QtCore.Qt.AlignCenter, label)

    def _to_widget_pcd(self, x_m, y_m):
        rect = self._image_rect()
        if self.pcd_bounds is None:
            return QtCore.QPointF(rect.center())
        x_min, x_max, y_min, y_max = self.pcd_bounds
        x_ratio = (x_m - x_min) / max(x_max - x_min, 1e-9)
        y_ratio = (y_max - y_m) / max(y_max - y_min, 1e-9)
        return QtCore.QPointF(rect.left() + x_ratio * rect.width(),
                              rect.top() + y_ratio * rect.height())

    def _pcd_camera_position(self, target):
        """Return (visibility reason, finite XY or None) for the map overlay."""
        position = target.get("position")
        if not isinstance(position, list) or len(position) != 2:
            reason = target.get("projection_status")
            return (reason if reason in ("uncalibrated", "invalid_ray", "parallel_to_plane", "behind_camera")
                    else "no_position"), None
        try:
            x_m, y_m = map(float, position)
        except (TypeError, ValueError, OverflowError):
            return "no_position", None
        if not (math.isfinite(x_m) and math.isfinite(y_m)):
            return "no_position", None
        if self.pcd_bounds is None:
            return "no_map", None
        if not self._inside_pcd(x_m, y_m):
            return "outside", (x_m, y_m)
        return "visible", (x_m, y_m)

    def camera_map_summary(self):
        counts = Counter()
        first_outside = None
        for target in self.camera_targets:
            reason, xy = self._pcd_camera_position(target)
            counts[reason] += 1
            if reason == "outside" and first_outside is None:
                first_outside = xy
        if not counts:
            return "Camera map: no detections"
        parts = [f"Camera map: {counts['visible']}/{len(self.camera_targets)} shown"]
        for key, label in (("no_map", "map unavailable"), ("no_position", "no position"),
                           ("uncalibrated", "not calibrated"), ("behind_camera", "behind camera"),
                           ("parallel_to_plane", "ray parallel to plane"), ("invalid_ray", "invalid ray")):
            if counts[key]:
                parts.append(f"{counts[key]} {label}")
        if first_outside is not None:
            x, y = first_outside
            parts.append(f"{counts['outside']} outside view (e.g. {x:.1f}, {y:.1f} m)")
        return "  |  ".join(parts)

    def _inside_pcd(self, x_m, y_m):
        if self.pcd_bounds is None:
            return False
        x_min, x_max, y_min, y_max = self.pcd_bounds
        return x_min <= x_m <= x_max and y_min <= y_m <= y_max

    def _draw_point_label(self, painter, point, text):
        font = QtGui.QFont(painter.font())
        font.setPointSize(8)
        painter.setFont(font)
        metrics = painter.fontMetrics()
        width = metrics.horizontalAdvance(text) + 8
        height = metrics.height() + 2
        box = QtCore.QRectF(point.x() + 9, point.y() - height / 2.0, width, height)
        if box.right() > self.width() - 4:
            box.moveLeft(point.x() - width - 9)
        painter.fillRect(box, QtGui.QColor(0, 0, 0, 185))
        painter.setPen(QtGui.QColor("#ffffff"))
        painter.drawText(box, QtCore.Qt.AlignCenter, text)

    def _draw_pcd_targets(self, painter):
        lidar_points = []
        for track in self.lidar_tracks:
            position = getattr(track, "position", None)
            if position is None:
                continue
            try:
                x_m, y_m = float(position.x), float(position.y)
            except (TypeError, ValueError):
                continue
            if self._inside_pcd(x_m, y_m):
                lidar_points.append((self._to_widget_pcd(x_m, y_m),
                                     "L%s" % getattr(track, "id", "?")))
        camera_points = []
        for target in self.camera_targets:
            reason, position = self._pcd_camera_position(target)
            if reason == "visible":
                camera_points.append((self._to_widget_pcd(*position),
                                      "C%s" % target.get("track_id", "?")))
        # Labels go below markers so neither a LiDAR label nor an adjacent
        # camera label can cover the green points. At equal XY the red rim remains.
        for point, label in lidar_points + camera_points:
            self._draw_point_label(painter, point, label)
        for points, color, radius in ((lidar_points, "#ff4d4d", 9),
                                      (camera_points, "#39e36f", 5)):
            painter.setPen(QtGui.QPen(QtGui.QColor("#ffffff"), 1.2))
            painter.setBrush(QtGui.QBrush(QtGui.QColor(color)))
            for point, _ in points:
                painter.drawEllipse(point, radius, radius)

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
        cloud = self.source in CLOUD_MODES
        inside = self._inside_pcd if cloud else self._inside
        project = self._to_widget_pcd if cloud else self._to_widget
        font = QtGui.QFont(painter.font())
        font.setPointSize(9)
        font.setBold(True)
        painter.setFont(font)
        for target in self.fusion_targets:
            if not bool(getattr(target, "valid", False)):
                continue
            x_m, y_m = float(target.x_m), float(target.y_m)
            if not inside(x_m, y_m):
                continue
            point = project(x_m, y_m)
            source = int(getattr(target, "source", 0))
            color = SOURCE_COLORS.get(source, QtGui.QColor("#ffffff"))
            painter.setPen(QtGui.QPen(QtGui.QColor("#ffffff"), 1.5))
            if cloud:
                painter.setPen(QtGui.QPen(QtGui.QColor("#ffd65b"), 2))
                painter.setBrush(QtCore.Qt.NoBrush)
                painter.drawEllipse(point, 13, 13)
            else:
                painter.setBrush(QtGui.QBrush(color))
                painter.drawEllipse(point, 8, 8)
            # 速度箭头：0.5 秒后的预测位置
            vx = float(getattr(target, "velocity_x_mps", 0.0))
            vy = float(getattr(target, "velocity_y_mps", 0.0))
            if math.hypot(vx, vy) > 0.15:
                end_x = x_m + vx * 0.5
                end_y = y_m + vy * 0.5
                if inside(end_x, end_y):
                    end = project(end_x, end_y)
                    painter.setPen(QtGui.QPen(color, 2))
                    painter.drawLine(point, end)
            label = (f"{fusion_label(int(target.target_id))}"
                     f" {SOURCE_NAMES.get(source, source)}")
            metrics = painter.fontMetrics()
            width = metrics.horizontalAdvance(label) + 10
            height = metrics.height() + 4
            label_x = point.x() + 10
            label_y = point.y() - (height + 12 if cloud else height / 2.0)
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
    def __init__(self, ros_ready=True):
        super().__init__()
        self.ros_ready = bool(ros_ready)
        self.lidar_only = os.environ.get("ET3_DASHBOARD_CAMERA") == "false"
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
        self._lidar_tracks = []
        self._cloud = None
        self._cloud_stamp = 0.0
        self._cloud_rendered = 0.0
        self._last_preview = 0.0
        self._track_received = self._fusion_received = 0.0
        self._last_sequence = -1
        self._last_pixmap = None
        self._last_state = {}

        self.camera_view = CameraView()
        self.minimap = MinimapView(MINIMAP_SOURCE)
        if MINIMAP_SOURCE == "pcd_map":
            try:
                pcd_pixmap, pcd_bounds = render_pcd_map(PCD_PATH)
                self.minimap.set_pcd_map(pcd_pixmap, pcd_bounds, PCD_PATH.name)
            except Exception as error:
                print("PCD map load failed: %s" % error, flush=True)

        camera_panel = QtWidgets.QWidget()
        camera_layout = QtWidgets.QVBoxLayout(camera_panel)
        camera_layout.setContentsMargins(8, 8, 4, 8)
        self.camera_title = QtWidgets.QLabel("Camera view  ·  YOLO + ByteTrack + PnP")
        self.camera_title.setObjectName("panelTitle")
        camera_layout.addWidget(self.camera_title)
        camera_layout.addWidget(self.camera_view, 1)

        map_panel = QtWidgets.QWidget()
        map_layout = QtWidgets.QVBoxLayout(map_panel)
        map_layout.setContentsMargins(4, 8, 8, 8)
        if MINIMAP_SOURCE == "live_cloud":
            map_title = QtWidgets.QLabel("ET3 live scan  ·  " + CLOUD_TOPIC)
        elif MINIMAP_SOURCE == "pcd_map":
            map_title = QtWidgets.QLabel(
                "PCD map  ·  " + (PCD_PATH.name if PCD_PATH else "?"))
        elif MINIMAP_SOURCE == "camera_frame":
            map_title = QtWidgets.QLabel("Camera frame  ·  latest frame-*.jpg")
        else:
            map_title = QtWidgets.QLabel("Fusion minimap  ·  field.jpg")
        map_title.setObjectName("panelTitle")
        map_layout.addWidget(map_title)
        map_layout.addWidget(self.minimap, 1)
        controls = QtWidgets.QHBoxLayout()
        self.flip_x = QtWidgets.QCheckBox("Flip X")
        self.flip_y = QtWidgets.QCheckBox("Flip Y")
        self.flip_y.setChecked(True)
        if MINIMAP_SOURCE in ("camera_frame", *CLOUD_MODES):
            self.flip_x.setEnabled(False)
            self.flip_y.setEnabled(False)
        reset_view = QtWidgets.QPushButton("Reset view")
        controls.addWidget(self.flip_x)
        controls.addWidget(self.flip_y)
        controls.addWidget(reset_view)
        controls.addStretch(1)
        map_layout.addLayout(controls)
        if MINIMAP_SOURCE in CLOUD_MODES:
            hint_text = "● red LiDAR track    ● green camera detection    ○ yellow fused target"
        elif MINIMAP_SOURCE == "camera_frame":
            hint_text = "camera frame · detection boxes are in the left panel"
        else:
            hint_text = "○ camera detection    ● fused target"
        hint = QtWidgets.QLabel(hint_text)
        hint.setObjectName("hint")
        map_layout.addWidget(hint)
        self.map_status = QtWidgets.QLabel()
        self.map_status.setObjectName("hint")
        self.map_status.setWordWrap(True)
        if MINIMAP_SOURCE in CLOUD_MODES:
            map_layout.addWidget(self.map_status)

        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        splitter.addWidget(camera_panel)
        if self.lidar_only:
            camera_panel.hide()
        splitter.addWidget(map_panel)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)
        splitter.setSizes([900, 600])
        self.setCentralWidget(splitter)

        self.status = QtWidgets.QLabel("Waiting for camera snapshot...")
        self.statusBar().addWidget(self.status, 1)

        self.flip_x.toggled.connect(self._apply_flip)
        self.flip_y.toggled.connect(self._apply_flip)
        reset_view.clicked.connect(self._reset_view)
        self._apply_flip()

        self.subscriber = None
        if self.ros_ready and FusionTargetArray is not None:
            self.subscriber = rospy.Subscriber(
                "/radar/fusion/targets", FusionTargetArray, self._on_fusion, queue_size=1)
        self.lidar_subscriber = None
        if self.ros_ready and TargetStateArray is not None:
            self.lidar_subscriber = rospy.Subscriber(
                LIDAR_TRACK_TOPIC, TargetStateArray, self._on_lidar_tracks, queue_size=1)
        self.cloud_subscriber = None
        if self.ros_ready and MINIMAP_SOURCE == "live_cloud":
            self.cloud_subscriber = rospy.Subscriber(
                CLOUD_TOPIC, PointCloud2, self._on_cloud, queue_size=1, buff_size=4*1024*1024)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._poll)
        self.timer.start(100)

    def _apply_flip(self):
        self.minimap.set_flip(self.flip_x.isChecked(), self.flip_y.isChecked())

    def _reset_view(self):
        if MINIMAP_SOURCE == "live_cloud":
            self.minimap.pcd_bounds = None
            self._cloud_rendered = 0.0
        self.flip_x.setChecked(False)
        self.flip_y.setChecked(True)

    def _on_fusion(self, message):
        with self._lock:
            self._fusion_targets = list(message.targets)
            self._fusion_received = time.monotonic()

    def _on_lidar_tracks(self, message):
        with self._lock:
            self._lidar_tracks = list(message.targets)
            self._track_received = time.monotonic()

    def _on_cloud(self, message):
        stamp = message.header.stamp.to_sec()
        if message.header.frame_id != MAP_FRAME or stamp <= 0 or abs(time.time() - stamp) > CLOUD_TIMEOUT:
            return
        with self._lock:
            if stamp > self._cloud_stamp:
                self._cloud, self._cloud_stamp = message, stamp

    def _refresh_cloud(self, now):
        with self._lock:
            message, stamp = self._cloud, self._cloud_stamp
        if message is None or abs(now - stamp) > CLOUD_TIMEOUT:
            self.minimap.set_pcd_map(None, None)
            self.map_status.setText("ET3 stream lost" if message else "Waiting for localization")
            return
        if self._cloud_rendered != stamp:
            self._cloud_rendered = stamp
            try:
                points = cloud_xyz(message)
                pixmap, bounds = render_cloud(points, bounds=self.minimap.pcd_bounds)
            except ValueError as error:
                self.minimap.set_pcd_map(None, None)
                self.map_status.setText(str(error))
                return
            self.minimap.set_pcd_map(pixmap, bounds, f"{len(points):,} points")
            # 宿主控制台没有 ROS 1。原子替换小型抽样预览，避免它读到半帧。
            if now - self._last_preview >= 0.4:
                self._last_preview = now
                try:
                    tmp = PREVIEW.with_suffix(".tmp")
                    with tmp.open("wb") as stream:
                        np.save(stream, points[::max(1, math.ceil(len(points) / 10000))])
                    tmp.replace(PREVIEW)
                except OSError as error:
                    rospy.logwarn_throttle(10, "Console preview unavailable: %s" % error)
        if self.minimap.pcd_bounds:
            self.map_status.setText(f"{self.minimap.pcd_label}  ·  age {max(0, now-stamp):.2f}s"
                                    "  ·  " + self.minimap.camera_map_summary())

    def _poll(self):
        state = None if self.lidar_only else read_state()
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
                self.minimap.set_camera_frame(self._last_pixmap, sequence)
        with self._lock:
            tick = time.monotonic()
            fusion_targets = list(self._fusion_targets) if tick - self._fusion_received < 1.0 else []
            lidar_tracks = list(self._lidar_tracks) if tick - self._track_received < 1.0 else []
        if not state or now - float(state.get("observation_timestamp_ms", state.get("timestamp_ms", 0))
                                  or 0) / 1000.0 > 1.0:
            self.minimap.set_camera_targets([])
        self.minimap.set_fusion_targets(fusion_targets)
        self.minimap.set_lidar_tracks(lidar_tracks)
        self.minimap.update()
        if MINIMAP_SOURCE == "live_cloud":
            self._refresh_cloud(now)
        elif MINIMAP_SOURCE == "pcd_map":
            self.map_status.setText(self.minimap.camera_map_summary())

        if self.lidar_only:
            self.status.setText(f"ET3  ·  {len(lidar_tracks)} LiDAR tracks  ·  camera disabled")
            return
        if state is None:
            self.camera_title.setText("Camera view  ·  waiting for detector state")
            self.status.setText(
                "Waiting for camera snapshot...  (./scripts/camera-pipeline.sh start)")
            self.status.setStyleSheet("color: #ff8f8f;")
            return
        timestamp_ms = float(state.get("timestamp_ms", 0) or 0)
        age = max(0.0, now - timestamp_ms / 1000.0) if timestamp_ms > 0 else 999.0
        camera_targets = state.get("targets", []) or []
        image_scale = state.get("car_image_scale")
        scale_label = (f"{float(image_scale):.2f}x" if image_scale is not None else "unknown")
        self.camera_title.setText(
            f"Camera view  ·  YOLO + ByteTrack + PnP  ·  infer {scale_label} (preview is original frame)")
        valid_fusion = [target for target in fusion_targets if bool(getattr(target, "valid", False))]
        stale = age > 1.0
        color = "#ff8f8f" if stale else "#9fe6a0"
        self.status.setStyleSheet(f"color: {color};")
        self.status.setText(
            f"SEQ {self._last_sequence}   frame age {age:.2f}s   "
            f"calibrated={state.get('calibrated', False)}   "
            f"camera targets {len(camera_targets)}   "
            f"lidar tracks {len(lidar_tracks)}   "
            f"fusion valid {len(valid_fusion)}   "
            f"source file: .logs/camera/state.json")

    def closeEvent(self, event):
        self.timer.stop()
        if self.ros_ready:
            try:
                rospy.signal_shutdown("dashboard closed")
            except Exception:
                pass
        super().closeEvent(event)


def main():
    ros_ready = master_reachable() and FusionTargetArray is not None
    if ros_ready:
        rospy.init_node("camera_dashboard", anonymous=True, disable_signals=True)
    else:
        print("ROS master / fusion messages unavailable; starting dashboard offline.",
              flush=True)
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_UseHighDpiPixmaps, True)
    app = QtWidgets.QApplication(sys.argv)
    window = DashboardWindow(ros_ready)
    if ros_ready:
        spin_thread = threading.Thread(target=rospy.spin, daemon=True)
        spin_thread.start()
    window.show()
    QtCore.QTimer.singleShot(0, lambda: print("[dashboard] Qt window ready", flush=True))
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
