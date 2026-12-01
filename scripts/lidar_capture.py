#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ET3 LiDAR mapping GUI (ROS1 Noetic + PyQt5, runs inside the et3 container).

This is the frontend for scripts/lidar_capture_mapper.cpp. The mapper node
subscribes to the project's raw cloud (/ws_points_raw, ws_scan), aligns scans
with incremental GICP, accumulates a map in the `map` frame, and filters out
moving people by requiring voxels to be observed over time. The GUI shows the
map, the trajectory and the live scan, and triggers the mapper's PCD save.

The window uses English only: the container image has no CJK fonts.

Host entry point: ./scripts/lidar-capture.sh
"""
import argparse
import math
import os
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np

CONTAINER_ROOT = Path('/work/et3_ws')
DEFAULT_TOPIC = '/ws_points_raw'
DEFAULT_MAP_TOPIC = '/lidar_capture/cloud'
DEFAULT_POSE_TOPIC = '/lidar_capture/pose'
DEFAULT_STATUS_TOPIC = '/lidar_capture/status'
DEFAULT_ENABLE_TOPIC = '/lidar_capture/enable'
DEFAULT_RESET_TOPIC = '/lidar_capture/reset'
DEFAULT_SAVE_SERVICE = '/lidar_capture/save'

HEIGHT_STOPS = [
    (0.0, (45, 90, 255)),
    (0.35, (35, 200, 145)),
    (0.70, (255, 205, 70)),
    (1.0, (255, 75, 65)),
]
CURRENT_FRAME_COLOR = np.array((90, 235, 255), dtype=np.uint8)
TRAJECTORY_COLOR = (255, 170, 60)
POSE_COLOR = (255, 230, 120)


def build_height_lut():
    positions = np.linspace(0.0, 1.0, 256)
    lut = np.zeros((256, 3), dtype=np.uint8)
    for index in range(len(HEIGHT_STOPS) - 1):
        start, start_color = HEIGHT_STOPS[index]
        end, end_color = HEIGHT_STOPS[index + 1]
        mask = (positions >= start) & (positions <= end)
        ratio = (positions[mask] - start) / (end - start)
        for channel in range(3):
            values = start_color[channel] + ratio * (end_color[channel] - start_color[channel])
            lut[mask, channel] = np.clip(values, 0, 255).astype(np.uint8)
    return lut


HEIGHT_LUT = build_height_lut()

POINT_FIELD_DTYPES = {
    1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8',
}


def subsample(points, limit):
    """Stride sample for rendering; returns a view, not a copy."""
    if points is None or len(points) <= limit:
        return points
    step = int(math.ceil(len(points) / float(max(1, limit))))
    return points[::step]


def decode_pointcloud(message, min_range=0.0, max_range=0.0):
    """Decode sensor_msgs/PointCloud2 into an (N,4) xyz+intensity array."""
    field_map = {field.name: field for field in message.fields}
    for name in ('x', 'y', 'z'):
        if name not in field_map:
            raise ValueError('point cloud has no %s field' % name)
    if message.point_step <= 0:
        return np.zeros((0, 4), dtype=np.float32)
    count = min(int(message.width) * int(message.height),
                len(message.data) // int(message.point_step))
    if count <= 0:
        return np.zeros((0, 4), dtype=np.float32)

    endian = '>' if message.is_bigendian else '<'
    names, formats, offsets = [], [], []
    for name in ('x', 'y', 'z', 'intensity'):
        field = field_map.get(name)
        code = POINT_FIELD_DTYPES.get(field.datatype) if field is not None else None
        if code is None:
            continue
        names.append(name)
        formats.append(np.dtype(endian + code))
        offsets.append(int(field.offset))
    dtype = np.dtype({'names': names, 'formats': formats,
                      'offsets': offsets, 'itemsize': int(message.point_step)})
    raw = np.frombuffer(message.data, dtype=dtype, count=count)
    points = np.empty((count, 4), dtype=np.float32)
    points[:, 0] = np.asarray(raw['x'], dtype=np.float32)
    points[:, 1] = np.asarray(raw['y'], dtype=np.float32)
    points[:, 2] = np.asarray(raw['z'], dtype=np.float32)
    if 'intensity' in raw.dtype.names:
        points[:, 3] = np.asarray(raw['intensity'], dtype=np.float32)
    else:
        points[:, 3] = 0.0

    finite = np.isfinite(points[:, :3]).all(axis=1)
    squared_range = points[:, 0] ** 2 + points[:, 1] ** 2 + points[:, 2] ** 2
    with np.errstate(invalid='ignore'):
        valid = finite
        if min_range > 0:
            valid = valid & (squared_range >= min_range * min_range)
        if max_range > 0:
            valid = valid & (squared_range <= max_range * max_range)
    return points[valid]


def write_pcd(path, points):
    """Write a PCD 0.7 binary (x y z intensity), used only as a fallback."""
    data = np.ascontiguousarray(points, dtype='<f4')
    count = len(data)
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        'FIELDS x y z intensity\n'
        'SIZE 4 4 4 4\n'
        'TYPE F F F F\n'
        'COUNT 1 1 1 1\n'
        'WIDTH %d\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        'POINTS %d\n'
        'DATA binary\n'
    ) % (count, count)
    with open(path, 'wb') as handle:
        handle.write(header.encode('ascii'))
        handle.write(data.tobytes())


def quaternion_matrix(x, y, z, w):
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        return np.eye(3)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def pose_matrix(message):
    pose = message.pose
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = quaternion_matrix(pose.orientation.x, pose.orientation.y,
                                       pose.orientation.z, pose.orientation.w)
    matrix[:3, 3] = (pose.position.x, pose.position.y, pose.position.z)
    return matrix


def transform_points(points, matrix):
    if points is None or len(points) == 0:
        return points
    return points[:, :3].dot(matrix[:3, :3].T) + matrix[:3, 3]


def display_path(path, host_root):
    path = Path(path)
    if not host_root:
        return path
    try:
        relative = path.relative_to(CONTAINER_ROOT)
    except ValueError:
        return path
    return Path(host_root) / relative


def resolve_dir(value, project_root, host_root):
    path = Path(value).expanduser()
    if host_root:
        try:
            relative = path.relative_to(Path(host_root))
        except ValueError:
            relative = None
        if relative is not None:
            path = CONTAINER_ROOT / relative
    if not path.is_absolute():
        path = project_root / path
    return path.resolve()


def ros_master_uri():
    return os.environ.get('ROS_MASTER_URI', 'http://localhost:11311')


def master_reachable(timeout=2.0):
    import xmlrpc.client

    class TimeoutTransport(xmlrpc.client.Transport):
        def make_connection(self, host):
            connection = super(TimeoutTransport, self).make_connection(host)
            connection.timeout = timeout
            return connection

    try:
        proxy = xmlrpc.client.ServerProxy(ros_master_uri(), transport=TimeoutTransport())
        code, _, _ = proxy.getSystemState('/et3_lidar_capture')
        return code == 1
    except Exception:
        return False


class MapperState(object):
    """Thread-safe snapshot of what the mapper node publishes."""

    def __init__(self):
        self.lock = threading.RLock()
        self.map_points = np.zeros((0, 4), dtype=np.float32)
        self.map_frame = 'map'
        self.map_time = 0.0
        self.map_count = 0
        self.raw_points = np.zeros((0, 4), dtype=np.float32)
        self.raw_frame = ''
        self.raw_time = 0.0
        self.raw_times = deque(maxlen=240)
        self.pose = np.eye(4, dtype=np.float64)
        self.has_pose = False
        self.trajectory = []
        self.status_text = ''
        self.status_time = 0.0
        self.enabled = False
        self.tracking = 'waiting'
        self.frames = 0
        self.map_voxels = 0
        self.stable = 0
        self.fitness = -1.0
        self.min_hits = 0
        self.min_span = 0.0
        self.carved = 0

    def on_map(self, message):
        try:
            points = decode_pointcloud(message)
        except Exception:
            return
        with self.lock:
            self.map_points = points
            self.map_frame = message.header.frame_id or 'map'
            self.map_time = time.monotonic()
            self.map_count = len(points)

    def on_raw(self, message):
        try:
            points = decode_pointcloud(message)
        except Exception:
            return
        with self.lock:
            self.raw_points = points
            self.raw_frame = message.header.frame_id
            self.raw_time = time.monotonic()
            self.raw_times.append(self.raw_time)

    def on_pose(self, message):
        matrix = pose_matrix(message)
        with self.lock:
            self.pose = matrix
            self.has_pose = True
            x, y = float(matrix[0, 3]), float(matrix[1, 3])
            if (not self.trajectory or
                    math.hypot(x - self.trajectory[-1][0],
                               y - self.trajectory[-1][1]) > 0.03):
                self.trajectory.append((x, y))
                if len(self.trajectory) > 6000:
                    self.trajectory = self.trajectory[::2]

    def on_status(self, message):
        fields = {}
        for token in message.data.split():
            if '=' in token:
                key, value = token.split('=', 1)
                fields[key] = value
        with self.lock:
            self.status_text = message.data
            self.status_time = time.monotonic()
            self.enabled = fields.get('enabled', '0') == '1'
            self.tracking = fields.get('tracking', 'unknown')
            self.min_hits = int(float(fields.get('min_hits', 0) or 0))
            self.min_span = float(fields.get('min_span', 0.0) or 0.0)
            self.frames = int(float(fields.get('frames', 0) or 0))
            self.map_voxels = int(float(fields.get('map', 0) or 0))
            self.stable = int(float(fields.get('stable', 0) or 0))
            self.carved = int(float(fields.get('carved', 0) or 0))
            try:
                self.fitness = float(fields.get('fitness', -1.0))
            except ValueError:
                self.fitness = -1.0

    def clear_local(self):
        with self.lock:
            self.map_points = np.zeros((0, 4), dtype=np.float32)
            self.map_count = 0
            self.trajectory = []

    def rate_hz(self):
        now = time.monotonic()
        with self.lock:
            recent = [value for value in self.raw_times if now - value <= 2.0]
        if len(recent) < 2:
            return 0.0
        span = recent[-1] - recent[0]
        return (len(recent) - 1) / span if span > 0 else 0.0

    def snapshot(self):
        with self.lock:
            return {
                'map_points': self.map_points,
                'map_frame': self.map_frame,
                'map_time': self.map_time,
                'map_count': self.map_count,
                'raw_points': self.raw_points,
                'raw_time': self.raw_time,
                'pose': self.pose.copy(),
                'has_pose': self.has_pose,
                'trajectory': list(self.trajectory),
                'status_time': self.status_time,
                'status_text': self.status_text,
                'enabled': self.enabled,
                'tracking': self.tracking,
                'frames': self.frames,
                'map_voxels': self.map_voxels,
                'stable': self.stable,
                'fitness': self.fitness,
                'min_hits': self.min_hits,
                'min_span': self.min_span,
                'carved': self.carved,
            }


from PyQt5 import QtCore, QtGui, QtWidgets  # noqa: E402


class MapView(QtWidgets.QWidget):
    """Top-down map with optional 3D tilt, trajectory and live scan overlay."""

    def __init__(self, state, max_render):
        super(MapView, self).__init__()
        self.state = state
        self.max_render = int(max_render)
        self.show_current = True
        self.show_trajectory = True
        self.yaw = 0.0
        self.tilt = 0.0
        self.zoom = 1.0
        self.pan = QtCore.QPointF(0.0, 0.0)
        self._drag_mode = None
        self._drag_pos = None
        self._buffer = None
        self.setMinimumSize(720, 560)
        self.setCursor(QtCore.Qt.OpenHandCursor)
        self.setToolTip('Left drag: rotate   Right drag: pan   Wheel: zoom   Double-click: reset')

    def _project(self, xyz):
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        x1 = cos_yaw * xyz[:, 0] - sin_yaw * xyz[:, 1]
        y1 = sin_yaw * xyz[:, 0] + cos_yaw * xyz[:, 1]
        cos_tilt, sin_tilt = math.cos(self.tilt), math.sin(self.tilt)
        v = cos_tilt * y1 + sin_tilt * xyz[:, 2]
        return x1, v

    def _fit(self, xyz, width, height):
        u, v = self._project(xyz)
        if len(u):
            umin, umax = float(np.min(u)), float(np.max(u))
            vmin, vmax = float(np.min(v)), float(np.max(v))
        else:
            umin, umax, vmin, vmax = -10.0, 10.0, -10.0, 10.0
        du = max(umax - umin, 0.5)
        dv = max(vmax - vmin, 0.5)
        scale = min(width * 0.86 / du, height * 0.86 / dv) * self.zoom
        return {
            'cu': (umin + umax) * 0.5,
            'cv': (vmin + vmax) * 0.5,
            'scale': scale,
            'width': width,
            'height': height,
            'pan_x': self.pan.x(),
            'pan_y': self.pan.y(),
        }

    def _pixels(self, xyz, transform):
        u, v = self._project(xyz)
        px = (u - transform['cu']) * transform['scale'] + transform['width'] * 0.5 + transform['pan_x']
        py = -(v - transform['cv']) * transform['scale'] + transform['height'] * 0.5 + transform['pan_y']
        return px, py

    def _scatter(self, buffer, xyz, colors, transform):
        px, py = self._pixels(xyz, transform)
        valid = np.isfinite(px) & np.isfinite(py)
        if not np.any(valid):
            return
        xi = np.rint(px[valid]).astype(np.int64)
        yi = np.rint(py[valid]).astype(np.int64)
        height, width = buffer.shape[0], buffer.shape[1]
        inside = (xi >= 0) & (xi < width) & (yi >= 0) & (yi < height)
        if not np.any(inside):
            return
        xi = xi[inside]
        yi = yi[inside]
        if np.ndim(colors) == 2:
            buffer[yi, xi] = colors[valid][inside]
        else:
            buffer[yi, xi] = colors

    def _height_color_indices(self, z_values):
        if len(z_values) == 0:
            return np.zeros(0, dtype=np.uint8)
        low, high = np.percentile(z_values, [1.0, 99.0])
        if high - low < 0.05:
            low, high = float(np.min(z_values)), float(np.max(z_values))
        if high - low < 1e-6:
            return np.full(len(z_values), 128, dtype=np.uint8)
        ratio = np.clip((z_values - low) / (high - low), 0.0, 1.0)
        return (ratio * 255.0).astype(np.uint8)

    def _point(self, x, y, z, transform):
        px, py = self._pixels(np.array([[x, y, z]], dtype=np.float32), transform)
        return QtCore.QPointF(float(px[0]), float(py[0]))

    def _draw_grid(self, painter, transform, bounds, step):
        x_min, y_min, x_max, y_max = bounds
        if x_max - x_min > 400 or y_max - y_min > 400:
            return
        grid_pen = QtGui.QPen(QtGui.QColor(255, 255, 255, 34), 1)
        x_pen = QtGui.QPen(QtGui.QColor(255, 90, 90, 120), 2)
        y_pen = QtGui.QPen(QtGui.QColor(90, 235, 140, 120), 2)
        painter.setBrush(QtCore.Qt.NoBrush)
        painter.setPen(grid_pen)
        x = math.floor(x_min / step) * step
        count = 0
        while x <= x_max + step and count < 160:
            if abs(x) > step * 0.25:
                painter.drawLine(self._point(x, y_min, 0.0, transform),
                                 self._point(x, y_max, 0.0, transform))
            x += step
            count += 1
        y = math.floor(y_min / step) * step
        count = 0
        while y <= y_max + step and count < 160:
            if abs(y) > step * 0.25:
                painter.drawLine(self._point(x_min, y, 0.0, transform),
                                 self._point(x_max, y, 0.0, transform))
            y += step
            count += 1
        if x_min <= 0.0 <= x_max:
            painter.setPen(y_pen)
            painter.drawLine(self._point(0.0, y_min, 0.0, transform),
                             self._point(0.0, y_max, 0.0, transform))
        if y_min <= 0.0 <= y_max:
            painter.setPen(x_pen)
            painter.drawLine(self._point(x_min, 0.0, 0.0, transform),
                             self._point(x_max, 0.0, 0.0, transform))

    def _draw_legend(self, painter, z_values):
        if len(z_values) == 0:
            return
        low, high = np.percentile(z_values, [1.0, 99.0])
        if high - low < 0.05:
            low, high = float(np.min(z_values)), float(np.max(z_values))
        if high - low < 1e-6:
            high = low + 1.0
        width, height = self.width(), self.height()
        bar_width, bar_height = 14, 150
        left = width - 74
        top = height - bar_height - 36
        for row in range(bar_height):
            index = int(255 * (1.0 - row / float(bar_height - 1)))
            painter.fillRect(QtCore.QRect(left, top + row, bar_width, 1),
                             QtGui.QColor(*[int(value) for value in HEIGHT_LUT[index]]))
        painter.setPen(QtGui.QPen(QtGui.QColor(200, 208, 220), 1))
        painter.drawRect(QtCore.QRect(left, top, bar_width, bar_height))
        font = QtGui.QFont(painter.font())
        font.setPointSize(8)
        painter.setFont(font)
        painter.setPen(QtGui.QColor(220, 228, 240))
        painter.drawText(QtCore.QRect(left - 20, top - 18, 110, 16),
                         QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter, '%.1f m' % high)
        painter.drawText(QtCore.QRect(left - 20, top + bar_height + 2, 110, 16),
                         QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter, '%.1f m' % low)
        painter.drawText(QtCore.QRect(left - 20, top - 36, 110, 16),
                         QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter, 'Height')

    def paintEvent(self, _event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), QtGui.QColor('#0e1218'))
        width, height = max(1, self.width()), max(1, self.height())

        snapshot = self.state.snapshot()
        map_points = snapshot['map_points']
        raw_points = snapshot['raw_points']
        pose = snapshot['pose']
        has_pose = snapshot['has_pose']
        trajectory = snapshot['trajectory']

        raw_map = None
        if self.show_current and has_pose and raw_points is not None and len(raw_points):
            raw_map = transform_points(raw_points, pose)

        has_map = map_points is not None and len(map_points) > 0
        has_raw_map = raw_map is not None and len(raw_map) > 0
        if not has_map and not has_raw_map:
            painter.setPen(QtGui.QColor('#8a93a5'))
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter,
                             'Waiting for the mapper...\n'
                             'Start mapping from the control panel.')
            painter.end()
            return

        if has_map:
            drawn = subsample(map_points, self.max_render)
            xyz = drawn[:, :3]
            colors = HEIGHT_LUT[self._height_color_indices(drawn[:, 2])]
            bounds_xyz = map_points[:, :3]
        else:
            drawn = subsample(raw_map, self.max_render)
            xyz = drawn[:, :3]
            colors = HEIGHT_LUT[self._height_color_indices(drawn[:, 2])]
            bounds_xyz = raw_map[:, :3]

        transform = self._fit(xyz, width, height)
        buffer = np.zeros((height, width, 3), dtype=np.uint8)
        self._scatter(buffer, xyz, colors, transform)
        if has_map and self.show_current and has_raw_map:
            current = subsample(raw_map, min(120000, self.max_render))
            self._scatter(buffer, current[:, :3], CURRENT_FRAME_COLOR, transform)

        self._buffer = buffer
        image = QtGui.QImage(buffer.data, width, height, buffer.strides[0],
                             QtGui.QImage.Format_RGB888)
        painter.drawImage(0, 0, image)

        x_min = float(bounds_xyz[:, 0].min())
        x_max = float(bounds_xyz[:, 0].max())
        y_min = float(bounds_xyz[:, 1].min())
        y_max = float(bounds_xyz[:, 1].max())
        extent = max(x_max - x_min, y_max - y_min)
        step = 1.0 if extent <= 20.0 else (2.0 if extent <= 40.0 else 5.0)
        self._draw_grid(painter, transform, (x_min, y_min, x_max, y_max), step)

        if self.show_trajectory and len(trajectory) > 1:
            painter.setPen(QtGui.QPen(QtGui.QColor(*TRAJECTORY_COLOR), 2))
            last = None
            for x, y in trajectory:
                point = self._point(x, y, 0.0, transform)
                if last is not None:
                    painter.drawLine(last, point)
                last = point

        if has_pose:
            position = self._point(pose[0, 3], pose[1, 3], pose[2, 3], transform)
            heading = pose[:3, :3].dot(np.array([1.0, 0.0, 0.0]))
            end = self._point(pose[0, 3] + heading[0] * 0.8,
                              pose[1, 3] + heading[1] * 0.8,
                              pose[2, 3] + heading[2] * 0.8, transform)
            painter.setPen(QtGui.QPen(QtGui.QColor(*POSE_COLOR), 2))
            painter.setBrush(QtGui.QBrush(QtGui.QColor(*POSE_COLOR)))
            painter.drawEllipse(position, 4.0, 4.0)
            painter.setBrush(QtCore.Qt.NoBrush)
            painter.drawLine(position, end)

        self._draw_legend(painter, drawn[:, 2])

        font = QtGui.QFont(painter.font())
        font.setPointSize(9)
        painter.setFont(font)
        painter.setPen(QtGui.QColor(160, 170, 190))
        painter.drawText(12, 20, '%s  |  grid %.0f m  |  drag rotate / wheel zoom / double-click reset'
                         % (snapshot['map_frame'], step))
        painter.end()

    def mousePressEvent(self, event):
        if event.button() == QtCore.Qt.LeftButton:
            self._drag_mode = 'rotate'
            self._drag_pos = event.pos()
            self.setCursor(QtCore.Qt.ClosedHandCursor)
        elif event.button() in (QtCore.Qt.RightButton, QtCore.Qt.MiddleButton):
            self._drag_mode = 'pan'
            self._drag_pos = event.pos()
            self.setCursor(QtCore.Qt.ClosedHandCursor)
        event.accept()

    def mouseMoveEvent(self, event):
        if self._drag_mode is None or self._drag_pos is None:
            event.accept()
            return
        delta = event.pos() - self._drag_pos
        self._drag_pos = event.pos()
        if self._drag_mode == 'rotate':
            self.yaw -= delta.x() * 0.008
            self.tilt = max(0.0, min(1.5, self.tilt + delta.y() * 0.006))
        else:
            self.pan += QtCore.QPointF(delta.x(), delta.y())
        self.update()
        event.accept()

    def mouseReleaseEvent(self, event):
        self._drag_mode = None
        self._drag_pos = None
        self.setCursor(QtCore.Qt.OpenHandCursor)
        event.accept()

    def wheelEvent(self, event):
        self.zoom = max(0.1, min(40.0, self.zoom * (1.2 ** (-event.angleDelta().y() / 120.0))))
        self.update()
        event.accept()

    def mouseDoubleClickEvent(self, event):
        self.reset_view()
        event.accept()

    def reset_view(self):
        self.yaw = 0.0
        self.tilt = 0.0
        self.zoom = 1.0
        self.pan = QtCore.QPointF(0.0, 0.0)
        self.update()


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, state, options, enable_publisher, reset_publisher):
        super(MainWindow, self).__init__()
        self.state = state
        self.options = options
        self.enable_publisher = enable_publisher
        self.reset_publisher = reset_publisher
        self.project_root = Path(__file__).resolve().parents[1]
        self._saved_stable = 0
        self._last_save_paths = []
        self._save_in_progress = False
        self._last_status = None

        self.setWindowTitle('ET3 LiDAR Mapping')
        self.resize(1220, 780)

        central = QtWidgets.QWidget(self)
        layout = QtWidgets.QHBoxLayout(central)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(8)
        self.view = MapView(state, options.max_render)
        layout.addWidget(self.view, 1)
        layout.addWidget(self._build_panel())
        self.setCentralWidget(central)
        self.statusBar().showMessage('ROS master: %s' % ros_master_uri())

        self._stats_timer = QtCore.QTimer(self)
        self._stats_timer.timeout.connect(self._update_stats)
        self._stats_timer.start(250)
        self._view_timer = QtCore.QTimer(self)
        self._view_timer.timeout.connect(self.view.update)
        self._view_timer.start(200)
        self._update_stats()

    def _build_panel(self):
        panel = QtWidgets.QWidget()
        panel.setFixedWidth(350)
        layout = QtWidgets.QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        link_group = QtWidgets.QGroupBox('Mapper link')
        link_layout = QtWidgets.QVBoxLayout(link_group)
        self.link_label = QtWidgets.QLabel('● waiting for mapper')
        self.link_label.setStyleSheet('color:#ffb74d;font-weight:bold;')
        self.raw_rate_label = self._value_label('0.0 Hz')
        self.map_topic_label = self._value_label(self.options.map_topic)
        self.frame_label = self._value_label('map')
        for title, widget in (('State', self.link_label), ('Raw rate', self.raw_rate_label),
                              ('Map topic', self.map_topic_label), ('Frame', self.frame_label)):
            link_layout.addLayout(self._row(title, widget))
        layout.addWidget(link_group)

        map_group = QtWidgets.QGroupBox('Map')
        map_layout = QtWidgets.QVBoxLayout(map_group)
        self.frames_label = self._value_label('0')
        self.voxels_label = self._value_label('0')
        self.stable_label = self._value_label('0')
        self.fitness_label = self._value_label('--')
        self.tracking_label = self._value_label('waiting')
        self.filter_label = self._value_label('--')
        self.path_label = self._value_label('0.0 m')
        for title, widget in (('Frames', self.frames_label), ('Map voxels', self.voxels_label),
                              ('Stable points', self.stable_label), ('GICP fitness', self.fitness_label),
                              ('Tracking', self.tracking_label), ('Static filter', self.filter_label),
                              ('Trajectory', self.path_label)):
            map_layout.addLayout(self._row(title, widget))
        layout.addWidget(map_group)

        control_group = QtWidgets.QGroupBox('Control')
        control_layout = QtWidgets.QVBoxLayout(control_group)
        self.mapping_button = QtWidgets.QPushButton('Start mapping')
        self.mapping_button.setMinimumHeight(42)
        self.mapping_button.clicked.connect(self._toggle_mapping)
        control_layout.addWidget(self.mapping_button)
        row = QtWidgets.QHBoxLayout()
        self.clear_button = QtWidgets.QPushButton('Clear map')
        self.clear_button.clicked.connect(self._clear_map)
        self.reset_view_button = QtWidgets.QPushButton('Reset view')
        self.reset_view_button.clicked.connect(self.view.reset_view)
        row.addWidget(self.clear_button)
        row.addWidget(self.reset_view_button)
        control_layout.addLayout(row)
        self.current_check = QtWidgets.QCheckBox('Show live scan (cyan)')
        self.current_check.setChecked(True)
        self.current_check.toggled.connect(self._set_show_current)
        control_layout.addWidget(self.current_check)
        self.trajectory_check = QtWidgets.QCheckBox('Show trajectory')
        self.trajectory_check.setChecked(True)
        self.trajectory_check.toggled.connect(self._set_show_trajectory)
        control_layout.addWidget(self.trajectory_check)
        layout.addWidget(control_group)

        save_group = QtWidgets.QGroupBox('Save')
        save_layout = QtWidgets.QVBoxLayout(save_group)
        self.save_dir_label = QtWidgets.QLabel('Save dir: %s' %
                                               display_path(self.options.out_dir,
                                                            self.options.host_root))
        self.save_dir_label.setWordWrap(True)
        self.save_dir_label.setStyleSheet('color:#8a93a5;font-size:11px;')
        save_layout.addWidget(self.save_dir_label)
        self.save_button = QtWidgets.QPushButton('Save map PCD')
        self.save_button.setMinimumHeight(38)
        self.save_button.clicked.connect(self.save_capture)
        save_layout.addWidget(self.save_button)
        self.saved_label = QtWidgets.QLabel('Not saved yet')
        self.saved_label.setWordWrap(True)
        self.saved_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.saved_label.setStyleSheet('color:#9fb0c7;')
        save_layout.addWidget(self.saved_label)
        self.dirty_label = QtWidgets.QLabel('')
        self.dirty_label.setWordWrap(True)
        self.dirty_label.setStyleSheet('color:#ffb74d;font-size:11px;')
        save_layout.addWidget(self.dirty_label)
        hint = QtWidgets.QLabel('After saving set radar.yaml:\n'
                                '  localization.mode: gicp\n'
                                '  localization.gicp_map_pcd: <saved .pcd>')
        hint.setWordWrap(True)
        hint.setStyleSheet('color:#8a93a5;font-size:11px;')
        save_layout.addWidget(hint)
        layout.addWidget(save_group)
        layout.addStretch(1)

        tips = QtWidgets.QLabel('Press Start, then move the LiDAR slowly.\n'
                                'Static surfaces are kept after min_hits/min_span;\n'
                                'walking people are filtered out.\n'
                                'A person standing still for the whole span may remain.')
        tips.setWordWrap(True)
        tips.setStyleSheet('color:#8a93a5;font-size:11px;')
        layout.addWidget(tips)
        return panel

    @staticmethod
    def _value_label(text):
        label = QtWidgets.QLabel(text)
        label.setStyleSheet('color:#dbe4f0;')
        label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        return label

    @staticmethod
    def _row(title, widget):
        row = QtWidgets.QHBoxLayout()
        key = QtWidgets.QLabel(title)
        key.setStyleSheet('color:#8a93a5;')
        key.setFixedWidth(92)
        row.addWidget(key)
        row.addWidget(widget, 1)
        return row

    def _set_show_current(self, checked):
        self.view.show_current = bool(checked)

    def _set_show_trajectory(self, checked):
        self.view.show_trajectory = bool(checked)

    def _refresh_button_style(self, enabled):
        if enabled:
            self.mapping_button.setStyleSheet(
                'QPushButton{background:#9a6b1f;color:white;border:0;border-radius:6px;'
                'font-size:16px;font-weight:bold;}'
                'QPushButton:hover{background:#b47d24;}')
        else:
            self.mapping_button.setStyleSheet(
                'QPushButton{background:#1f7a44;color:white;border:0;border-radius:6px;'
                'font-size:16px;font-weight:bold;}'
                'QPushButton:hover{background:#249a55;}')

    def _update_stats(self):
        snapshot = self.state.snapshot()
        now = time.monotonic()
        status_age = now - snapshot['status_time'] if snapshot['status_time'] else 1e9
        mapper_alive = status_age < 2.0
        tracked = snapshot['tracking'] if mapper_alive else 'waiting'

        if not mapper_alive:
            self.link_label.setText('● waiting for mapper')
            self.link_label.setStyleSheet('color:#ffb74d;font-weight:bold;')
        elif tracked == 'paused':
            self.link_label.setText('● mapper paused')
            self.link_label.setStyleSheet('color:#9fb0c7;font-weight:bold;')
        elif tracked in ('ok', 'init'):
            self.link_label.setText('● mapping')
            self.link_label.setStyleSheet('color:#4dff88;font-weight:bold;')
        elif tracked == 'slow':
            self.link_label.setText('● tracking weak - move slower')
            self.link_label.setStyleSheet('color:#ffb74d;font-weight:bold;')
        elif tracked == 'lost':
            self.link_label.setText('● tracking lost - pause or clear')
            self.link_label.setStyleSheet('color:#ff6b6b;font-weight:bold;')
        else:
            self.link_label.setText('● %s' % tracked)
            self.link_label.setStyleSheet('color:#ffb74d;font-weight:bold;')

        self.raw_rate_label.setText('%.1f Hz' % self.state.rate_hz())
        self.frame_label.setText(snapshot['map_frame'] or 'map')
        self.frames_label.setText(str(snapshot['frames']))
        self.voxels_label.setText(str(snapshot['map_voxels']))
        self.stable_label.setText(str(snapshot['stable']))
        if snapshot['fitness'] >= 0:
            self.fitness_label.setText('%.4f' % snapshot['fitness'])
        else:
            self.fitness_label.setText('--')
        self.tracking_label.setText(tracked)
        if snapshot['min_hits']:
            self.filter_label.setText('hits >= %d, span >= %.1f s'
                                      % (snapshot['min_hits'], snapshot['min_span']))
        else:
            self.filter_label.setText('--')
        trajectory = snapshot['trajectory']
        length = 0.0
        for index in range(1, len(trajectory)):
            length += math.hypot(trajectory[index][0] - trajectory[index - 1][0],
                                 trajectory[index][1] - trajectory[index - 1][1])
        self.path_label.setText('%.1f m' % length)

        enabled = bool(snapshot['enabled']) if mapper_alive else False
        self.mapping_button.setText('Pause mapping' if enabled else 'Start mapping')
        self._refresh_button_style(enabled)
        self.mapping_button.setEnabled(mapper_alive)

        has_map = snapshot['map_count'] > 0 or snapshot['stable'] > 0
        self.save_button.setEnabled(mapper_alive and has_map and not self._save_in_progress)
        self.clear_button.setEnabled(mapper_alive and (has_map or snapshot['map_voxels'] > 0))

        if self._last_save_paths and snapshot['stable'] > self._saved_stable:
            self.dirty_label.setText('New stable points since last save (%d -> %d).'
                                     % (self._saved_stable, snapshot['stable']))
        else:
            self.dirty_label.setText('')

        if self._last_status != snapshot['status_text']:
            self._last_status = snapshot['status_text']
            self.statusBar().showMessage(snapshot['status_text'] or 'waiting for /lidar_capture/status')

    def _toggle_mapping(self):
        with self.state.lock:
            enabled = self.state.enabled
        try:
            from std_msgs.msg import Bool
            self.enable_publisher.publish(Bool(data=not enabled))
            with self.state.lock:
                self.state.enabled = not enabled
        except Exception as error:
            QtWidgets.QMessageBox.warning(self, 'Control', 'Cannot publish enable command:\n%s' % error)
        self._update_stats()

    def _clear_map(self):
        if self.state.snapshot()['map_voxels'] == 0 and self.state.snapshot()['map_count'] == 0:
            return
        answer = QtWidgets.QMessageBox.question(
            self, 'Clear map',
            'Discard the map built so far?',
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.No)
        if answer != QtWidgets.QMessageBox.Yes:
            return
        try:
            from std_msgs.msg import Empty
            self.reset_publisher.publish(Empty())
        except Exception as error:
            QtWidgets.QMessageBox.warning(self, 'Clear map', 'Cannot publish reset:\n%s' % error)
            return
        self.state.clear_local()
        self._saved_stable = 0
        self._last_save_paths = []
        self.saved_label.setText('Not saved yet')
        self.dirty_label.setText('')
        self._update_stats()

    def _write_metadata(self, pcd_path, fallback):
        snapshot = self.state.snapshot()
        low = high = None
        points = snapshot['map_points']
        if points is not None and len(points):
            low = [round(float(value), 4) for value in points[:, :3].min(axis=0)]
            high = [round(float(value), 4) for value in points[:, :3].max(axis=0)]
        metadata = {
            'tool': 'et3_lidar_capture_mapper',
            'created': datetime.now().astimezone().isoformat(timespec='seconds'),
            'mode': 'incremental_gicp_mapping',
            'frames': snapshot['frames'],
            'map_voxels': snapshot['map_voxels'],
            'stable_points': snapshot['stable'],
            'gicp_fitness': snapshot['fitness'],
            'tracking': snapshot['tracking'],
            'min_hits': snapshot['min_hits'],
            'min_span_seconds': snapshot['min_span'],
            'filter': 'voxels observed in at least min_hits frames over min_span seconds',
            'frame_id': snapshot['map_frame'] or 'map',
            'pcd_container_path': str(pcd_path),
            'pcd_host_path': str(display_path(pcd_path, self.options.host_root)),
            'fallback_display_cloud': bool(fallback),
            'bounds_m': {'min': low, 'max': high},
            'ros_master': ros_master_uri(),
            'note': ('The map is in the map frame defined by the sensor pose when '
                     'mapping started. Use it as localization.gicp_map_pcd.'),
        }
        try:
            import yaml
            yaml_path = Path(pcd_path).with_suffix('.yaml')
            yaml_path.write_text(yaml.safe_dump(metadata, allow_unicode=True,
                                                sort_keys=False),
                                 encoding='utf-8')
        except Exception:
            yaml_path = None
        try:
            png_path = Path(pcd_path).with_suffix('.png')
            self.view.grab().save(str(png_path))
        except Exception:
            png_path = None
        return yaml_path, png_path

    def _fallback_save(self):
        snapshot = self.state.snapshot()
        points = snapshot['map_points']
        if points is None or len(points) == 0:
            return None
        out_dir = resolve_dir(self.options.out_dir, self.project_root,
                              self.options.host_root)
        try:
            out_dir.mkdir(parents=True, exist_ok=True)
        except OSError as error:
            QtWidgets.QMessageBox.critical(self, 'Save failed',
                                           'Cannot create output directory:\n%s' % error)
            return None
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        path = out_dir / ('lidar_map_%s.pcd' % stamp)
        try:
            write_pcd(path, points)
        except OSError as error:
            QtWidgets.QMessageBox.critical(self, 'Save failed', str(error))
            return None
        return path

    def save_capture(self):
        if self._save_in_progress:
            return False
        self._save_in_progress = True
        self.save_button.setEnabled(False)
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        cursor_restored = False
        try:
            import rospy
            from std_srvs.srv import Trigger
            path = None
            fallback = False
            try:
                proxy = rospy.ServiceProxy(self.options.save_service, Trigger)
                proxy.wait_for_service(timeout=2.0)
                response = proxy()
                if response.success:
                    path = Path(response.message)
                else:
                    raise RuntimeError(response.message or 'mapper refused to save')
            except Exception as service_error:
                print('[lidar_capture] save service failed: %s; fallback display cloud'
                      % service_error, flush=True)
                path = self._fallback_save()
                fallback = True
            if path is None:
                QtWidgets.QApplication.restoreOverrideCursor()
                cursor_restored = True
                QtWidgets.QMessageBox.critical(
                    self, 'Save failed',
                    'The mapper save service is unavailable and no display '
                    'cloud is available yet.')
                return False

            yaml_path, png_path = self._write_metadata(path, fallback)
            snapshot = self.state.snapshot()
            self._saved_stable = snapshot['stable']
            self._last_save_paths = [path, yaml_path, png_path]
            container_pcd = str(path)
            host_pcd = str(display_path(path, self.options.host_root))
            self.saved_label.setText('Saved:\n%s\n(host: %s)' % (container_pcd, host_pcd))
            print('[lidar_capture] saved %s (%s points)'
                  % (container_pcd, 'display cloud' if fallback else 'stable map'), flush=True)
            QtWidgets.QApplication.restoreOverrideCursor()
            cursor_restored = True
            note = ''
            if fallback:
                note = ('\n\nWarning: saved the downsampled display cloud because the '
                        'mapper save service was unavailable.')
            QtWidgets.QMessageBox.information(
                self, 'Save complete',
                'PCD: %s\nHost: %s\n\n%s\n\n'
                'For GICP registration, set in radar.yaml:\n'
                '  localization.mode: gicp\n'
                '  localization.gicp_map_pcd: %s%s'
                % (container_pcd, host_pcd,
                   'Display cloud (downsampled)' if fallback else 'Stable map (moving people filtered)',
                   container_pcd, note))
            return True
        finally:
            if not cursor_restored:
                QtWidgets.QApplication.restoreOverrideCursor()
            self._save_in_progress = False
            self._update_stats()

    def closeEvent(self, event):
        try:
            from std_msgs.msg import Bool
            self.enable_publisher.publish(Bool(data=False))
        except Exception:
            pass
        self._stats_timer.stop()
        self._view_timer.stop()
        try:
            import rospy
            rospy.signal_shutdown('mapping window closed')
        except Exception:
            pass
        event.accept()


def run_check(topic, timeout):
    """Check that the raw cloud can be received and decoded."""
    import rospy
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Int32

    if not master_reachable():
        print('ROS master is not running (%s). Start the radar driver first '
              '(radar.sh up) or use ./scripts/lidar-capture.sh.' % ros_master_uri(),
              flush=True)
        return 1

    rospy.init_node('et3_lidar_capture_check', anonymous=True, disable_signals=True)
    request_publisher = rospy.Publisher('/ws_state_num', Int32, queue_size=1)
    state = {'count': 0, 'first': None, 'last': 0.0, 'frame': '', 'points': 0,
             'fields': [], 'valid': 0}
    errors = []

    def callback(message):
        try:
            points = decode_pointcloud(message, 0.1, 1000.0)
        except Exception as exc:
            errors.append(str(exc))
            return
        if state['first'] is None:
            state['first'] = time.monotonic()
            state['frame'] = message.header.frame_id
            state['points'] = int(message.width) * int(message.height)
            state['fields'] = [field.name for field in message.fields]
            state['valid'] = len(points)
        state['count'] += 1
        state['last'] = time.monotonic()

    subscriber = rospy.Subscriber(topic, PointCloud2, callback, queue_size=2)
    started = time.monotonic()
    requested = False
    try:
        while time.monotonic() - started < timeout:
            if (not requested and time.monotonic() - started > 3.0
                    and request_publisher.get_num_connections() > 0):
                request_publisher.publish(Int32(data=1))
                requested = True
                print('No cloud yet; requested streaming (/ws_state_num=1)', flush=True)
            if state['count'] >= 5 and state['first'] is not None:
                span = max(state['last'] - state['first'], 1e-6)
                print('Cloud OK: %s frame=%s %d points/frame (valid %d), %.1f Hz, fields=%s'
                      % (topic, state['frame'], state['points'], state['valid'],
                         (state['count'] - 1) / span, ','.join(state['fields'])),
                      flush=True)
                return 0
            if errors and state['count'] == 0:
                print('Cannot decode cloud: %s' % errors[-1], flush=True)
                return 1
            time.sleep(0.1)
        print('Timeout: no cloud on %s' % topic, flush=True)
        return 1
    finally:
        subscriber.unregister()
        request_publisher.unregister()


def run_mapper_check(topic, timeout):
    """Wait for the mapper status topic so the launcher can verify it started."""
    import rospy
    from std_msgs.msg import String

    if not master_reachable():
        print('ROS master is not running (%s).' % ros_master_uri(), flush=True)
        return 1
    rospy.init_node('et3_lidar_mapper_check', anonymous=True, disable_signals=True)
    try:
        message = rospy.wait_for_message(topic, String, timeout=timeout)
        print('Mapper OK: %s' % message.data, flush=True)
        return 0
    except rospy.ROSException:
        print('Timeout: no status on %s' % topic, flush=True)
        return 1


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description='ET3 LiDAR mapping GUI for the incremental GICP mapper.')
    parser.add_argument('--topic', default=DEFAULT_TOPIC,
                        help='raw lidar cloud topic (default %s)' % DEFAULT_TOPIC)
    parser.add_argument('--map-topic', default=DEFAULT_MAP_TOPIC)
    parser.add_argument('--pose-topic', default=DEFAULT_POSE_TOPIC)
    parser.add_argument('--status-topic', default=DEFAULT_STATUS_TOPIC)
    parser.add_argument('--enable-topic', default=DEFAULT_ENABLE_TOPIC)
    parser.add_argument('--reset-topic', default=DEFAULT_RESET_TOPIC)
    parser.add_argument('--save-service', default=DEFAULT_SAVE_SERVICE)
    parser.add_argument('--out-dir', default=str(CONTAINER_ROOT / '.logs/lidar_capture'),
                        help='fallback output directory and YAML/PNG directory')
    parser.add_argument('--host-root', default='',
                        help='host project root, used to display host paths')
    parser.add_argument('--max-render', type=int, default=300000)
    parser.add_argument('--check', action='store_true',
                        help='check the raw cloud and exit')
    parser.add_argument('--check-mapper', action='store_true',
                        help='wait for the mapper status and exit')
    parser.add_argument('--timeout', type=float, default=8.0)
    return parser


def main(argv=None):
    args = build_arg_parser().parse_args(argv)
    if args.max_render < 1000:
        raise SystemExit('--max-render must be at least 1000')

    if args.check:
        return run_check(args.topic, args.timeout)
    if args.check_mapper:
        return run_mapper_check(args.status_topic, args.timeout)

    import rospy
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool, Empty, String

    project_root = Path(__file__).resolve().parents[1]
    args.out_dir = resolve_dir(args.out_dir, project_root, args.host_root)

    if not master_reachable():
        print('ROS master is not running (%s). Start the radar driver first '
              '(radar.sh up) or use ./scripts/lidar-capture.sh.' % ros_master_uri(),
              file=sys.stderr, flush=True)
        return 2

    rospy.init_node('et3_lidar_mapping_gui', anonymous=True, disable_signals=True)
    state = MapperState()
    rospy.Subscriber(args.map_topic, PointCloud2, state.on_map,
                     queue_size=2, buff_size=2 ** 24)
    rospy.Subscriber(args.pose_topic, PoseStamped, state.on_pose, queue_size=20)
    rospy.Subscriber(args.status_topic, String, state.on_status, queue_size=5)
    rospy.Subscriber(args.topic, PointCloud2, state.on_raw,
                     queue_size=2, buff_size=2 ** 24)
    enable_publisher = rospy.Publisher(args.enable_topic, Bool, queue_size=2, latch=True)
    reset_publisher = rospy.Publisher(args.reset_topic, Empty, queue_size=1)

    spin_thread = threading.Thread(target=rospy.spin, name='lidar-gui-ros', daemon=True)
    spin_thread.start()

    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_UseHighDpiPixmaps, True)
    app = QtWidgets.QApplication(sys.argv)
    app.setFont(QtGui.QFont('DejaVu Sans', 10))
    window = MainWindow(state, args, enable_publisher, reset_publisher)
    window.show()
    return app.exec_()


if __name__ == '__main__':
    raise SystemExit(main())
