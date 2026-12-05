#!/usr/bin/env python3
"""Manual LiDAR-to-map registration. Frozen scans; no TF/ROS publication."""
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml
from PyQt5 import QtCore, QtGui, QtWidgets
from lidar_capture import decode_pointcloud, master_reachable, write_pcd
from camera_dashboard import read_pcd_xyz

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'src/lidar/localization/config/et3.yaml'
WORK = ROOT / '.logs/gicp_assist'
HELPER = WORK / 'gicp_assist'


def matrix_from_pose(pose):
    x, y, z, roll, pitch, yaw = pose
    a, b, c = np.radians([roll, pitch, yaw])
    rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    matrix = np.eye(4)
    matrix[:3, :3] = rz @ ry @ rx
    matrix[:3, 3] = [x, y, z]
    return matrix


def pose_from_matrix(matrix):
    r = matrix[:3, :3]
    pitch = math.asin(np.clip(-r[2, 0], -1, 1))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:
        roll = 0.
        yaw = math.atan2(-r[0, 1], r[1, 1])
    return np.r_[matrix[:3, 3], np.degrees([roll, pitch, yaw])]


def source_cloud(frames, config):
    """Mirror online localization: farthest point per angular cell, then crop.
    The PCL worker applies the same voxel filter as the online node.
    """
    cfg = config['localization']
    points = np.concatenate(frames)[:, :3]
    distance = np.linalg.norm(points, axis=1)
    valid = np.isfinite(points).all(axis=1) & (distance >= config['min_range'])
    points, distance = points[valid], distance[valid]
    step = cfg['gicp_angular_grid_deg']
    angles = np.floor(np.degrees(np.column_stack((
        np.arctan2(points[:, 1], points[:, 0]),
        np.arctan2(points[:, 2], np.hypot(points[:, 0], points[:, 1]))))) / step).astype(np.int64)
    order = np.lexsort((-distance, angles[:, 1], angles[:, 0]))
    cells = angles[order]
    unique = np.r_[True, np.any(cells[1:] != cells[:-1], axis=1)] if len(cells) else []
    points = points[order[unique]] if len(cells) else points
    return points[np.all((points >= cfg['gicp_crop_min']) & (points <= cfg['gicp_crop_max']), axis=1)]


def save_guess(config_path, pose, original_map):
    """Only edit the two initial-guess fields; preserve other YAML and back up."""
    if not np.isfinite(pose).all():
        raise ValueError('Invalid pose')
    text = config_path.read_text(encoding='utf-8')
    current_map = yaml.safe_load(text)['localization']['gicp_map_pcd']
    if current_map != original_map:
        raise ValueError('Map path changed since opening the tool; reopen first.')
    updated = text
    for key, values in [('gicp_initial_translation', pose[:3]), ('gicp_initial_rpy_deg', pose[3:])]:
        updated, count = re.subn(r'(?m)^(  ' + key + r':\s*)\[[^\]\n]*\]',
                                 lambda match: match[1] + '[' + ', '.join('%.5f' % v for v in values) + ']', updated)
        if count != 1:
            raise ValueError('Expected one setting: ' + key)
    yaml.safe_load(updated)
    backup_dir = config_path.parents[4] / '.logs/station'
    backup_dir.mkdir(parents=True, exist_ok=True)
    backup = backup_dir / ('et3.yaml.gicp_assist.' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.write_text(text, encoding='utf-8')
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=config_path.parent, delete=False) as handle:
        temp = Path(handle.name)
        handle.write(updated)
    try:
        os.chmod(temp, config_path.stat().st_mode & 0o777)
        os.replace(temp, config_path)
    finally:
        if temp.exists(): temp.unlink()
    return backup


class ScanBuffer:
    def __init__(self, frame, count):
        self.frame = frame
        self.frames = deque(maxlen=count)
        self.lock = threading.Lock()
        self.last_stamp = None
        self.last_receive = None

    def receive(self, msg):
        if msg.header.frame_id != self.frame or msg.header.stamp.is_zero():
            return
        points = decode_pointcloud(msg)
        if not len(points): return
        with self.lock:
            if self.last_stamp is not None and msg.header.stamp <= self.last_stamp: return
            self.last_stamp = msg.header.stamp
            self.last_receive = time.monotonic()
            self.frames.append(points)

    def snapshot(self):
        with self.lock:
            return list(self.frames)


class Projection(QtWidgets.QWidget):
    """Orthographic scan overlay with either translation or rotation controls."""
    moved = QtCore.pyqtSignal(int, int, float, float)
    rotated = QtCore.pyqtSignal(float)

    def __init__(self, map_points, window, *, rotate=False):
        super().__init__()
        self.map, self.window = map_points, window
        self.rotate = rotate
        self.zoom = 1.
        self.pan = np.zeros(2)
        self.drag = None
        self.scale = 1.
        self.set_axes((0, 1))
        self.setMinimumSize(250, 250)
        self.setToolTip(
            ('Left-drag horizontally: rotate scan (Shift: fine)'
             if rotate else 'Left-drag: translate scan')
            + ' | Right-drag: pan view | Wheel: zoom | Double-click: reset view')

    def set_axes(self, axes):
        self.axes = axes
        m = self.map[:, axes]
        lo, hi = np.min(m, axis=0), np.max(m, axis=0)
        self.center = (lo + hi) * .5
        self.span = np.maximum(hi - lo, 1.)
        self.reset_view()

    def reset_view(self):
        self.zoom = 1.
        self.pan[:] = 0.
        self.update()

    def paintEvent(self, _):
        w, h = max(1, self.width()), max(1, self.height())
        center = self.center + self.pan
        self.scale = min(w / self.span[0], h / self.span[1]) * .86 * self.zoom
        buf = np.empty((h, w, 3), dtype=np.uint8)
        buf[:] = (14, 20, 30)

        def pixels(points):
            return (points[:, self.axes] - center) * [self.scale, -self.scale] + [w/2, h/2]

        def raster(points, color):
            p = np.rint(pixels(points)).astype(np.int64)
            p = p[(p[:,0]>=0)&(p[:,0]<w)&(p[:,1]>=0)&(p[:,1]<h)]
            buf[p[:,1], p[:,0]] = color

        raster(self.map, (100, 120, 145))
        pose = None
        if self.window.show_scan.isChecked() and self.window.scan is not None:
            pose = matrix_from_pose(self.window.pose())
            raster(self.window.scan @ pose[:3,:3].T + pose[:3,3], (255, 191, 65))
        painter = QtGui.QPainter(self)
        image = QtGui.QImage(buf.data, w, h, buf.strides[0], QtGui.QImage.Format_RGB888)
        painter.drawImage(0, 0, image)
        if pose is not None:
            # Mark the scan origin and its local +X (or +Y in YZ) direction.
            origin = pose[:3, 3]
            tip = origin + pose[:3, self.axes[0]]
            a, b = (QtCore.QPointF(*p) for p in pixels(np.array([origin, tip])))
            painter.setPen(QtGui.QPen(QtGui.QColor('#ffbf41'), 2))
            painter.drawEllipse(a, 5., 5.)
            painter.drawLine(a, b)
        painter.setPen(QtGui.QColor('#dce5f0'))
        hint = 'Drag left/right to rotate  |  Shift: fine' if self.rotate else 'Drag to move the scan'
        painter.drawText(12, 22, hint)
        painter.drawText(12, h-12, '%.1f px/m' % self.scale)
        painter.end()

    def mousePressEvent(self, event):
        self.drag = (event.button(), event.pos())

    def mouseMoveEvent(self, event):
        if self.drag is None:
            return
        button, last = self.drag
        delta = event.pos() - last
        self.drag = (button, event.pos())
        dx, dy = delta.x()/self.scale, -delta.y()/self.scale
        if button == QtCore.Qt.LeftButton:
            if self.rotate:
                degrees_per_pixel = .05 if event.modifiers() & QtCore.Qt.ShiftModifier else .4
                self.rotated.emit(delta.x() * degrees_per_pixel)
            else:
                self.moved.emit(*self.axes, dx, dy)
        elif button == QtCore.Qt.RightButton:
            self.pan -= [dx, dy]
            self.update()

    def mouseReleaseEvent(self, _):
        self.drag = None

    def mouseDoubleClickEvent(self, _):
        self.reset_view()

    def wheelEvent(self, event):
        self.zoom = np.clip(self.zoom * 1.15**(event.angleDelta().y()/120), .2, 30)
        self.update()


class Window(QtWidgets.QWidget):
    def __init__(self, config, map_path, map_points, buffer):
        super().__init__()
        self.config, self.map_path, self.buffer = config, map_path, buffer
        self.map_stat = (map_path.stat().st_mtime_ns, map_path.stat().st_size)
        self.cfg = config['localization']
        self.scan = None
        self.saved_pose = np.r_[self.cfg['gicp_initial_translation'], self.cfg['gicp_initial_rpy_deg']]
        self.previous_pose = None
        self.process = None
        self.directory = tempfile.TemporaryDirectory(prefix='session-', dir=WORK)
        self.source_path = Path(self.directory.name) / 'scan.pcd'
        self.setWindowTitle('ET3 GICP Alignment Assistant')
        self.resize(1450, 800)
        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(QtWidgets.QLabel('Map: ' + str(map_path) + '  |  Gray: map   Orange: frozen scan'))
        self.info = QtWidgets.QLabel('Waiting for raw scans...')
        layout.addWidget(self.info)
        controls = QtWidgets.QHBoxLayout()
        self.boxes = []
        self.adjustment_buttons = []
        for i, label in enumerate(('X (m)', 'Y (m)', 'Z (m)', 'Roll (deg)', 'Pitch (deg)', 'Yaw (deg)')):
            controls.addWidget(QtWidgets.QLabel(label))
            box = QtWidgets.QDoubleSpinBox()
            box.setRange(-10000 if i<3 else -360, 10000 if i<3 else 360)
            box.setDecimals(4)
            box.setSingleStep(.05 if i<3 else 1.)
            box.setValue(self.saved_pose[i])
            self.boxes.append(box)
            controls.addWidget(box)
        layout.addLayout(controls)
        row = QtWidgets.QHBoxLayout()
        self.capture = QtWidgets.QPushButton('Freeze latest scan')
        self.capture.clicked.connect(self.freeze)
        row.addWidget(self.capture)
        self.show_scan = QtWidgets.QCheckBox('Show scan'); self.show_scan.setChecked(True)
        row.addWidget(self.show_scan)
        for label, callback in [('Reset to YAML', lambda: self.set_pose(self.saved_pose)), ('Zero pose', lambda: self.set_pose(np.zeros(6))), ('Undo refinement', self.undo)]:
            button=QtWidgets.QPushButton(label); button.clicked.connect(callback); row.addWidget(button); self.adjustment_buttons.append(button)
        layout.addLayout(row)
        views = QtWidgets.QHBoxLayout()
        self.translation_view = Projection(map_points, self)
        self.rotation_view = Projection(map_points, self, rotate=True)
        self.views = (self.translation_view, self.rotation_view)
        self.translation_view.moved.connect(self.translate)
        self.rotation_view.rotated.connect(self.rotate_scan)
        self.translation_plane = self.add_view(views, 'Translate', self.translation_view, [
            ('Top (XY)', (0, 1)), ('Front (XZ)', (0, 2)), ('Side (YZ)', (1, 2)),
        ])
        self.rotation_axis = self.add_view(views, 'Rotate', self.rotation_view, [
            ('Yaw (XY)', (0, 1)), ('Pitch (XZ)', (0, 2)), ('Roll (YZ)', (1, 2)),
        ])
        layout.addLayout(views, 1)
        for box in self.boxes: box.valueChanged.connect(self.changed)
        self.show_scan.toggled.connect(self.repaint_views)
        actions=QtWidgets.QHBoxLayout()
        self.evaluate = QtWidgets.QPushButton('Evaluate current pose')
        self.evaluate.clicked.connect(lambda: self.run_worker('evaluate'))
        self.refine = QtWidgets.QPushButton('Run GICP refinement')
        self.refine.clicked.connect(lambda: self.run_worker('refine'))
        self.save = QtWidgets.QPushButton('Save pose as YAML initial guess...')
        self.save.clicked.connect(self.save_pose)
        for button in (self.evaluate,self.refine,self.save): actions.addWidget(button); button.setEnabled(False)
        layout.addLayout(actions)
        self.result = QtWidgets.QLabel('Freeze a scan; drag on the left to move it, or drag on the right to rotate it.')
        self.result.setWordWrap(True); layout.addWidget(self.result)
        self.timer=QtCore.QTimer(self); self.timer.timeout.connect(self.tick); self.timer.start(250)

    @staticmethod
    def add_view(layout, title, view, options):
        panel = QtWidgets.QVBoxLayout()
        header = QtWidgets.QHBoxLayout()
        header.addWidget(QtWidgets.QLabel(title))
        selector = QtWidgets.QComboBox()
        for label, axes in options:
            selector.addItem(label, axes)
        selector.currentIndexChanged.connect(lambda: view.set_axes(selector.currentData()))
        header.addWidget(selector)
        header.addStretch()
        panel.addLayout(header)
        panel.addWidget(view, 1)
        layout.addLayout(panel, 1)
        return selector

    def pose(self): return np.array([box.value() for box in self.boxes])

    def set_pose(self, pose):
        for box, value in zip(self.boxes, pose): box.setValue(float(value))
        self.changed()

    def changed(self, *_):
        self.result.setText('Pose changed. Evaluate or refine to refresh the score.')
        self.repaint_views()

    def repaint_views(self, *_):
        for view in self.views: view.update()

    def translate(self, a, b, da, db):
        if self.can_drag_scan():
            self.boxes[a].setValue(self.boxes[a].value()+da)
            self.boxes[b].setValue(self.boxes[b].value()+db)

    def can_drag_scan(self):
        return self.process is None and self.scan is not None and self.show_scan.isChecked()

    def rotate_scan(self, degrees):
        if self.can_drag_scan() and degrees:
            # Selector order is yaw, pitch, roll; spin boxes store roll, pitch, yaw.
            box = self.boxes[5 - self.rotation_axis.currentIndex()]
            value = (box.value() + degrees + 180.) % 360. - 180.
            box.setValue(value)

    def undo(self):
        if self.process is None and self.previous_pose is not None:
            self.set_pose(self.previous_pose); self.previous_pose = None

    def tick(self):
        count = len(self.buffer.snapshot())
        last = self.buffer.last_receive
        fresh = last is not None and time.monotonic()-last < 3
        status = 'receiving' if fresh else 'no recent data - check driver'
        self.info.setText('Live buffer: %d/%d frames (%s)  |  Frozen: %s  |  Online fitness threshold: %.3f' % (
            count, self.buffer.frames.maxlen, status, '%d points' % len(self.scan) if self.scan is not None else 'none', self.cfg['gicp_fitness_threshold']))
        self.capture.setEnabled(fresh and count == self.buffer.frames.maxlen and self.process is None)
        if self.scan is None and self.capture.isEnabled(): self.freeze()

    def freeze(self):
        if self.process is not None: return
        frames = self.buffer.snapshot()
        if len(frames) < self.buffer.frames.maxlen: return
        points = source_cloud(frames, self.config)
        if len(points)<100:
            self.result.setText('Too few scan points; check LiDAR and crop settings.'); return
        self.scan = points
        write_pcd(self.source_path, np.column_stack((points, np.zeros(len(points)))))
        self.previous_pose = None
        for button in (self.evaluate,self.refine,self.save): button.setEnabled(True)
        self.result.setText('Scan frozen. Drag in Translate or Rotate to align the orange scan, then run GICP.')
        self.repaint_views()

    def check_map(self):
        st = self.map_path.stat()
        if (st.st_mtime_ns, st.st_size) != self.map_stat:
            raise ValueError('PCD changed since opening. Close and reopen the tool.')

    def run_worker(self, mode):
        if self.process is not None or self.scan is None: return
        try: self.check_map()
        except Exception as exc: self.result.setText(str(exc)); return
        self.before = self.pose()
        self.mode = mode
        self.process = QtCore.QProcess(self)
        self.process.setProgram(str(HELPER))
        self.process.setArguments([str(self.map_path), str(self.source_path), str(self.cfg['gicp_voxel_size']), str(self.cfg['gicp_max_correspondence_distance']), mode]+[str(v) for v in self.before])
        self.process.finished.connect(self.worker_finished)
        self.process.errorOccurred.connect(self.worker_error)
        self.busy(True)
        self.result.setText('Running '+mode+'...')
        self.process.start()

    def busy(self, value):
        for widget in [*self.boxes,*self.adjustment_buttons,self.evaluate,self.refine,self.save,self.capture]: widget.setEnabled(not value)

    def worker_error(self, error):
        if error == QtCore.QProcess.FailedToStart and self.process is not None:
            self.result.setText('Could not launch PCL helper: '+self.process.errorString())
            self.process.deleteLater(); self.process=None; self.busy(False)

    def worker_finished(self, code, _):
        process = self.process
        self.process = None
        self.busy(False)
        try:
            if code != 0: raise ValueError(bytes(process.readAllStandardError()).decode(errors='replace'))
            result = json.loads(bytes(process.readAllStandardOutput()))
            fitness = result['fitness']
            threshold = self.cfg['gicp_fitness_threshold']
            if self.mode=='refine' and result['converged']:
                self.previous_pose = self.before
                self.set_pose(pose_from_matrix(np.array(result['matrix']).reshape(4,4)))
            rmse = 'n/a' if result['inlier_rmse'] is None else '%.3f m' % result['inlier_rmse']
            state = ('converged' if result['converged'] else 'NOT converged; pose unchanged') if self.mode=='refine' else 'evaluated'
            gate = 'below' if fitness < threshold else 'above'
            self.result.setText('%s | Fitness %.4f m² (%s %.3f) | Overlap %.1f%% within %.2f m | Inlier RMSE %s | %d source / %d map points. Visually verify before saving.' % (
                state,fitness,gate,threshold,result['overlap']*100,self.cfg['gicp_max_correspondence_distance'],rmse,result['source_points'],result['map_points']))
        except Exception as exc: self.result.setText('PCL helper failed: '+str(exc))
        finally: process.deleteLater()

    def save_pose(self):
        if self.process is not None or self.scan is None: return
        answer = QtWidgets.QMessageBox.question(self,'Save initial guess','Update only gicp_initial_translation and gicp_initial_rpy_deg in et3.yaml?\nThis does not change live TF, map, thresholds or camera calibration. Restart is required.')
        if answer != QtWidgets.QMessageBox.Yes: return
        try:
            self.check_map()
            backup = save_guess(CONFIG,self.pose(),self.cfg['gicp_map_pcd'])
            self.saved_pose = self.pose()
            self.result.setText('Saved initial guess. Backup: '+str(backup))
        except Exception as exc: QtWidgets.QMessageBox.critical(self,'Save failed',str(exc))

    def closeEvent(self,event):
        if self.process is not None:
            self.process.kill(); self.process.waitForFinished(2000)
        self.directory.cleanup()
        super().closeEvent(event)


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2
    config = yaml.safe_load(CONFIG.read_text())
    cfg = config['localization']
    map_path = Path(cfg['gicp_map_pcd'])
    if not map_path.is_absolute(): map_path = CONFIG.parent.parent / map_path
    app = QtWidgets.QApplication(sys.argv)
    try:
        map_points = read_pcd_xyz(map_path)
        if len(map_points)<100: raise ValueError('Too few map points')
        if not master_reachable(): raise ValueError('ROS master unavailable. Start the LiDAR driver first.')
        rospy.init_node('et3_gicp_assist', anonymous=True, disable_signals=True)
        buffer=ScanBuffer(config['lidar_frame'],cfg['gicp_accumulate_frames'])
        subscriber=rospy.Subscriber(cfg['input_topic'],PointCloud2,buffer.receive,queue_size=2,buff_size=2**24)
        WORK.mkdir(parents=True,exist_ok=True)
        window=Window(config,map_path,map_points,buffer)
        window.show()
        QtCore.QTimer.singleShot(0,lambda: print('[gicp-assist] window ready',flush=True))
        result=app.exec_()
        subscriber.unregister()
        return result
    except Exception as exc:
        print(str(exc),file=sys.stderr,flush=True)
        return 1


if __name__=='__main__':
    sys.exit(main())
