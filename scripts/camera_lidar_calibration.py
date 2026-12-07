#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Camera-LiDAR hand-eye calibration (host side).

Method: the camera and LiDAR are rigidly mounted together; a chessboard is
fixed in the world. The LiDAR pose T_map_lidar is logged by the mapping
helper (scripts/lidar_capture_mapper.cpp), and the camera board pose
T_cam_board comes from solvePnP with the existing intrinsics. For every
synchronized sample:

    T_map_lidar * X * T_cam_board = T_map_board   (constant)

where X = T_lidar_cam, i.e. p_lidar = X * p_cam. This is OpenCV's eye-in-hand
problem, solved with cv2.calibrateHandEye.

Commands:
  capture   Record timestamped board poses on request (or while moving with --auto).
  solve     Pair the board data with a LiDAR pose CSV and solve X.
  apply     Convert X to the project's fixed map->camera profile (optional).
  status    Show the input/output files.

The LiDAR pose CSV format (written by the mapper's --pose-log option):
  # timestamp,x,y,z,qx,qy,qz,qw,host_receive_time,timestamp_source,gicp_fitness
  ... T_map_lidar, quaternion for map <- lidar ...
  # jump,host_receive_time,translation_m,rotation_deg   (live rejection notice)

The board CSV format (written by capture):
  timestamp,rvec_x,rvec_y,rvec_z,tvec_x,tvec_y,tvec_z,reproj_error_px,host_dequeue_time,timestamp_source
  ... T_cam_board from solvePnP, quaternion is not used ...

Legacy CSVs use the same first eight fields and can still be replayed.
"""
import argparse
import csv
import math
import sys
import time
from bisect import bisect_right
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import camera_calibration as cc  # noqa: E402

PROJECT = SCRIPT_DIR.parent
CALIBRATION_DIR = PROJECT / 'src/camera/calibration'
DEFAULT_CONFIG = CALIBRATION_DIR / 'config/laboratory.yaml'
DEFAULT_INTRINSICS = CALIBRATION_DIR / 'data/intrinsics.yaml'
DEFAULT_OUTPUT = CALIBRATION_DIR / 'data/lidar_extrinsics.yaml'
DEFAULT_EXTRINSICS = CALIBRATION_DIR / 'data/extrinsics.yaml'
DEFAULT_PROFILE = CALIBRATION_DIR / 'data/laboratory.yaml'
DEFAULT_DATA_DIR = PROJECT / '.logs/camera_lidar_calib'
QUALITY_LIMITS = cc.HAND_EYE_QUALITY_LIMITS
MOTION_ANGLE_TOLERANCE_DEG = 3.0
MIN_ROTATION_SPREAD_DEG = 2.0
DEFAULT_TIME_TOLERANCE = 0.10
DEFAULT_SKIP_INITIAL_SECONDS = 1.0
LIDAR_STALE_SECONDS = 0.5

HAND_EYE_METHODS = {
    'park': cv2.CALIB_HAND_EYE_PARK,
    'tsai': cv2.CALIB_HAND_EYE_TSAI,
    'horaud': cv2.CALIB_HAND_EYE_HORAUD,
    'andreff': cv2.CALIB_HAND_EYE_ANDREFF,
    'daniilidis': cv2.CALIB_HAND_EYE_DANIILIDIS,
}


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------
def pose_from_rvec_tvec(rvec, tvec):
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))[0]
    matrix[:3, 3] = np.asarray(tvec, dtype=np.float64).reshape(3)
    return matrix


def matrix_to_rvec_tvec(matrix):
    rvec, _ = cv2.Rodrigues(np.asarray(matrix[:3, :3], dtype=np.float64))
    return rvec.reshape(3, 1), np.asarray(matrix[:3, 3], dtype=np.float64).reshape(3, 1)


def pose_from_xyz_quat(x, y, z, qx, qy, qz, qw):
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-9:
        return None
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])
    matrix[:3, 3] = (x, y, z)
    return matrix


def rotation_angle_deg(rotation):
    value = (np.trace(np.asarray(rotation, dtype=np.float64)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, float(value)))))


def quat_slerp(q0, q1, alpha):
    q0 = np.asarray(q0, dtype=np.float64)
    q1 = np.asarray(q1, dtype=np.float64)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        result = q0 + alpha * (q1 - q0)
        return result / np.linalg.norm(result)
    theta = math.acos(max(-1.0, min(1.0, dot)))
    sin_theta = math.sin(theta)
    return (math.sin((1.0 - alpha) * theta) / sin_theta * q0 +
            math.sin(alpha * theta) / sin_theta * q1)


def matrix_to_quat(matrix):
    # Eigen/OpenCV style [x, y, z, w] with w >= 0.
    rotation = np.asarray(matrix[:3, :3], dtype=np.float64)
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (rotation[2, 1] - rotation[1, 2]) / scale
        y = (rotation[0, 2] - rotation[2, 0]) / scale
        z = (rotation[1, 0] - rotation[0, 1]) / scale
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
            x = 0.25 * scale
            y = (rotation[0, 1] + rotation[1, 0]) / scale
            z = (rotation[0, 2] + rotation[2, 0]) / scale
            w = (rotation[2, 1] - rotation[1, 2]) / scale
        elif index == 1:
            scale = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
            x = (rotation[0, 1] + rotation[1, 0]) / scale
            y = 0.25 * scale
            z = (rotation[1, 2] + rotation[2, 1]) / scale
            w = (rotation[0, 2] - rotation[2, 0]) / scale
        else:
            scale = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
            x = (rotation[0, 2] + rotation[2, 0]) / scale
            y = (rotation[1, 2] + rotation[2, 1]) / scale
            z = 0.25 * scale
            w = (rotation[1, 0] - rotation[0, 1]) / scale
    quaternion = np.array([x, y, z, w], dtype=np.float64)
    quaternion /= np.linalg.norm(quaternion)
    if quaternion[3] < 0:
        quaternion = -quaternion
    return quaternion


def euler_to_rotation(roll_deg, pitch_deg, yaw_deg):
    r, p, y = [math.radians(value) for value in (roll_deg, pitch_deg, yaw_deg)]
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


# ---------------------------------------------------------------------------
# File helpers
# ---------------------------------------------------------------------------
def parse_lidar_pose(parts):
    if len(parts) < 8:
        raise ValueError('need 8 comma-separated values')
    values = [float(value) for value in parts[:8]]
    if not all(math.isfinite(value) for value in values):
        return None
    matrix = pose_from_xyz_quat(*values[1:])
    return (values[0], matrix) if matrix is not None else None


def read_lidar_poses(path):
    """Read timestamp,x,y,z,qx,qy,qz,qw; return sorted [(time, T_map_lidar)]."""
    samples = []
    with open(path, 'r', encoding='utf-8') as handle:
        for line_number, line in enumerate(handle, 1):
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            try:
                sample = parse_lidar_pose(line.split(','))
            except ValueError as error:
                raise ValueError(f'{path}:{line_number}: {error}')
            if sample is not None:
                samples.append(sample)
    if len(samples) < 2:
        raise ValueError(f'LiDAR pose file has too few valid samples: {path}')
    samples.sort(key=lambda item: item[0])
    return samples


def read_board_observations(path):
    """Read timestamp,rvec(3),tvec(3),error; return [(time, rvec, tvec, error)]."""
    observations = []
    with open(path, 'r', encoding='utf-8') as handle:
        for line_number, line in enumerate(handle, 1):
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            if line_number == 1 and line.lower().startswith('timestamp'):
                continue
            parts = line.split(',')
            if len(parts) < 8:
                raise ValueError(f'{path}:{line_number}: need 8 comma-separated values')
            try:
                values = [float(value) for value in parts[:8]]
            except ValueError as error:
                raise ValueError(f'{path}:{line_number}: {error}')
            if not all(math.isfinite(value) for value in values):
                continue
            observations.append((values[0], np.array(values[1:4]), np.array(values[4:7]),
                                 values[7]))
    if not observations:
        raise ValueError(f'board data is empty: {path}')
    observations.sort(key=lambda item: item[0])
    return observations


def interpolate_lidar_pose(samples, timestamp, tolerance, *, times=None):
    """Interpolate T_map_lidar at a wall-clock timestamp (quaternion slerp)."""
    if not samples:
        return None
    if times is None:
        times = [item[0] for item in samples]
    if timestamp < times[0] or timestamp > times[-1]:
        return None
    if timestamp == times[-1]:
        return samples[-1][1]
    right = bisect_right(times, timestamp)
    left = max(0, right - 1)
    t0, T0 = samples[left]
    t1, T1 = samples[min(right, len(samples) - 1)]
    if t1 - t0 <= 1e-9:
        return T0
    if timestamp - t0 <= 1e-9:
        return T0
    if t1 - timestamp <= 1e-9:
        return T1
    if max(timestamp - t0, t1 - timestamp) > tolerance + 1e-6:
        return None
    alpha = (timestamp - t0) / (t1 - t0)
    translation = (1.0 - alpha) * T0[:3, 3] + alpha * T1[:3, 3]
    q0 = matrix_to_quat(T0)
    q1 = matrix_to_quat(T1)
    quaternion = quat_slerp(q0, q1, alpha)
    x, y, z, w = quaternion
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    matrix[:3, 3] = translation
    return matrix


# ---------------------------------------------------------------------------
# Board detection / PnP
# ---------------------------------------------------------------------------
def board_object_points(columns, rows, square_size):
    points = np.zeros((columns * rows, 3), dtype=np.float32)
    points[:, :2] = np.mgrid[0:columns, 0:rows].T.reshape(-1, 2) * float(square_size)
    return points


def solve_board_pose(object_points, image_points, camera_matrix, distortion):
    flags = [getattr(cv2, 'SOLVEPNP_SQPNP', None), cv2.SOLVEPNP_IPPE,
             cv2.SOLVEPNP_ITERATIVE]
    for flag in flags:
        if flag is None:
            continue
        try:
            solved, rvec, tvec = cv2.solvePnP(object_points, image_points, camera_matrix,
                                             distortion, flags=flag)
        except cv2.error:
            continue
        if not solved:
            continue
        rvec, tvec = cv2.solvePnPRefineLM(object_points, image_points,
                                          camera_matrix, distortion, rvec, tvec)
        camera_points = (object_points @ cv2.Rodrigues(rvec)[0].T +
                         tvec.reshape(1, 3))
        if not np.all(camera_points[:, 2] > 0):
            continue
        projected, _ = cv2.projectPoints(object_points, rvec, tvec,
                                         camera_matrix, distortion)
        errors = np.linalg.norm(projected.reshape(-1, 2) -
                                np.asarray(image_points).reshape(-1, 2), axis=1)
        return rvec, tvec, float(math.sqrt(float(np.mean(errors ** 2))))
    raise ValueError('solvePnP failed: no valid board pose')


# ---------------------------------------------------------------------------
# capture
# ---------------------------------------------------------------------------
class LiveLidarPoses:
    """Tail the current capture's pose CSV without blocking on the mapper."""

    def __init__(self, path):
        self.path = path
        self.offset = 0
        self.samples = []
        self.times = []
        self.last_received = None
        self.jump = None
        self.jump_active = False

    def poll(self):
        try:
            with self.path.open('rb') as handle:
                handle.seek(self.offset)
                for line in handle:
                    if not line.endswith(b'\n'):
                        break  # retry a partial write on the next poll
                    self.offset += len(line)
                    parts = line.decode('utf-8').strip().split(',')
                    if parts[0] == '# jump' and len(parts) == 4:
                        self.jump = tuple(map(float, parts[1:4]))
                        self.jump_active = True
                    elif parts[0] and not parts[0].startswith('#'):
                        sample = parse_lidar_pose(parts)
                        if sample is not None:
                            index = bisect_right(self.times, sample[0])
                            self.times.insert(index, sample[0])
                            self.samples.insert(index, sample)
                            self.last_received = float(parts[8]) if len(parts) > 8 else sample[0]
                            self.jump_active = False
        except FileNotFoundError:
            pass  # the mapper may still be starting

    def status(self, now, skip_initial_seconds):
        if self.jump_active:
            _, distance, angle = self.jump
            return (False, f'LiDAR: JUMP rejected ({distance:.2f} m / '
                    f'{angle:.1f} deg) - return to last good pose', (0, 0, 255))
        if self.last_received is None:
            return False, 'LiDAR: waiting for the first valid pose', (0, 255, 255)
        age = now - self.last_received
        if not math.isfinite(age) or age > LIDAR_STALE_SECONDS:
            return False, 'LiDAR: no recent pose - hold still or return to last good pose', (0, 0, 255)
        if len(self.times) < 2 or self.times[-1] - self.times[0] < skip_initial_seconds:
            return False, 'LiDAR: initializing - hold still', (0, 255, 255)
        if self.jump is not None and now - self.jump[0] < 1.0:
            return True, 'LiDAR: tracking (recovered after jump)', (0, 255, 0)
        return True, 'LiDAR: tracking', (0, 255, 0)

    def has_pair(self, timestamp, tolerance, skip_initial_seconds):
        if len(self.times) < 2 or timestamp < self.times[0] + max(0.0, skip_initial_seconds):
            return False
        return interpolate_lidar_pose(self.samples, timestamp, tolerance,
                                      times=self.times) is not None


class BoardDetector:
    """Use a low-resolution pre-check with retries on the original frame."""

    def __init__(self, board_size, gate_width, retry_interval):
        if not math.isfinite(retry_interval) or retry_interval < 0:
            raise ValueError('--gate-retry-interval must be finite and nonnegative')
        self.board_size = board_size
        self.gate_width = gate_width
        self.retry_interval = retry_interval
        self.retry_at = 0.0

    def detect(self, gray):
        if 0 < self.gate_width < gray.shape[1]:
            scale = self.gate_width / gray.shape[1]
            small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            gate_found, _ = cv2.findChessboardCornersSB(
                small, self.board_size, cv2.CALIB_CB_NORMALIZE_IMAGE)
            if not gate_found and (self.retry_interval == 0 or time.monotonic() < self.retry_at):
                return False, None

        # After recovery, keep trying the original frame on consecutive gate misses.
        # Throttle those attempts after a full-resolution miss, when the board may be gone.
        found, corners = cc.detect_board_corners(gray, self.board_size)
        self.retry_at = 0.0 if found else time.monotonic() + self.retry_interval
        return found, corners


def detect_board_pose(frame, detector, object_points, camera_matrix, distortion):
    gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found, corners = detector.detect(gray)
    if not found:
        return None, None
    try:
        return corners, solve_board_pose(object_points, corners, camera_matrix, distortion)
    except (ValueError, cv2.error):
        return corners, None


def capture(args):
    lidar = LiveLidarPoses(args.lidar_poses) if args.lidar_poses is not None else None
    if lidar is not None and (not math.isfinite(args.time_tolerance) or args.time_tolerance <= 0
                              or not math.isfinite(args.lidar_time_offset)
                              or not math.isfinite(args.skip_initial_seconds)):
        raise ValueError('invalid LiDAR pairing time settings')
    config = yaml.safe_load(args.config.read_text(encoding='utf-8'))
    capture_settings = config['capture']
    intr_settings = config['intrinsics']
    intrinsics = cc.read_intrinsics(args.intrinsics,
                                    intr_settings.get('imported_image_size'))
    camera_matrix = intrinsics['camera_matrix']
    distortion = intrinsics['distortion_coefficients']
    columns = int(intr_settings['board_columns'])
    rows = int(intr_settings['board_rows'])
    square_size = float(intr_settings['square_size_meters'])
    board_size = (columns, rows)
    # Manual capture tests one specific frame, so never skip it on a pre-check miss.
    detector = BoardDetector(board_size, args.gate_width if args.auto else 0,
                             args.gate_retry_interval)
    object_points = board_object_points(columns, rows, square_size)

    output = Path(args.output) if args.output else (
        DEFAULT_DATA_DIR / f'board_poses_{datetime.now().strftime("%Y%m%d_%H%M%S")}.csv')
    output = output.expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    image_dir = Path(args.save_images).expanduser().resolve() if args.save_images else None
    if image_dir is not None:
        image_dir.mkdir(parents=True, exist_ok=True)

    camera, stream, pixel_format, timeout_microseconds = cc.open_camera_stream(capture_settings)
    preview_width = int(capture_settings.get('preview_max_width_pixels', 1280))
    window = 'Camera-LiDAR calibration'
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    window_initialized = False
    accepted = 0
    last_accepted_time = None
    last_accepted_pose = None
    last_fps_time = time.monotonic()
    frame_count = 0
    smoothed_fps = 0.0
    start_time = time.monotonic()
    pending = None
    awaiting_pair = None
    last_detection = None
    requested_at = None
    button = None
    lidar_ready = lidar is None
    manual_status = ('Keep the full board visible, then click Steady / Capture', (0, 255, 255))

    def request_sample():
        nonlocal requested_at
        if (lidar_ready and pending is None and awaiting_pair is None
                and requested_at is None and accepted < args.max_samples):
            # Same wall clock as grab_latest(..., with_timestamp=True).
            requested_at = time.time()

    def click(event, x, y, _flags, _data):
        if event == cv2.EVENT_LBUTTONUP and button is not None:
            x0, y0, x1, y1 = button
            if x0 <= x <= x1 and y0 <= y <= y1:
                request_sample()

    if not args.auto:
        cv2.setMouseCallback(window, click)
    handle = open(output, 'w', newline='', encoding='utf-8')
    writer = csv.writer(handle)
    writer.writerow(['timestamp', 'rvec_x', 'rvec_y', 'rvec_z',
                     'tvec_x', 'tvec_y', 'tvec_z', 'reproj_error_px',
                     'host_dequeue_time', 'timestamp_source'])
    handle.flush()
    print(f'Board {columns}x{rows}, square {square_size:g} m, intrinsics {args.intrinsics}')
    print(f'Output: {output}')
    if args.auto:
        print('Auto capture: move the rig slowly with the fixed board visible. Q/ESC ends.')
    else:
        print('Manual capture: hold still and click Steady / Capture (or SPACE). '
              'Wait for Saved before moving. Q/ESC ends.')
    worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='chessboard')
    acquisition_started = False
    try:
        camera.start_acquisition()
        acquisition_started = True
        while True:
            frame_request_at = requested_at
            raw, timestamp, dequeue_time, timestamp_source = cc.grab_latest(
                stream, timeout_microseconds, with_timestamp=True)
            received_at = time.monotonic()
            if lidar is not None:
                lidar.poll()
                lidar_ready, lidar_text, lidar_color = lidar.status(
                    dequeue_time, args.skip_initial_seconds)
            frame_count += 1
            if pixel_format == 'BayerRG8':
                frame = cv2.cvtColor(raw, cv2.COLOR_BayerRGGB2BGR)
            else:
                frame = raw
            if frame.shape[0] != intrinsics.get('image_height', frame.shape[0]) or \
                    frame.shape[1] != intrinsics.get('image_width', frame.shape[1]):
                raise ValueError('camera frame size does not match the intrinsics file')

            completed = None
            measurement = None
            quality_ok = False
            if pending is not None and pending[0].done():
                (future, sample_frame, sample_timestamp, sample_received_at,
                 sample_dequeue_time, sample_timestamp_source) = pending
                corners, measurement = future.result()
                completed = (sample_frame, sample_received_at, corners)
                error_px = measurement[2] if measurement is not None else None
                quality_ok = error_px is not None and error_px <= args.max_reprojection_error
                last_detection = (sample_received_at, corners is not None, error_px)
                pending = None
                if not args.auto:
                    if corners is None:
                        message = 'Not saved: no full chessboard'
                    elif measurement is None:
                        message = 'Not saved: board pose unavailable'
                    elif not quality_ok:
                        message = f'Not saved: reprojection error {error_px:.2f} px'
                    else:
                        message = None  # The successful write below sets the status.
                    if message is not None:
                        manual_status = (message + ' - try again', (0, 165, 255))
                        print(f'{message}; try again.', flush=True)

            if quality_ok:
                rvec, tvec, board_error = measurement
                pose = pose_from_rvec_tvec(rvec, tvec)
                should_record = not args.auto or last_accepted_time is None
                if not should_record and sample_timestamp - last_accepted_time >= args.min_interval:
                    delta = np.linalg.inv(last_accepted_pose) @ pose
                    translation = float(np.linalg.norm(delta[:3, 3]))
                    rotation = rotation_angle_deg(delta[:3, :3])
                    should_record = (translation >= args.min_translation or
                                     rotation >= args.min_rotation_deg)
                if should_record and accepted < args.max_samples:
                    row = ([f'{sample_timestamp:.9f}'] +
                           [f'{value:.12g}' for value in rvec.reshape(3)] +
                           [f'{value:.12g}' for value in tvec.reshape(3)] +
                           [f'{board_error:.6f}', f'{sample_dequeue_time:.9f}',
                            sample_timestamp_source])
                    wait = LIDAR_STALE_SECONDS + max(0.0, args.lidar_time_offset)
                    awaiting_pair = (sample_timestamp, pose, board_error, row, sample_frame,
                                     received_at + wait)

            if awaiting_pair is not None:
                sample_time, pose, error_px, row, sample_frame, deadline = awaiting_pair
                if lidar is None or lidar.has_pair(sample_time + args.lidar_time_offset,
                                                  args.time_tolerance, args.skip_initial_seconds):
                    writer.writerow(row)
                    handle.flush()
                    accepted += 1
                    if not args.auto:
                        label = 'paired' if lidar is not None else 'camera only'
                        manual_status = (f'Saved #{accepted} ({label})  reproj {error_px:.2f} px',
                                         (0, 255, 0))
                    last_accepted_time = sample_time
                    last_accepted_pose = pose
                    print(f'sample {accepted}: error {error_px:.3f} px, '
                          f'pose t={np.round(pose[:3, 3], 3).tolist()}', flush=True)
                    if image_dir is not None:
                        saved = (cv2.rotate(sample_frame, cv2.ROTATE_180)
                                 if args.rotate_180 else sample_frame)
                        cv2.imwrite(str(image_dir / f'{int(sample_time * 1e9)}.png'), saved)
                    awaiting_pair = None
                elif received_at >= deadline:
                    awaiting_pair = None
                    if not args.auto:
                        message = 'Not saved: no synchronized LiDAR pose - try again'
                        manual_status = (message, (0, 165, 255))
                        print(message, flush=True)
            # preview
            now = time.monotonic()
            if now - last_fps_time >= 2.0:
                smoothed_fps = frame_count / (now - last_fps_time)
                last_fps_time = now
                frame_count = 0
            display_frame = frame
            display_corners = None
            if completed is not None and completed[2] is not None and now - completed[1] <= 0.2:
                display_frame, _, display_corners = completed
            if args.rotate_180:
                display_frame = cv2.rotate(display_frame, cv2.ROTATE_180)
                if display_corners is not None:
                    display_corners = display_corners.copy()
                    display_corners[:, :, 0] = display_frame.shape[1] - 1 - display_corners[:, :, 0]
                    display_corners[:, :, 1] = display_frame.shape[0] - 1 - display_corners[:, :, 1]
            preview_scale = min(1.0, preview_width / display_frame.shape[1])
            preview = cv2.resize(display_frame, None, fx=preview_scale, fy=preview_scale)
            if preview.ndim == 2:
                preview = cv2.cvtColor(preview, cv2.COLOR_GRAY2BGR)
            if display_corners is not None:
                cv2.drawChessboardCorners(preview, board_size,
                                          display_corners * preview_scale, True)
            if not args.auto:
                if awaiting_pair is not None:
                    text, color = 'Board OK - waiting for LiDAR pair', (0, 255, 255)
                elif pending is not None or requested_at is not None:
                    text, color = 'Sampling... hold still', (0, 255, 255)
                else:
                    text, color = manual_status
            elif last_detection is None or now - last_detection[0] > 0.5:
                text = 'checking chessboard...'
                color = (0, 255, 255)
            elif not last_detection[1]:
                text = 'no full chessboard - bring it fully into view'
                color = (0, 0, 255)
            elif last_detection[2] is None:
                text = 'chessboard found - pose unavailable'
                color = (0, 255, 255)
            else:
                error_px = last_detection[2]
                text = 'board OK'
                color = (0, 255, 0)
                if error_px > args.max_reprojection_error:
                    text = 'board pose rejected'
                    color = (0, 255, 255)
                text += f'  reproj {error_px:.2f} px'
            cv2.putText(preview, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, color, 2)
            cv2.putText(preview, f'accepted {accepted}  FPS {smoothed_fps:.1f}',
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            if lidar is not None:
                cv2.putText(preview, lidar_text, (10, 90), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, lidar_color, 2)
            if args.auto:
                cv2.putText(preview, 'move slowly; keep the board fixed; Q/ESC ends',
                            (10, preview.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX,
                            0.55, (0, 255, 0), 1)
            else:
                footer_y = preview.shape[0]
                preview = cv2.copyMakeBorder(preview, 0, 52, 0, 0, cv2.BORDER_CONSTANT,
                                             value=(32, 32, 32))
                button = (10, footer_y + 6, 200, footer_y + 46)
                busy = pending is not None or requested_at is not None or awaiting_pair is not None
                cv2.rectangle(preview, button[:2], button[2:],
                              (85, 85, 85) if busy or not lidar_ready else (47, 126, 46), cv2.FILLED)
                button_text = ('Sampling...' if busy else
                               'Steady / Capture' if lidar_ready else 'LiDAR not ready')
                cv2.putText(preview, button_text,
                            (22, footer_y + 33), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (255, 255, 255), 1, cv2.LINE_AA)
                cv2.putText(preview, 'SPACE: capture | Q/ESC: finish',
                            (214, footer_y + 33), cv2.FONT_HERSHEY_SIMPLEX,
                            0.55, (235, 235, 235), 1, cv2.LINE_AA)
            if not window_initialized:
                cv2.resizeWindow(window, preview.shape[1], preview.shape[0])
                window_initialized = True
            cv2.imshow(window, preview)
            key = cv2.waitKey(1) & 255
            if key in (27, ord('q'), ord('Q')):
                break
            if accepted >= args.max_samples:
                print('reached --max-samples', flush=True)
                break
            if args.duration > 0 and time.monotonic() - start_time >= args.duration:
                print('reached --duration', flush=True)
                break

            if not args.auto and key == ord(' '):
                request_sample()

            # Keep one detection in flight and never use a buffered pre-click frame.
            if pending is None and awaiting_pair is None and (args.auto or
                    (frame_request_at is not None and timestamp > frame_request_at)):
                requested_at = None
                if not lidar_ready:
                    if not args.auto:
                        manual_status = ('Not saved: LiDAR not ready - try again', (0, 165, 255))
                    continue
                future = worker.submit(detect_board_pose, frame, detector, object_points,
                                       camera_matrix, distortion)
                pending = (future, frame, timestamp, received_at, dequeue_time, timestamp_source)
    finally:
        worker.shutdown(wait=False, cancel_futures=True)
        handle.close()
        try:
            if acquisition_started:
                camera.stop_acquisition()
        finally:
            cv2.destroyAllWindows()
    print(f'{accepted} samples written to {output}')
    if accepted < args.min_samples:
        print(f'WARNING: only {accepted} samples; hand-eye calibration needs more. '
              'Move the rig so the board is seen from different angles.', flush=True)
    return output


# ---------------------------------------------------------------------------
# solve
# ---------------------------------------------------------------------------
def select_keyframes(pairs, rotation_deg, translation_m):
    if not pairs:
        return []
    selected = [pairs[0]]
    for pair in pairs[1:]:
        delta = np.linalg.inv(selected[-1]['lidar']) @ pair['lidar']
        rotation = rotation_angle_deg(delta[:3, :3])
        translation = float(np.linalg.norm(delta[:3, 3]))
        if rotation >= rotation_deg or translation >= translation_m:
            selected.append(pair)
    return selected


def rotation_distances(rotations):
    flattened = rotations.reshape(-1, 9)
    traces = flattened @ flattened.T
    return np.degrees(np.arccos(np.clip((traces - 1.0) * 0.5, -1.0, 1.0)))


def filter_motion_outliers(pairs):
    # Conjugation by a fixed hand-eye rotation preserves relative rotation angle.
    lidar = np.stack([pair['lidar'][:3, :3] for pair in pairs])
    board = np.stack([pair['board'][:3, :3] for pair in pairs])
    disagreement = np.abs(rotation_distances(lidar) - rotation_distances(board))
    np.fill_diagonal(disagreement, np.nan)
    keep = np.nanmedian(disagreement, axis=1) <= MOTION_ANGLE_TOLERANCE_DEG
    return [pair for pair, accepted in zip(pairs, keep) if accepted]


def rotation_spread(pairs):
    rotations = np.stack([pair['lidar'][:3, :3] for pair in pairs])
    # Center the rotation vectors to avoid depending on the first pose for the spread.
    mean_rotation = mean_rotation_matrix(rotations)
    vectors = np.stack([cv2.Rodrigues(mean_rotation.T @ rotation)[0].ravel()
                        for rotation in rotations])
    values = np.linalg.svd(vectors - vectors.mean(axis=0), compute_uv=False)
    return float(np.degrees(values[1]) / math.sqrt(len(pairs)))


def mean_rotation_matrix(rotations):
    u, _, vt = np.linalg.svd(rotations.mean(axis=0))
    correction = np.diag([1.0, 1.0, np.linalg.det(u @ vt)])
    return u @ correction @ vt


def solve_pairs(pairs, method, min_samples):
    if len(pairs) < min_samples:
        raise ValueError(f'not enough synchronized samples: {len(pairs)} < {min_samples}')
    spread = rotation_spread(pairs)
    if spread < MIN_ROTATION_SPREAD_DEG:
        raise ValueError(f'insufficient motion around a second rotation axis '
                         f'({spread:.2f} deg spread, need {MIN_ROTATION_SPREAD_DEG:.1f} deg)')
    rotation_gripper = [pair['lidar'][:3, :3] for pair in pairs]
    translation_gripper = [pair['lidar'][:3, 3].reshape(3, 1) for pair in pairs]
    rotation_target = [pair['board'][:3, :3] for pair in pairs]
    translation_target = [pair['board'][:3, 3].reshape(3, 1) for pair in pairs]
    rotation, translation = cv2.calibrateHandEye(
        rotation_gripper, translation_gripper, rotation_target, translation_target,
        method=method)
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation.reshape(3)
    if not np.isfinite(matrix).all() or not np.allclose(rotation.T @ rotation, np.eye(3),
                                                        atol=1e-5) or np.linalg.det(rotation) <= 0:
        raise ValueError('hand-eye solver produced an invalid transform; retry with diverse motion')
    return matrix


def board_residuals(pairs, matrix):
    poses = np.stack([pair['lidar'] @ matrix @ pair['board'] for pair in pairs])
    positions = poses[:, :3, 3]
    rotations = poses[:, :3, :3]
    center = np.median(positions, axis=0)
    # The median angular distance selects a reference even with a small number of bad poses.
    angles = rotation_distances(rotations)
    rotation_center = np.argmin(np.median(angles, axis=1))
    return np.linalg.norm(positions - center, axis=1), angles[rotation_center]


def consistency(pairs, matrix):
    translation, rotation = board_residuals(pairs, matrix)
    return tuple(float(np.sqrt(np.mean(residual ** 2))) for residual in (translation, rotation))


def validate_quality(metrics):
    for key, limit in QUALITY_LIMITS.items():
        value = metrics.get(key)
        if value is None or not math.isfinite(value) or value > limit or value < 0:
            raise ValueError(f'hand-eye quality check failed ({key}: {value}, expected 0 to {limit})')


def solve(args):
    lidar_samples = read_lidar_poses(args.lidar_poses)
    lidar_times = [timestamp for timestamp, _ in lidar_samples]
    time_offset = getattr(args, 'lidar_time_offset', 0.0)
    if (not math.isfinite(time_offset) or not math.isfinite(args.time_tolerance)
            or args.time_tolerance <= 0 or args.min_samples < 3
            or args.max_keyframes < args.min_samples):
        raise ValueError('invalid time offset/tolerance or keyframe limits')
    observations = read_board_observations(args.board_data)
    if args.skip_initial_seconds > 0:
        start_time = lidar_samples[0][0] + args.skip_initial_seconds
        before = len(observations)
        observations = [item for item in observations if item[0] + time_offset >= start_time]
        print(f'skipped {before - len(observations)} samples during the first '
              f'{args.skip_initial_seconds:g}s (mapper bootstrap)')
    pairs = []
    skipped_time = 0
    skipped_error = 0
    for timestamp, rvec, tvec, error in observations:
        if error > args.max_reprojection_error:
            skipped_error += 1
            continue
        lidar = interpolate_lidar_pose(lidar_samples, timestamp + time_offset,
                                       args.time_tolerance, times=lidar_times)
        if lidar is None:
            skipped_time += 1
            continue
        pairs.append({
            'time': timestamp,
            'lidar': lidar,
            'board': pose_from_rvec_tvec(rvec, tvec),
            'error': error,
        })
    pairs.sort(key=lambda pair: pair['time'])
    print(f'paired samples: {len(pairs)} (skipped time {skipped_time}, '
          f'reprojection {skipped_error})')
    if len(pairs) < args.min_samples:
        raise ValueError('not enough paired samples; check the pose log time range '
                         'and --time-tolerance')

    def choose_keyframes(rows):
        selected = select_keyframes(rows, args.keyframe_rotation_deg, args.keyframe_translation_m)
        if len(selected) < args.min_samples:
            selected = rows
        if len(selected) > args.max_keyframes:
            indices = np.linspace(0, len(selected) - 1, args.max_keyframes, dtype=int)
            selected = [selected[index] for index in indices]
        return selected

    def fit(rows, minimum=args.min_samples):
        return solve_pairs(rows, HAND_EYE_METHODS[args.method], minimum)

    def require_inliers(rows):
        if len(rows) < args.min_samples or len(rows) < 0.75 * len(pairs):
            raise ValueError(f'insufficient consistent samples ({len(rows)}/{len(pairs)}); '
                             'check tracking, synchronization and board visibility')

    inliers = filter_motion_outliers(pairs)
    print(f'rejected by relative rotation: {len(pairs) - len(inliers)}')
    require_inliers(inliers)
    keyframes = choose_keyframes(inliers)
    matrix = fit(keyframes)
    board_translation, board_rotation = board_residuals(inliers, matrix)
    keep = (board_translation <= 0.10) & (board_rotation <= 5.0)
    print(f'rejected by fixed-board residual: {np.count_nonzero(~keep)}')
    inliers = [pair for pair, accepted in zip(inliers, keep) if accepted]
    require_inliers(inliers)
    keyframes = choose_keyframes(inliers)
    matrix = fit(keyframes)
    print(f'keyframes: {len(keyframes)}, consistent samples: {len(inliers)}/{len(pairs)}, '
          f'second-axis spread: {rotation_spread(keyframes):.2f} deg')
    translation_rms, rotation_rms = consistency(inliers, matrix)
    board_errors = [pair['error'] for pair in inliers]
    board_rms = float(math.sqrt(float(np.mean(np.square(board_errors)))))

    relative_translations = []
    relative_rotations = []
    for first, second in zip(keyframes, keyframes[1:]):
        delta = np.linalg.inv(first['lidar']) @ second['lidar']
        relative_translations.append(float(np.linalg.norm(delta[:3, 3])))
        relative_rotations.append(rotation_angle_deg(delta[:3, :3]))

    # Prefer a chronological check for drift. Interleave if either half is underconstrained.
    split_minimum = max(3, (args.min_samples + 1) // 2)
    split_rows = keyframes if len(keyframes) >= 2 * split_minimum else inliers
    half = len(split_rows) // 2
    def fit_group(rows, name):
        try:
            return fit(rows, split_minimum)
        except (ValueError, cv2.error) as error:
            raise ValueError(f'{name} ({len(rows)} samples): {error}') from error

    split_mode = 'chronological'
    try:
        left = fit_group(split_rows[:half], 'first half')
        right = fit_group(split_rows[half:], 'second half')
    except ValueError as chronological_error:
        print(f'chronological split unavailable: {chronological_error}; trying interleaved split')
        split_mode = 'interleaved'
        try:
            left = fit_group(split_rows[::2], 'odd-numbered samples')
            right = fit_group(split_rows[1::2], 'even-numbered samples')
        except ValueError as error:
            raise ValueError(f'interleaved split validation failed: {error}') from error
    delta = np.linalg.inv(left) @ right
    split_translation = float(np.linalg.norm(delta[:3, 3]))
    split_rotation = rotation_angle_deg(delta[:3, :3])

    rvec, tvec = matrix_to_rvec_tvec(matrix)
    output = Path(args.output) if args.output else DEFAULT_OUTPUT
    output = output.expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    parameters = {
        'transform_direction': 'lidar_from_camera',
        'lidar_rvec': rvec,
        'lidar_tvec': tvec,
        'lidar_matrix': matrix,
        'samples': int(len(pairs)),
        'inliers': int(len(inliers)),
        'keyframes': int(len(keyframes)),
        'method': args.method,
        'time_tolerance_seconds': float(args.time_tolerance),
        'lidar_time_offset_seconds': time_offset,
        'board_reprojection_rms_px': board_rms,
        'consistency_translation_rms_m': translation_rms,
        'consistency_rotation_rms_deg': rotation_rms,
        'relative_translation_span_m': float(max(relative_translations) if relative_translations else 0.0),
        'relative_rotation_span_deg': float(max(relative_rotations) if relative_rotations else 0.0),
        'split_translation_difference_m': split_translation,
        'split_rotation_difference_deg': split_rotation,
        'split_mode': split_mode,
        'note': ('X = T_lidar_cam, p_lidar = R * p_cam + t. The LiDAR poses come '
                 'from the incremental mapper in its map frame; the board is fixed. '
                 'For the project camera profile, use apply with the operating lidar pose.'),
    }
    print(f'X = T_lidar_cam: translation {np.round(matrix[:3, 3], 5).tolist()}, '
          f'rotation {rotation_angle_deg(matrix[:3, :3]):.3f} deg')
    print(f'board reprojection RMS {board_rms:.3f} px')
    print(f'consistency: translation {translation_rms:.4f} m, rotation {rotation_rms:.3f} deg')
    print(f'keyframe motion: translation span {parameters["relative_translation_span_m"]:.3f} m, '
          f'rotation span {parameters["relative_rotation_span_deg"]:.1f} deg')
    print(f'split difference ({split_mode}): {split_translation:.4f} m, {split_rotation:.3f} deg')
    validate_quality(parameters)
    cc.write_parameters(output, parameters)
    print(f'written: {output}')
    return output


# ---------------------------------------------------------------------------
# apply to the project's fixed camera profile
# ---------------------------------------------------------------------------
def read_lidar_extrinsics(path):
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise ValueError(f'cannot open {path}')
    try:
        if storage.getNode('lidar_matrix').empty():
            rvec = storage.getNode('lidar_rvec').mat()
            tvec = storage.getNode('lidar_tvec').mat()
            if rvec is None or tvec is None:
                raise ValueError('file needs lidar_matrix or lidar_rvec/lidar_tvec')
            return pose_from_rvec_tvec(rvec, tvec)
        return np.asarray(storage.getNode('lidar_matrix').mat(), dtype=np.float64)
    finally:
        storage.release()


def read_validated_hand_eye(path, *, profile=False):
    storage = cc.open_storage(path, cv2.FILE_STORAGE_READ)
    try:
        expected_direction = 'map_to_camera' if profile else 'lidar_from_camera'
        if storage.getNode('transform_direction').string() != expected_direction or (
                profile and storage.getNode('source').string() != 'lidar_hand_eye'):
            raise ValueError(f'{path} is not a hand-eye {expected_direction} result')
        quality = {}
        for key in QUALITY_LIMITS:
            node = storage.getNode(key)
            if node.isReal() or node.isInt():
                quality[key] = node.real()
        validate_quality(quality)
        matrix = storage.getNode('lidar_matrix').mat() if not storage.getNode('lidar_matrix').empty() else None
        if matrix is None:
            rvec = storage.getNode('lidar_rvec').mat()
            tvec = storage.getNode('lidar_tvec').mat()
            if rvec is None or tvec is None or rvec.size != 3 or tvec.size != 3:
                raise ValueError(f'{path} is missing a valid hand-eye transform')
            matrix = pose_from_rvec_tvec(rvec, tvec)
        if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
                or not np.allclose(matrix[3], [0, 0, 0, 1])
                or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-5)
                or np.linalg.det(matrix[:3, :3]) <= 0):
            raise ValueError(f'{path} contains an invalid rigid transform')
        if profile and 'camera_rotate_180=1' in storage.getNode('note').string():
            matrix[:3, :3] = matrix[:3, :3] @ euler_to_rotation(0.0, 0.0, 180.0)
        return matrix, quality
    finally:
        storage.release()


def apply_result(args, *, validated=None):
    if not args.yes:
        raise ValueError('apply overwrites the camera profile; pass --yes to confirm')
    matrix, quality = read_validated_hand_eye(args.input) if validated is None else validated
    if args.camera_rotate_180:
        # The runtime camera rotates every undistorted frame 180 deg about the
        # optical axis (camera_pipeline.yaml camera.rotate_180). The camera
        # frame becomes C_rot with p_rot = Rz(180) p_raw, so X_rot = X_raw Rz(180).
        matrix = matrix.copy()
        matrix[:3, :3] = matrix[:3, :3] @ euler_to_rotation(0.0, 0.0, 180.0)
    if len(args.lidar_map_pose) != 6 or not all(math.isfinite(value) for value in args.lidar_map_pose):
        raise ValueError('--lidar-map-pose needs x y z roll pitch yaw')
    tx, ty, tz, roll, pitch, yaw = args.lidar_map_pose
    map_lidar = np.eye(4, dtype=np.float64)
    map_lidar[:3, :3] = euler_to_rotation(roll, pitch, yaw)
    map_lidar[:3, 3] = (tx, ty, tz)
    map_camera = map_lidar @ matrix
    camera_map = np.linalg.inv(map_camera)
    rvec, tvec = matrix_to_rvec_tvec(camera_map)

    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    backup_dir = CALIBRATION_DIR / 'data/backup'
    backup_dir.mkdir(parents=True, exist_ok=True)
    for path in (args.extrinsics, args.profile):
        path = Path(path)
        if path.is_file():
            destination = backup_dir / f'{path.name}.{timestamp}'
            destination.write_bytes(path.read_bytes())
            print(f'backup: {destination}')

    intrinsics = cc.read_intrinsics(args.intrinsics)
    parameters = {
        **quality,
        'world_rvec': rvec,
        'world_tvec': tvec,
        'transform_direction': 'map_to_camera',
        'source': 'lidar_hand_eye',
        'lidar_rvec': matrix_to_rvec_tvec(matrix)[0],
        'lidar_tvec': matrix_to_rvec_tvec(matrix)[1],
        'note': ('map_to_camera = inverse(T_map_lidar_at_operating_pose * T_lidar_cam); '
                 'the current camera pipeline uses a fixed camera pose, so this is '
                 'valid only at the specified operating pose. camera_rotate_180=%d '
                 '(the pipeline must use the same camera.rotate_180 setting).'
                 % (1 if args.camera_rotate_180 else 0)),
    }
    cc.write_parameters(args.extrinsics, parameters)
    cc.write_parameters(args.profile, {**intrinsics, **parameters})
    print(f'updated: {args.extrinsics}')
    print(f'updated: {args.profile}')
    print('If the camera or LiDAR is moved, re-run capture/solve or update --lidar-map-pose.')
    return args.profile


def status(args):
    print(f'config:      {args.config}')
    print(f'intrinsics:  {args.intrinsics}')
    print(f'output:      {args.output}')
    print(f'data dir:    {DEFAULT_DATA_DIR}')
    if Path(args.output).is_file():
        matrix = read_lidar_extrinsics(args.output)
        print(f'current X translation: {np.round(matrix[:3, 3], 5).tolist()}')
    else:
        print('no lidar_extrinsics.yaml yet')
    latest = sorted(DEFAULT_DATA_DIR.glob('board_poses_*.csv')) if DEFAULT_DATA_DIR.is_dir() else []
    print('latest board data:', latest[-1] if latest else 'none')


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def build_parser():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)

    capture_parser = sub.add_parser('capture', help='record board poses with timestamps')
    capture_parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    capture_parser.add_argument('--intrinsics', type=Path, default=DEFAULT_INTRINSICS)
    capture_parser.add_argument('--output', type=Path, default=None,
                                help='board CSV output (default .logs/camera_lidar_calib/...)')
    capture_parser.add_argument('--lidar-poses', type=Path,
                                help='live pose CSV; show tracking and only save synchronized pairs')
    capture_parser.add_argument('--auto', action='store_true',
                                help='capture while moving (default: click Steady / Capture or SPACE)')
    capture_parser.add_argument('--max-reprojection-error', type=float, default=3.0)
    capture_parser.add_argument('--gate-width', type=int, default=640,
                                help='low-resolution pre-check width before the '
                                     'full-resolution board detection in --auto; 0 disables it')
    capture_parser.add_argument('--gate-retry-interval', type=float, default=0.5,
                                help='seconds to wait after a full-resolution miss before '
                                     'retrying on a pre-check miss (default 0.5; 0 disables retries)')
    capture_parser.add_argument('--min-interval', type=float, default=0.12,
                                help='minimum time between samples in --auto')
    capture_parser.add_argument('--min-translation', type=float, default=0.02,
                                help='translation threshold in --auto (meters)')
    capture_parser.add_argument('--min-rotation-deg', type=float, default=2.0,
                                help='rotation threshold in --auto (degrees)')
    capture_parser.add_argument('--min-samples', type=int, default=15)
    capture_parser.add_argument('--max-samples', type=int, default=300)
    capture_parser.add_argument('--duration', type=float, default=0.0,
                                help='stop after N seconds (0 = until Q/ESC)')
    capture_parser.add_argument('--save-images', type=Path, default=None,
                                help='optionally save accepted frames here')
    capture_parser.add_argument('--rotate-180', action='store_true',
                                help='rotate preview/saved frames 180 deg; '
                                     'board detection still uses the raw pixels')
    capture_parser.set_defaults(handler=capture)

    solve_parser = sub.add_parser('solve', help='solve X = T_lidar_cam')
    solve_parser.add_argument('--board-data', type=Path, required=True)
    solve_parser.add_argument('--lidar-poses', type=Path, required=True)
    solve_parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    solve_parser.add_argument('--min-samples', type=int, default=8)
    solve_parser.add_argument('--keyframe-rotation-deg', type=float, default=5.0)
    solve_parser.add_argument('--keyframe-translation-m', type=float, default=0.05)
    solve_parser.add_argument('--max-keyframes', type=int, default=120)
    solve_parser.add_argument('--method', choices=sorted(HAND_EYE_METHODS), default='park')
    solve_parser.add_argument('--max-reprojection-error', type=float, default=3.0)
    for pair_parser in (capture_parser, solve_parser):
        pair_parser.add_argument('--time-tolerance', type=float, default=DEFAULT_TIME_TOLERANCE,
                                 help='maximum gap to each neighboring LiDAR pose in seconds')
        pair_parser.add_argument('--lidar-time-offset', type=float, default=0.0,
                                 help='seconds added to the camera time when querying the LiDAR log')
        pair_parser.add_argument('--skip-initial-seconds', type=float, default=DEFAULT_SKIP_INITIAL_SECONDS,
                                 help='ignore samples in the first N seconds of the pose log')
    solve_parser.set_defaults(handler=solve)

    apply_parser = sub.add_parser('apply', help='write map->camera profile')
    apply_parser.add_argument('--input', type=Path, default=DEFAULT_OUTPUT)
    apply_parser.add_argument('--extrinsics', type=Path, default=DEFAULT_EXTRINSICS)
    apply_parser.add_argument('--profile', type=Path, default=DEFAULT_PROFILE)
    apply_parser.add_argument('--intrinsics', type=Path, default=DEFAULT_INTRINSICS)
    apply_parser.add_argument('--lidar-map-pose', type=float, nargs=6,
                              default=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                              metavar=('X', 'Y', 'Z', 'ROLL', 'PITCH', 'YAW'),
                              help='T_map_lidar at the operating pose (meters/degrees)')
    apply_parser.add_argument('--camera-rotate-180', action='store_true',
                              help='the camera pipeline rotates frames 180 deg '
                                   '(camera_pipeline.yaml camera.rotate_180=1)')
    apply_parser.add_argument('--yes', action='store_true',
                              help='confirm overwriting the camera profile')
    apply_parser.set_defaults(handler=apply_result)

    status_parser = sub.add_parser('status', help='show files')
    status_parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    status_parser.add_argument('--intrinsics', type=Path, default=DEFAULT_INTRINSICS)
    status_parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    status_parser.set_defaults(handler=status)
    return parser


def main():
    args = build_parser().parse_args()
    try:
        result = args.handler(args)
    except (ValueError, OSError, RuntimeError, KeyError, cv2.error,
            yaml.YAMLError) as error:
        sys.exit(str(error))
    if result is not None:
        print(result)


if __name__ == '__main__':
    main()
