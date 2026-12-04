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
  capture   Record board poses with wall timestamps while the rig moves.
  solve     Pair the board data with a LiDAR pose CSV and solve X.
  apply     Convert X to the project's fixed map->camera profile (optional).
  status    Show the input/output files.

The LiDAR pose CSV format (written by the mapper's --pose-log option):
  # wall_time,x,y,z,qx,qy,qz,qw
  ... T_map_lidar, quaternion for map <- lidar ...

The board CSV format (written by capture):
  timestamp,rvec_x,rvec_y,rvec_z,tvec_x,tvec_y,tvec_z,reproj_error_px
  ... T_cam_board from solvePnP, quaternion is not used ...
"""
import argparse
import csv
import math
import sys
import time
from bisect import bisect_right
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
def read_lidar_poses(path):
    """Read wall_time,x,y,z,qx,qy,qz,qw; return sorted [(time, T_map_lidar)]."""
    samples = []
    with open(path, 'r', encoding='utf-8') as handle:
        for line_number, line in enumerate(handle, 1):
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split(',')
            if len(parts) < 8:
                raise ValueError(f'{path}:{line_number}: need 8 comma-separated values')
            try:
                values = [float(value) for value in parts[:8]]
            except ValueError as error:
                raise ValueError(f'{path}:{line_number}: {error}')
            matrix = pose_from_xyz_quat(*values[1:])
            if matrix is None:
                continue
            samples.append((values[0], matrix))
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
            observations.append((values[0], np.array(values[1:4]), np.array(values[4:7]),
                                 values[7]))
    if not observations:
        raise ValueError(f'board data is empty: {path}')
    observations.sort(key=lambda item: item[0])
    return observations


def interpolate_lidar_pose(samples, timestamp, tolerance):
    """Interpolate T_map_lidar at a wall-clock timestamp (quaternion slerp)."""
    if not samples:
        return None
    times = [item[0] for item in samples]
    if timestamp < times[0] - tolerance or timestamp > times[-1] + tolerance:
        return None
    if timestamp <= times[0]:
        return samples[0][1]
    if timestamp >= times[-1]:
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
    if t1 - t0 > 0.5:
        # Likely a tracking gap; do not invent a pose across it.
        if timestamp - t0 <= tolerance:
            return T0
        if t1 - timestamp <= tolerance:
            return T1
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
def detect_board_gated(gray, board_size, gate_width):
    """Full-resolution board detection behind a cheap low-resolution gate.

    findChessboardCorners on a 1440x1080 frame takes seconds when the board is
    partly out of view. findChessboardCornersSB on a downscaled copy takes
    ~15 ms, so the expensive detector only runs once the gate has seen the
    board. The recorded corners always come from the full-resolution path.
    """
    if gate_width > 0 and gray.shape[1] > gate_width:
        scale = gate_width / gray.shape[1]
        small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        gate_found, _ = cv2.findChessboardCornersSB(
            small, board_size, cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not gate_found:
            return False, None
    return cc.detect_board_corners(gray, board_size)


def capture(args):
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
    handle = open(output, 'w', newline='', encoding='utf-8')
    writer = csv.writer(handle)
    writer.writerow(['timestamp', 'rvec_x', 'rvec_y', 'rvec_z',
                     'tvec_x', 'tvec_y', 'tvec_z', 'reproj_error_px'])
    handle.flush()
    print(f'Board {columns}x{rows}, square {square_size:g} m, intrinsics {args.intrinsics}')
    print(f'Output: {output}')
    print('Move the camera+LiDAR rig slowly with the fixed board visible. Q/ESC ends.')
    camera.start_acquisition()
    try:
        while True:
            raw = cc.grab_latest(stream, timeout_microseconds)
            timestamp = time.time()
            frame_count += 1
            if pixel_format == 'BayerRG8':
                frame = cv2.cvtColor(raw, cv2.COLOR_BayerRGGB2BGR)
            else:
                frame = raw
            if frame.shape[0] != intrinsics.get('image_height', frame.shape[0]) or \
                    frame.shape[1] != intrinsics.get('image_width', frame.shape[1]):
                raise ValueError('camera frame size does not match the intrinsics file')
            gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = detect_board_gated(gray, board_size, args.gate_width)
            board_error = None
            pose = None
            if found:
                try:
                    rvec, tvec, board_error = solve_board_pose(
                        object_points, corners, camera_matrix, distortion)
                    pose = pose_from_rvec_tvec(rvec, tvec)
                except (ValueError, cv2.error):
                    rvec = tvec = None
            if pose is not None and board_error <= args.max_reprojection_error:
                should_record = last_accepted_time is None
                if not should_record and timestamp - last_accepted_time >= args.min_interval:
                    delta = np.linalg.inv(last_accepted_pose) @ pose
                    translation = float(np.linalg.norm(delta[:3, 3]))
                    rotation = rotation_angle_deg(delta[:3, :3])
                    should_record = (translation >= args.min_translation or
                                     rotation >= args.min_rotation_deg)
                if should_record and accepted < args.max_samples:
                    writer.writerow([f'{timestamp:.9f}'] +
                                    [f'{value:.12g}' for value in rvec.reshape(3)] +
                                    [f'{value:.12g}' for value in tvec.reshape(3)] +
                                    [f'{board_error:.6f}'])
                    handle.flush()
                    accepted += 1
                    last_accepted_time = timestamp
                    last_accepted_pose = pose
                    print(f'sample {accepted}: error {board_error:.3f} px, '
                          f'pose t={np.round(pose[:3, 3], 3).tolist()}', flush=True)
                    if image_dir is not None:
                        saved = (cv2.rotate(frame, cv2.ROTATE_180)
                                 if args.rotate_180 else frame)
                        cv2.imwrite(str(image_dir / f'{int(timestamp * 1e9)}.png'), saved)
            # preview
            now = time.monotonic()
            if now - last_fps_time >= 2.0:
                smoothed_fps = frame_count / (now - start_time)
                last_fps_time = now
            display_frame = frame
            display_corners = corners
            if args.rotate_180:
                display_frame = cv2.rotate(frame, cv2.ROTATE_180)
                if found:
                    display_corners = corners.copy()
                    display_corners[:, :, 0] = frame.shape[1] - 1 - display_corners[:, :, 0]
                    display_corners[:, :, 1] = frame.shape[0] - 1 - display_corners[:, :, 1]
            preview_scale = min(1.0, preview_width / display_frame.shape[1])
            preview = cv2.resize(display_frame, None, fx=preview_scale, fy=preview_scale)
            if preview.ndim == 2:
                preview = cv2.cvtColor(preview, cv2.COLOR_GRAY2BGR)
            if found:
                scaled = display_corners * preview_scale
                cv2.drawChessboardCorners(preview, board_size, scaled, found)
                text = 'board OK'
                color = (0, 255, 0)
                if board_error is not None:
                    text += f'  reproj {board_error:.2f} px'
            else:
                text = 'no full chessboard'
                color = (0, 0, 255)
            cv2.putText(preview, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, color, 2)
            cv2.putText(preview, f'accepted {accepted}  FPS {smoothed_fps:.1f}',
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.putText(preview, 'move slowly; keep the board fixed; Q/ESC ends',
                        (10, preview.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (0, 255, 0), 1)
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
    finally:
        handle.close()
        camera.stop_acquisition()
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


def solve_pairs(pairs, method, min_samples):
    if len(pairs) < min_samples:
        raise ValueError(f'not enough synchronized samples: {len(pairs)} < {min_samples}')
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
    return matrix


def consistency(pairs, matrix):
    if not pairs:
        return 0.0, 0.0
    board_poses = [pair['lidar'] @ matrix @ pair['board'] for pair in pairs]
    reference = board_poses[0]
    translations = []
    rotations = []
    for pose in board_poses:
        delta = np.linalg.inv(reference) @ pose
        translations.append(float(np.linalg.norm(delta[:3, 3])))
        rotations.append(rotation_angle_deg(delta[:3, :3]))
    return (float(math.sqrt(float(np.mean(np.square(translations))))),
            float(math.sqrt(float(np.mean(np.square(rotations))))))


def solve(args):
    lidar_samples = read_lidar_poses(args.lidar_poses)
    observations = read_board_observations(args.board_data)
    if args.skip_initial_seconds > 0:
        start_time = lidar_samples[0][0] + args.skip_initial_seconds
        before = len(observations)
        observations = [item for item in observations if item[0] >= start_time]
        print(f'skipped {before - len(observations)} samples during the first '
              f'{args.skip_initial_seconds:g}s (mapper bootstrap)')
    pairs = []
    skipped_time = 0
    skipped_error = 0
    for timestamp, rvec, tvec, error in observations:
        if error > args.max_reprojection_error:
            skipped_error += 1
            continue
        lidar = interpolate_lidar_pose(lidar_samples, timestamp, args.time_tolerance)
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

    first_lidar = pairs[0]['lidar']
    relative_rotations = []
    relative_translations = []
    for pair in pairs[1:]:
        delta = np.linalg.inv(first_lidar) @ pair['lidar']
        relative_rotations.append(rotation_angle_deg(delta[:3, :3]))
        relative_translations.append(float(np.linalg.norm(delta[:3, 3])))
    if (relative_rotations and max(relative_rotations) < 5.0
            and relative_translations and max(relative_translations) < 0.05):
        raise ValueError('insufficient rigid motion; move the camera+LiDAR rig '
                         'with rotation and translation and retry')
    if relative_rotations and max(relative_rotations) < 10.0:
        print('WARNING: little rotation in the motion; hand-eye rotation may be weak.')

    keyframes = select_keyframes(pairs, args.keyframe_rotation_deg,
                                 args.keyframe_translation_m)
    if len(keyframes) < args.min_samples:
        print(f'only {len(keyframes)} keyframes; using all paired samples')
        keyframes = pairs
    if len(keyframes) > args.max_keyframes:
        step = int(math.ceil(len(keyframes) / args.max_keyframes))
        keyframes = keyframes[::step]
    print(f'keyframes: {len(keyframes)}')

    matrix = solve_pairs(keyframes, HAND_EYE_METHODS[args.method], args.min_samples)
    if not np.isfinite(matrix).all():
        raise ValueError('hand-eye solver produced a non-finite transform; add more '
                         'diverse motion and retry')
    translation_rms, rotation_rms = consistency(pairs, matrix)
    board_errors = [pair['error'] for pair in pairs]
    board_rms = float(math.sqrt(float(np.mean(np.square(board_errors)))))

    relative_translations = []
    relative_rotations = []
    for first, second in zip(keyframes, keyframes[1:]):
        delta = np.linalg.inv(first['lidar']) @ second['lidar']
        relative_translations.append(float(np.linalg.norm(delta[:3, 3])))
        relative_rotations.append(rotation_angle_deg(delta[:3, :3]))

    # Split-half check: a large disagreement means the motion is not diverse.
    split_translation = split_rotation = None
    if len(keyframes) >= 2 * args.min_samples:
        half = len(keyframes) // 2
        try:
            left = solve_pairs(keyframes[:half], HAND_EYE_METHODS[args.method], args.min_samples)
            right = solve_pairs(keyframes[half:], HAND_EYE_METHODS[args.method], args.min_samples)
            delta = np.linalg.inv(left) @ right
            split_translation = float(np.linalg.norm(delta[:3, 3]))
            split_rotation = rotation_angle_deg(delta[:3, :3])
        except (ValueError, cv2.error):
            pass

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
        'keyframes': int(len(keyframes)),
        'method': args.method,
        'time_tolerance_seconds': float(args.time_tolerance),
        'board_reprojection_rms_px': board_rms,
        'consistency_translation_rms_m': translation_rms,
        'consistency_rotation_rms_deg': rotation_rms,
        'relative_translation_span_m': float(max(relative_translations) if relative_translations else 0.0),
        'relative_rotation_span_deg': float(max(relative_rotations) if relative_rotations else 0.0),
        'split_translation_difference_m': float(split_translation if split_translation is not None else -1.0),
        'split_rotation_difference_deg': float(split_rotation if split_rotation is not None else -1.0),
        'note': ('X = T_lidar_cam, p_lidar = R * p_cam + t. The LiDAR poses come '
                 'from the incremental mapper in its map frame; the board is fixed. '
                 'For the project camera profile, use apply with the operating lidar pose.'),
    }
    cc.write_parameters(output, parameters)
    print(f'X = T_lidar_cam: translation {np.round(matrix[:3, 3], 5).tolist()}, '
          f'rotation {rotation_angle_deg(matrix[:3, :3]):.3f} deg')
    print(f'board reprojection RMS {board_rms:.3f} px')
    print(f'consistency: translation {translation_rms:.4f} m, rotation {rotation_rms:.3f} deg')
    print(f'keyframe motion: translation span {parameters["relative_translation_span_m"]:.3f} m, '
          f'rotation span {parameters["relative_rotation_span_deg"]:.1f} deg')
    if split_translation is not None:
        print(f'split-half difference: {split_translation:.4f} m, {split_rotation:.3f} deg')
    if translation_rms > 0.05 or rotation_rms > 2.0:
        print('WARNING: consistency is poor; add slower/more diverse motion and retry.')
    if parameters['relative_rotation_span_deg'] < 15.0:
        print('WARNING: little rotation in the motion; hand-eye rotation may be weak.')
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


def apply_result(args):
    if not args.yes:
        raise ValueError('apply overwrites the camera profile; pass --yes to confirm')
    matrix = read_lidar_extrinsics(args.input)
    if args.camera_rotate_180:
        # The runtime camera rotates every undistorted frame 180 deg about the
        # optical axis (camera_pipeline.yaml camera.rotate_180). The camera
        # frame becomes C_rot with p_rot = Rz(180) p_raw, so X_rot = X_raw Rz(180).
        matrix = matrix.copy()
        matrix[:3, :3] = matrix[:3, :3] @ euler_to_rotation(0.0, 0.0, 180.0)
    if len(args.lidar_map_pose) != 6:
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
    capture_parser.add_argument('--max-reprojection-error', type=float, default=3.0)
    capture_parser.add_argument('--gate-width', type=int, default=640,
                                help='low-resolution pre-check width before the '
                                     'full-resolution board detection; 0 disables it')
    capture_parser.add_argument('--min-interval', type=float, default=0.12)
    capture_parser.add_argument('--min-translation', type=float, default=0.02)
    capture_parser.add_argument('--min-rotation-deg', type=float, default=2.0)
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
    solve_parser.add_argument('--time-tolerance', type=float, default=0.10)
    solve_parser.add_argument('--min-samples', type=int, default=8)
    solve_parser.add_argument('--keyframe-rotation-deg', type=float, default=5.0)
    solve_parser.add_argument('--keyframe-translation-m', type=float, default=0.05)
    solve_parser.add_argument('--max-keyframes', type=int, default=120)
    solve_parser.add_argument('--method', choices=sorted(HAND_EYE_METHODS), default='park')
    solve_parser.add_argument('--max-reprojection-error', type=float, default=3.0)
    solve_parser.add_argument('--skip-initial-seconds', type=float, default=1.0,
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
