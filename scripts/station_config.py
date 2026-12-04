#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Sync the current fixed-station pose into the GICP prior and camera profile.

Called by start.sh after the LiDAR pipeline has aligned and before the host
camera pipeline starts. It:

  1. reads T_map_lidar from scripts/station_pose.py output (JSON);
  2. updates et3.yaml localization.gicp_initial_translation / gicp_initial_rpy_deg so the
     next startup aligns quickly (no manual YAML editing);
  3. recomputes the project's fixed map->camera profile from the hand-eye X
     stored in data/lidar_extrinsics.yaml (or recovered from the current
     profile) and the current station pose.

Small changes are skipped to avoid rewriting/backing up files every start.
"""
import argparse
import json
import math
import os
import re
import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / 'scripts'))
import camera_lidar_calibration as cal  # noqa: E402

RADAR_YAML = PROJECT / 'src/lidar/localization/config/et3.yaml'
CAMERA_YAML = PROJECT / 'src/camera/pipeline/config/camera_pipeline.yaml'
CALIBRATION_DIR = PROJECT / 'src/camera/calibration'
STATE_DIR = PROJECT / '.logs/station'


def quaternion_to_euler(qx, qy, qz, qw):
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-9:
        raise ValueError('invalid quaternion')
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    rotation = np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])
    pitch = math.asin(max(-1.0, min(1.0, -rotation[2, 0])))
    roll = math.atan2(rotation[2, 1], rotation[2, 2])
    yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def read_pose(args):
    text = Path(args.pose_file).read_text(encoding='utf-8') if args.pose_file else args.pose_json
    if not text:
        raise ValueError('pass --pose-file or --pose-json')
    for line in text.splitlines():
        line = line.strip()
        if not line.startswith('{'):
            continue
        data = json.loads(line)
        return (float(data['x']), float(data['y']), float(data['z']),
                *quaternion_to_euler(float(data['qx']), float(data['qy']),
                                     float(data['qz']), float(data['qw'])))
    raise ValueError('no JSON pose line found')


def read_rotate_180():
    storage = cv2.FileStorage(str(CAMERA_YAML), cv2.FILE_STORAGE_READ)
    try:
        camera = storage.getNode('camera')
        return (camera.getNode('source').string() == 'ros2' and
                camera.getNode('rotate_180').real() != 0)
    finally:
        storage.release()


def read_initial_guess():
    text = RADAR_YAML.read_text(encoding='utf-8')
    translation = re.search(r'^\s*gicp_initial_translation:\s*\[([^\]]*)\]',
                            text, re.MULTILINE)
    rpy = re.search(r'^\s*gicp_initial_rpy_deg:\s*\[([^\]]*)\]', text, re.MULTILINE)
    try:
        translation_values = [float(value) for value in translation.group(1).split(',')]
        rpy_values = [float(value) for value in rpy.group(1).split(',')]
    except (AttributeError, ValueError):
        return None, None
    return translation_values, rpy_values


def update_initial_guess(x, y, z, roll, pitch, yaw, threshold_translation,
                         threshold_rotation):
    text = RADAR_YAML.read_text(encoding='utf-8')
    current_translation, current_rpy = read_initial_guess()
    if current_translation is not None and current_rpy is not None:
        translation_delta = float(np.linalg.norm(
            np.array([x, y, z]) - np.array(current_translation)))
        current_rotation = cal.euler_to_rotation(*current_rpy)
        measured_rotation = cal.euler_to_rotation(roll, pitch, yaw)
        rotation_delta = cal.rotation_angle_deg(current_rotation.T @ measured_rotation)
        if (translation_delta <= threshold_translation and
                rotation_delta <= threshold_rotation):
            print('et3.yaml: initial guess already up to date (%.4f m, %.3f deg)'
                  % (translation_delta, rotation_delta))
            return False

    STATE_DIR.mkdir(parents=True, exist_ok=True)
    backup = STATE_DIR / ('et3.yaml.%s' % datetime.now().strftime('%Y%m%d_%H%M%S'))
    backup.write_text(text, encoding='utf-8')

    def replace_translation(match):
        return match.group(1) + '[%.5f, %.5f, %.5f]' % (x, y, z)

    def replace_rpy(match):
        return match.group(1) + '[%.5f, %.5f, %.5f]' % (roll, pitch, yaw)

    text, translation_count = re.subn(
        r'^(\s*gicp_initial_translation:\s*)\[[^\]]*\]', replace_translation,
        text, count=1, flags=re.MULTILINE)
    text, rpy_count = re.subn(
        r'^(\s*gicp_initial_rpy_deg:\s*)\[[^\]]*\]', replace_rpy,
        text, count=1, flags=re.MULTILINE)
    if translation_count != 1 or rpy_count != 1:
        raise ValueError('et3.yaml is missing gicp_initial_translation/rpy_deg')
    temporary = RADAR_YAML.with_suffix('.yaml.tmp')
    temporary.write_text(text, encoding='utf-8')
    os.replace(temporary, RADAR_YAML)
    print('et3.yaml: initial guess -> t [%.5f, %.5f, %.5f] rpy [%.5f, %.5f, %.5f]'
          % (x, y, z, roll, pitch, yaw))
    print('et3.yaml backup: %s' % backup)
    return True


def current_world():
    path = CALIBRATION_DIR / 'data/extrinsics.yaml'
    if not path.is_file():
        return None
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        return None
    try:
        rvec = storage.getNode('world_rvec').mat()
        tvec = storage.getNode('world_tvec').mat()
        if rvec is None or tvec is None:
            return None
        return cal.pose_from_rvec_tvec(rvec, tvec)
    finally:
        storage.release()


def raw_lidar_extrinsics():
    """Return (X_raw, input_path). input_path is None when a temp file is needed."""
    solved = CALIBRATION_DIR / 'data/lidar_extrinsics.yaml'
    if solved.is_file():
        return cal.read_lidar_extrinsics(solved), solved

    profile = CALIBRATION_DIR / 'data/extrinsics.yaml'
    if not profile.is_file():
        raise ValueError('no lidar_extrinsics.yaml and no camera profile')
    storage = cv2.FileStorage(str(profile), cv2.FILE_STORAGE_READ)
    try:
        note = storage.getNode('note').string() if not storage.getNode('note').empty() else ''
    finally:
        storage.release()
    matrix = cal.read_lidar_extrinsics(profile)
    if 'camera_rotate_180=1' in note:
        # The current profile stores X_rot = X_raw * Rz(180); recover X_raw.
        rotate = np.eye(4)
        rotate[:3, :3] = cal.euler_to_rotation(0.0, 0.0, 180.0)
        matrix = matrix @ rotate
    return matrix, None


def update_camera_profile(pose, rotate_180, threshold_translation, threshold_rotation):
    x, y, z, roll, pitch, yaw = pose
    X_raw, input_path = raw_lidar_extrinsics()
    X_runtime = X_raw
    if rotate_180:
        rotate = np.eye(4)
        rotate[:3, :3] = cal.euler_to_rotation(0.0, 0.0, 180.0)
        X_runtime = X_raw @ rotate
    map_lidar = np.eye(4)
    map_lidar[:3, :3] = cal.euler_to_rotation(roll, pitch, yaw)
    map_lidar[:3, 3] = (x, y, z)
    new_world = np.linalg.inv(map_lidar @ X_runtime)

    current = current_world()
    if current is not None:
        delta = np.linalg.inv(current) @ new_world
        translation_delta = float(np.linalg.norm(delta[:3, 3]))
        rotation_delta = cal.rotation_angle_deg(delta[:3, :3])
        if (translation_delta <= threshold_translation and
                rotation_delta <= threshold_rotation):
            print('camera profile: already up to date (%.4f m, %.3f deg)'
                  % (translation_delta, rotation_delta))
            return False

    if input_path is None:
        STATE_DIR.mkdir(parents=True, exist_ok=True)
        input_path = STATE_DIR / ('lidar_raw_%s.yaml' % datetime.now().strftime('%Y%m%d_%H%M%S'))
        storage = cv2.FileStorage(str(input_path), cv2.FILE_STORAGE_WRITE)
        storage.write('transform_direction', 'lidar_from_camera')
        storage.write('lidar_matrix', X_raw)
        storage.release()

    args = argparse.Namespace(
        input=input_path,
        extrinsics=CALIBRATION_DIR / 'data/extrinsics.yaml',
        profile=CALIBRATION_DIR / 'data/laboratory.yaml',
        intrinsics=CALIBRATION_DIR / 'data/intrinsics.yaml',
        lidar_map_pose=[x, y, z, roll, pitch, yaw],
        yes=True,
        camera_rotate_180=rotate_180,
    )
    cal.apply_result(args)
    print('camera profile: updated for current station pose')
    return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--pose-file', type=Path, default=None)
    parser.add_argument('--pose-json', default=None)
    parser.add_argument('--threshold-translation', type=float, default=0.02)
    parser.add_argument('--threshold-rotation-deg', type=float, default=0.5)
    parser.add_argument('--skip-camera', action='store_true')
    args = parser.parse_args()
    try:
        pose = read_pose(args)
        rotate_180 = read_rotate_180()
        print('station pose: t [%.5f, %.5f, %.5f] rpy [%.5f, %.5f, %.5f] rotate_180=%d'
              % (*pose, 1 if rotate_180 else 0))
        update_initial_guess(*pose, args.threshold_translation,
                             args.threshold_rotation_deg)
        if not args.skip_camera:
            update_camera_profile(pose, rotate_180, args.threshold_translation,
                                  args.threshold_rotation_deg)
        return 0
    except (ValueError, OSError, RuntimeError, KeyError, cv2.error) as error:
        print('station sync failed: %s' % error, file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
