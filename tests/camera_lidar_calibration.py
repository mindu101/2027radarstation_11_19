#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Offline test for the camera-LiDAR hand-eye calibration module.

No camera or ROS is needed: synthetic T_map_lidar and T_cam_board are generated
from a known X = T_lidar_cam and a fixed board pose, then the CSV solve and the
apply-to-camera-profile conversion are checked.
"""
import sys
import tempfile
from argparse import Namespace
from pathlib import Path

import cv2
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / 'scripts'))
import camera_lidar_calibration as cal  # noqa: E402


def random_pose(rng, translation_scale=1.0, rotation_scale=1.0):
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    matrix = np.eye(4)
    matrix[:3, :3] = cv2.Rodrigues(axis * rng.uniform(-rotation_scale, rotation_scale))[0]
    matrix[:3, 3] = rng.uniform(-translation_scale, translation_scale, 3)
    return matrix


def write_csvs(directory, true_x, true_z, count=40):
    rng = np.random.default_rng(11)
    lidar_path = directory / 'lidar.csv'
    board_path = directory / 'board.csv'
    poses = [random_pose(rng) for _ in range(count)]
    with open(lidar_path, 'w', encoding='utf-8') as handle:
        handle.write('# wall_time,x,y,z,qx,qy,qz,qw\n')
        for index, pose in enumerate(poses):
            quaternion = cal.matrix_to_quat(pose)
            values = list(pose[:3, 3]) + list(quaternion)
            handle.write('%.9f,%s\n' % (1000.0 + index * 0.1,
                                        ','.join('%.12g' % value for value in values)))
    with open(board_path, 'w', encoding='utf-8') as handle:
        handle.write('timestamp,rvec_x,rvec_y,rvec_z,tvec_x,tvec_y,tvec_z,reproj_error_px\n')
        for index, pose in enumerate(poses):
            # T_map_lidar * X * T_cam_board = T_map_board
            board = np.linalg.inv(true_x) @ np.linalg.inv(pose) @ true_z
            rvec, tvec = cal.matrix_to_rvec_tvec(board)
            values = list(rvec.reshape(3)) + list(tvec.reshape(3))
            handle.write('%.9f,%s,0.3\n' % (1000.0 + index * 0.1,
                                            ','.join('%.12g' % value for value in values)))
    return lidar_path, board_path


def main():
    rng = np.random.default_rng(7)
    true_x = random_pose(rng, 0.3, 0.8)   # T_lidar_cam
    true_z = random_pose(rng, 1.0, 0.8)   # T_map_board
    with tempfile.TemporaryDirectory() as temporary:
        directory = Path(temporary)
        lidar_path, board_path = write_csvs(directory, true_x, true_z)
        output = directory / 'lidar_extrinsics.yaml'
        solve_args = Namespace(
            lidar_poses=lidar_path, board_data=board_path,
            max_reprojection_error=3.0, time_tolerance=0.1, min_samples=6,
            keyframe_rotation_deg=3.0, keyframe_translation_m=0.03,
            max_keyframes=120, method='park', skip_initial_seconds=0.0,
            output=output)
        cal.solve(solve_args)
        solved = cal.read_lidar_extrinsics(output)
        translation_error = float(np.linalg.norm(solved[:3, 3] - true_x[:3, 3]))
        rotation_error = cal.rotation_angle_deg(solved[:3, :3].T @ true_x[:3, :3])
        assert translation_error < 1e-5, translation_error
        assert rotation_error < 1e-4, rotation_error
        print('PASS: hand-eye solve (t %.2e m, r %.2e deg)'
              % (translation_error, rotation_error))

        extrinsics = directory / 'extrinsics.yaml'
        profile = directory / 'laboratory.yaml'
        apply_args = Namespace(
            input=output, extrinsics=extrinsics, profile=profile,
            intrinsics=cal.DEFAULT_INTRINSICS,
            lidar_map_pose=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0], yes=True,
            camera_rotate_180=False)
        cal.apply_result(apply_args)
        storage = cv2.FileStorage(str(extrinsics), cv2.FILE_STORAGE_READ)
        rvec = storage.getNode('world_rvec').mat()
        tvec = storage.getNode('world_tvec').mat()
        storage.release()
        camera_map = cal.pose_from_rvec_tvec(rvec, tvec)
        expected = np.linalg.inv(true_x)
        translation_error = float(np.linalg.norm(camera_map[:3, 3] - expected[:3, 3]))
        rotation_error = cal.rotation_angle_deg(camera_map[:3, :3].T @ expected[:3, :3])
        assert translation_error < 1e-5, translation_error
        assert rotation_error < 1e-4, rotation_error
        assert profile.is_file()
        print('PASS: apply map->camera profile (t %.2e m, r %.2e deg)'
              % (translation_error, rotation_error))

        rotated_extrinsics = directory / 'extrinsics-rotated.yaml'
        rotated_profile = directory / 'laboratory-rotated.yaml'
        apply_args = Namespace(
            input=output, extrinsics=rotated_extrinsics, profile=rotated_profile,
            intrinsics=cal.DEFAULT_INTRINSICS,
            lidar_map_pose=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0], yes=True,
            camera_rotate_180=True)
        cal.apply_result(apply_args)
        storage = cv2.FileStorage(str(rotated_extrinsics), cv2.FILE_STORAGE_READ)
        rvec = storage.getNode('world_rvec').mat()
        tvec = storage.getNode('world_tvec').mat()
        storage.release()
        camera_map = cal.pose_from_rvec_tvec(rvec, tvec)
        rotate_180 = np.eye(4)
        rotate_180[:3, :3] = cal.euler_to_rotation(0, 0, 180)
        expected = np.linalg.inv(true_x @ rotate_180)
        translation_error = float(np.linalg.norm(camera_map[:3, 3] - expected[:3, 3]))
        rotation_error = cal.rotation_angle_deg(camera_map[:3, :3].T @ expected[:3, :3])
        assert translation_error < 1e-5, translation_error
        assert rotation_error < 1e-4, rotation_error
        print('PASS: apply rotate-180 camera convention (t %.2e m, r %.2e deg)'
              % (translation_error, rotation_error))
    print('PASS: camera-LiDAR calibration module')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
