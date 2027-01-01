#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Offline test for the camera-LiDAR hand-eye calibration module.

No camera or ROS is needed: synthetic T_map_lidar and T_cam_board are generated
from a known X = T_lidar_cam and a fixed board pose, then the CSV solve and the
apply-to-camera-profile conversion are checked.
"""
import csv
import sys
import tempfile
from argparse import Namespace
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path
from threading import Event
from unittest.mock import Mock, patch

import cv2
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / 'scripts'))
import camera_lidar_calibration as cal  # noqa: E402
import station_config as station  # noqa: E402


def check_board_reacquisition():
    board_size = (11, 8)
    gray = np.zeros((1080, 1440), np.uint8)
    corners = np.zeros((88, 1, 2), np.float32)
    detector = cal.BoardDetector(board_size, gate_width=640, retry_interval=0.5)
    with patch.object(cal.cv2, 'findChessboardCornersSB', return_value=(False, None)) as gate, \
            patch.object(cal.cc, 'detect_board_corners') as full, \
            patch.object(cal.time, 'monotonic', return_value=10.0) as clock:
        full.side_effect = [(True, corners), (True, corners), (False, None),
                            (True, corners), (False, None), (True, corners)]
        # A pre-check miss can retain detection on successive valid frames.
        for _ in range(2):
            found, current = detector.detect(gray)
            assert found and current is corners
        assert full.call_args.args[0] is gray
        assert detector.detect(gray) == (False, None)
        clock.return_value = 10.2
        assert detector.detect(gray) == (False, None)
        assert full.call_count == 3
        clock.return_value = 10.5
        assert detector.detect(gray)[0]
        assert detector.detect(gray) == (False, None)
        # A positive pre-check can reacquire immediately during the retry delay.
        gate.return_value = (True, corners)
        assert detector.detect(gray)[0]
        gate.return_value = (False, None)
        strict = cal.BoardDetector(board_size, gate_width=640, retry_interval=0)
        assert strict.detect(gray) == (False, None)
        assert full.call_count == 6
    print('PASS: chessboard pre-check recovery and retry throttling')


def check_capture_with_slow_miss(directory):
    output = directory / 'capture.csv'
    args = cal.build_parser().parse_args([
        'capture', '--auto', '--output', str(output), '--max-samples', '1', '--min-samples', '1',
    ])
    frames = [np.full((1080, 1440), index, np.uint8) for index in range(1, 5)]
    camera = Mock()
    saw_miss = Event()
    release_miss = Event()
    detection_jobs = []
    detected_indices = []
    preview_indices = []
    corners = np.zeros((88, 1, 2), np.float32)

    class ObservedExecutor(ThreadPoolExecutor):
        def submit(self, *args, **kwargs):
            future = super().submit(*args, **kwargs)
            detection_jobs.append(future)
            return future

    def detect(frame, *_):
        index = int(frame[0, 0])
        detected_indices.append(index)
        if index == 1:
            saw_miss.set()
            assert release_miss.wait(timeout=5)
            return None, None
        assert index == 3
        return corners, (np.zeros((3, 1)), np.array([[0.0], [0.0], [1.0]]), 0.2)

    def show(_, image):
        preview_indices.append(int(image[-1, -1, 0]))
        if len(preview_indices) == 2:
            assert saw_miss.wait(timeout=5)
            assert not detection_jobs[0].done()
            release_miss.set()
            detection_jobs[0].result(timeout=5)

    def grab(*_, with_timestamp):
        assert with_timestamp
        if len(preview_indices) == 3:
            detection_jobs[1].result(timeout=5)
        index = len(preview_indices)
        return frames[index], 1000.0 + index / 10, 1010.0 + index / 10, 'aravis_system'

    with patch.object(cal.cc, 'open_camera_stream', return_value=(camera, None, 'Mono8', 1)), \
            patch.object(cal.cc, 'grab_latest', side_effect=grab), \
            patch.object(cal, 'detect_board_pose', side_effect=detect), \
            patch.object(cal, 'ThreadPoolExecutor', ObservedExecutor), \
            patch.multiple(cal.cv2, namedWindow=Mock(), resizeWindow=Mock(),
                           imshow=Mock(side_effect=show), waitKey=Mock(return_value=-1),
                           destroyAllWindows=Mock()):
        cal.capture(args)

    assert preview_indices[:3] == [1, 2, 3], preview_indices
    assert detected_indices == [1, 3], detected_indices
    with output.open(newline='') as handle:
        samples = list(csv.DictReader(handle))
    assert len(samples) == 1 and float(samples[0]['timestamp']) == 1000.2, samples
    assert float(samples[0]['host_dequeue_time']) == 1010.2, samples
    camera.stop_acquisition.assert_called_once()
    print('PASS: preview continues through a slow chessboard miss and records the source frame time')



def check_manual_capture(directory):
    output = directory / 'manual-capture.csv'
    args = cal.build_parser().parse_args([
        'capture', '--output', str(output), '--max-samples', '2', '--min-samples', '2',
    ])
    assert not args.auto
    camera = Mock()
    pool = Mock()
    set_mouse_callback = Mock()
    put_text = Mock(wraps=cal.cv2.putText)
    frames_read = 0
    submitted = {}
    corners = np.zeros((88, 1, 2), np.float32)
    rvec = np.zeros((3, 1))
    tvec = np.array([[0.0], [0.0], [1.0]])
    results = {4: (None, None), 8: (corners, (rvec, tvec, 4.0)),
               10: (corners, (rvec, tvec, 0.2)), 13: (corners, (rvec, tvec, 0.2))}

    def grab(*_, with_timestamp):
        nonlocal frames_read
        assert with_timestamp
        frames_read += 1
        assert frames_read <= 14, 'capture failed to stop after max-samples'
        # Return a pre-click buffered frame on the first attempt.
        t = 1000.20 if frames_read == 3 else 1000.0 + frames_read / 10
        for completed_at, index in ((6, 4), (9, 8), (11, 10), (14, 13)):
            if frames_read == completed_at:
                submitted[index].set_result(results[index])
        frame = np.full((1080, 1440), frames_read, np.uint8)
        return frame, t, 1000.005 + frames_read / 10, 'aravis_system'

    def submit(handler, frame, detector, *_):
        assert handler is cal.detect_board_pose
        assert detector.gate_width == 0  # manual capture always uses the original image
        index = int(frame[0, 0])
        assert index in results and index not in submitted, index
        submitted[index] = Future()
        return submitted[index]

    def wait_key(_):
        mouse_callback = set_mouse_callback.call_args.args[1]
        if frames_read == 1:
            mouse_callback(cal.cv2.EVENT_LBUTTONUP, 10, 100, 0, None)  # outside button
        if frames_read in (2, 5, 9, 12):
            # Preview image is 1280x960; the button is in the footer.
            mouse_callback(cal.cv2.EVENT_LBUTTONUP, 30, 980, 0, None)
            if frames_read == 2:
                mouse_callback(cal.cv2.EVENT_LBUTTONUP, 30, 980, 0, None)
        return ord(' ') if frames_read == 7 else -1

    pool.submit.side_effect = submit
    with patch.object(cal.cc, 'open_camera_stream', return_value=(camera, None, 'Mono8', 1)), \
            patch.object(cal.cc, 'grab_latest', side_effect=grab), \
            patch.object(cal.time, 'time', side_effect=lambda: 1000.01 + frames_read / 10), \
            patch.object(cal, 'ThreadPoolExecutor', return_value=pool), \
            patch.multiple(cal.cv2, namedWindow=Mock(), resizeWindow=Mock(), imshow=Mock(),
                           setMouseCallback=set_mouse_callback, waitKey=Mock(side_effect=wait_key),
                           putText=put_text, destroyAllWindows=Mock()):
        cal.capture(args)

    assert list(submitted) == [4, 8, 10, 13], submitted  # includes the two rejected attempts
    with output.open(newline='') as handle:
        samples = list(csv.DictReader(handle))
    assert [float(sample['timestamp']) for sample in samples] == [1001.0, 1001.3], samples
    assert [float(sample['host_dequeue_time']) for sample in samples] == [1001.005, 1001.305]
    status = {call.args[1] for call in put_text.call_args_list}
    for prefix in ('Sampling... hold still', 'Not saved: no full chessboard',
                   'Not saved: reprojection error', 'Saved #1', 'Saved #2'):
        assert any(text.startswith(prefix) for text in status), prefix
    camera.stop_acquisition.assert_called_once()
    print('PASS: manual capture uses one fresh frame per request and rejects invalid poses')


def check_live_lidar_capture(directory):
    output = directory / 'paired-capture.csv'
    pose_log = directory / 'live-poses.csv'
    args = cal.build_parser().parse_args([
        'capture', '--output', str(output), '--lidar-poses', str(pose_log), '--max-samples', '2',
    ])
    camera = Mock()
    pool = Mock()
    put_text = Mock(wraps=cal.cv2.putText)
    tick = 0
    wall = 1000.0
    arrivals = {1: '998.9,0,0,0,0,0,0,1\n999.99,0,0,0,0,0,0,1\n',
                4: '1000.10,0,0,0,0,0,0,1\n',
                5: '# jump,1000.23,0.40,5.2\n',
                7: '1000.35,0,0,0,0,0,0,1\n',
                20: '1001.13,0,0,0,0,0,0,1\n',
                22: '1001.23,0,0,0,0,0,0,1\n'}
    frame = np.zeros((1080, 1440), np.uint8)

    def grab(*_, with_timestamp):
        nonlocal tick, wall
        assert with_timestamp
        tick += 1
        assert tick <= 22, 'capture failed to stop after two synchronized samples'
        wall = 1000.0 + (tick - 1) * 0.06
        if tick in arrivals:
            with pose_log.open('a') as handle:
                handle.write(arrivals[tick])
        return frame, wall, wall, 'aravis_system'

    def submit(*_):
        assert tick in (2, 8, 21), tick  # a click during the rejected jump must not submit
        future = Future()
        future.set_result((np.zeros((88, 1, 2), np.float32),
                           (np.zeros((3, 1)), np.array([[0.0], [0.0], [1.0]]), 0.2)))
        return future

    pool.submit.side_effect = submit
    with patch.object(cal.cc, 'open_camera_stream', return_value=(camera, None, 'Mono8', 1)), \
            patch.object(cal.cc, 'grab_latest', side_effect=grab), \
            patch.object(cal.time, 'time', side_effect=lambda: wall + 0.001), \
            patch.object(cal.time, 'monotonic', side_effect=lambda: wall - 1000.0), \
            patch.object(cal, 'ThreadPoolExecutor', return_value=pool), \
            patch.multiple(cal.cv2, namedWindow=Mock(), resizeWindow=Mock(), imshow=Mock(),
                           setMouseCallback=Mock(), waitKey=Mock(side_effect=lambda _: (
                               ord(' ') if tick in (1, 5, 7, 20) else -1)),
                           putText=put_text, destroyAllWindows=Mock()):
        cal.capture(args)

    assert pool.submit.call_count == 3
    with output.open(newline='') as handle:
        samples = list(csv.DictReader(handle))
    assert [float(sample['timestamp']) for sample in samples] == [1000.06, 1001.20], samples
    assert len(cal.read_lidar_poses(pose_log)) == 6  # jump comments are not poses
    status = {call.args[1] for call in put_text.call_args_list}
    for prefix in ('Board OK - waiting for LiDAR pair', 'LiDAR: JUMP rejected (0.40 m / 5.2 deg)',
                   'LiDAR: tracking (recovered after jump)', 'LiDAR: no recent pose',
                   'Not saved: no synchronized LiDAR pose',
                   'Saved #1 (paired)', 'Saved #2 (paired)'):
        assert any(text.startswith(prefix) for text in status), prefix
    print('PASS: live capture reports jumps, blocks lost tracking, and only saves strict pairs')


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


def check_motion_filter_and_output_guard(solve_args, true_x):
    clean = solve_args.board_data.read_text()
    observed = clean.splitlines()
    bad = observed[9].split(',')
    bad[1] = str(float(bad[1]) + 0.85)
    observed[9] = ','.join(bad)
    solve_args.board_data.write_text('\n'.join(observed) + '\n')
    cal.solve(solve_args)
    solved, _ = cal.read_validated_hand_eye(solve_args.output)
    assert np.allclose(solved, true_x, atol=1e-6)

    # A changing board-to-map translation should fail even with matching rotation angles.
    rows = clean.splitlines()
    for index in range(1, len(rows)):
        fields = rows[index].split(',')
        fields[4] = str(float(fields[4]) + (1.0 if index % 2 else -1.0))
        rows[index] = ','.join(fields)
    solve_args.board_data.write_text('\n'.join(rows) + '\n')
    saved = solve_args.output.read_bytes()
    try:
        cal.solve(solve_args)
    except ValueError as error:
        assert 'consistent samples' in str(error) or 'quality check' in str(error), error
    else:
        raise AssertionError('inconsistent board motion accepted')
    assert solve_args.output.read_bytes() == saved
    print('PASS: reject low-reprojection pose outlier and keep existing result on bad data')


def check_strict_time_pairing():
    poses = [(10.0, np.eye(4)), (10.10, np.eye(4)), (10.40, np.eye(4))]
    assert cal.interpolate_lidar_pose(poses, 10.05, 0.1) is not None
    assert cal.interpolate_lidar_pose(poses, 10.10, 0.1) is poses[1][1]
    assert cal.interpolate_lidar_pose(poses, 10.15, 0.1) is None
    assert cal.interpolate_lidar_pose(poses, 9.95, 0.1) is None
    print('PASS: no extrapolation or interpolation across a LiDAR tracking gap')


def check_board_pnp():
    board = cal.board_object_points(11, 8, .02)
    matrix = np.float64([[2350., 0., 720.], [0., 2340., 540.], [0., 0., 1.]])
    distortion = np.float64([-.06, .12, .001, -.003, 0.])
    rotation = np.float64([.23, -.32, .02])
    translation = np.float64([-.08, -.06, 1.35])
    corners = cv2.projectPoints(board, rotation, translation, matrix, distortion)[0]
    rvec, tvec, rms = cal.solve_board_pose(board, corners, matrix, distortion)
    np.testing.assert_allclose(rvec.ravel(), rotation, atol=1e-5)
    np.testing.assert_allclose(tvec.ravel(), translation, atol=1e-5)
    assert rms < .001


def main():
    check_board_pnp()
    check_board_reacquisition()
    check_strict_time_pairing()
    rng = np.random.default_rng(7)
    true_x = random_pose(rng, 0.3, 0.8)   # T_lidar_cam
    true_z = random_pose(rng, 1.0, 0.8)   # T_map_board
    with tempfile.TemporaryDirectory() as temporary:
        directory = Path(temporary)
        check_capture_with_slow_miss(directory)
        check_manual_capture(directory)
        check_live_lidar_capture(directory)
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

        rebuilt = directory / 'rebuilt.yaml'
        cal.cc.write_parameters(rebuilt, cal.cc.read_extrinsics(rotated_extrinsics))
        restored, quality = cal.read_validated_hand_eye(rebuilt, profile=True)
        assert np.allclose(restored, true_x, atol=1e-6)
        assert set(quality) == set(cal.QUALITY_LIMITS)

        check_motion_filter_and_output_guard(solve_args, true_x)
        invalid = directory / 'data/lidar_extrinsics.yaml'
        cal.cc.write_parameters(invalid, {
            **quality,
            'consistency_translation_rms_m': 4.45,
            'transform_direction': 'lidar_from_camera',
            'lidar_matrix': true_x,
        })
        saved_profile = rotated_profile.read_bytes()
        apply_args.input = invalid
        for apply in (lambda: cal.apply_result(apply_args),
                      lambda: station.update_camera_profile([0] * 6, False, 0.02, 0.5)):
            with patch.object(station, 'CALIBRATION_DIR', directory):
                try:
                    apply()
                except ValueError as error:
                    assert 'quality check' in str(error), error
                else:
                    raise AssertionError('high-error extrinsics accepted')
        assert rotated_profile.read_bytes() == saved_profile
        print('PASS: keep quality through import and reject bad results during apply and startup sync')
    print('PASS: camera-LiDAR calibration module')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
