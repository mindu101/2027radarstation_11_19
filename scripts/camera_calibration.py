#!/usr/bin/python3
# 来源：内参流程与实时棋盘角点叠加参考 radar_station/calibration/camera_calibration.cpp，
# 外参参考 T-DT calibrate 的 EPnP，并加入实验室 YAML 导入。
"""海康实验室图像采集、内外参求解及 OpenCV YAML 一键导入。

采集窗口会实时检测棋盘：找到完整棋盘时在原图上画出角点圆圈和连接线，
并显示角点数量，方便确认当前姿态是否可用于内参求解。
"""
import argparse
import glob
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np
import yaml

PROJECT = Path(__file__).resolve().parents[1]
SOURCE = PROJECT / 'src/camera/calibration'
DEFAULT_SETTINGS = SOURCE / 'config/laboratory.yaml'
ET3_CONFIG = PROJECT / 'src/lidar/localization/config/et3.yaml'
HAND_EYE_QUALITY_LIMITS = {
    'consistency_translation_rms_m': 0.05,
    'consistency_rotation_rms_deg': 2.0,
    'split_translation_difference_m': 0.10,
    'split_rotation_difference_deg': 5.0,
}


def read_matrix(storage, names):
    for name in names:
        node = storage.getNode(name)
        if not node.empty():
            value = node.mat()
            if value is not None and np.isfinite(value).all():
                return np.asarray(value, dtype=np.float64)
            raise ValueError(f'{name} 含无效矩阵值')
    raise ValueError(f'文件缺少 {names[0]}')


def open_storage(path, mode):
    storage = cv2.FileStorage(str(path), mode)
    if not storage.isOpened():
        raise ValueError(f'无法打开 {path}')
    return storage


def read_intrinsics(path, imported_image_size=None):
    storage = open_storage(path, cv2.FILE_STORAGE_READ)
    try:
        matrix = read_matrix(storage, ['camera_matrix'])
        distortion = read_matrix(storage, ['distortion_coefficients', 'dist_coeffs'])
        if (matrix.shape != (3, 3) or min(matrix[0, 0], matrix[1, 1]) <= 0
                or not np.allclose(matrix[2], [0, 0, 1])):
            raise ValueError('camera_matrix 不是有效的针孔相机内参')
        if distortion.size not in (4, 5, 8, 12, 14) or 1 not in distortion.shape:
            raise ValueError('畸变系数需要 OpenCV 支持的行向量或列向量')
        result = {'camera_matrix': matrix, 'distortion_coefficients': distortion}
        for name in ('image_width', 'image_height'):
            node = storage.getNode(name)
            if not node.empty():
                size = node.real()
                if not np.isfinite(size) or size <= 0 or not size.is_integer():
                    raise ValueError(f'{name} 必须为正整数')
                result[name] = int(size)
        if ('image_width' in result) != ('image_height' in result):
            raise ValueError('内参文件中的宽和高必须成对出现')
        if 'image_width' not in result:
            valid_size = (isinstance(imported_image_size, list) and len(imported_image_size) == 2
                          and all(type(value) is int and value > 0 for value in imported_image_size))
            if not valid_size:
                raise ValueError('内参文件缺少分辨率，请在 intrinsics.imported_image_size 填写原标定的 [宽, 高]')
            result['image_width'], result['image_height'] = imported_image_size
        return result
    finally:
        storage.release()


def read_extrinsics(path):
    storage = open_storage(path, cv2.FILE_STORAGE_READ)
    try:
        direction = storage.getNode('transform_direction')
        if not direction.empty() and direction.string() != 'map_to_camera':
            raise ValueError('外参方向应为 map_to_camera')
        result = {}
        for name in ('world_rvec', 'world_tvec'):
            vector = read_matrix(storage, [name])
            if vector.shape not in ((3, 1), (1, 3)):
                raise ValueError(f'{name} 需要三个分量')
            result[name] = vector.reshape(3, 1)
        result['transform_direction'] = 'map_to_camera'
        source = storage.getNode('source')
        if source.isString():
            result['source'] = source.string()
        if result.get('source') == 'lidar_hand_eye':
            # Preserve the quality decision when regenerating a runtime profile.
            for name in HAND_EYE_QUALITY_LIMITS:
                node = storage.getNode(name)
                if node.isInt() or node.isReal():
                    result[name] = node.real()
            for name in ('lidar_rvec', 'lidar_tvec'):
                if not storage.getNode(name).empty():
                    result[name] = read_matrix(storage, [name])
            note = storage.getNode('note')
            if note.isString():
                result['note'] = note.string()
        return result
    finally:
        storage.release()


def write_parameters(path, parameters):
    # 在同一目录写完全部字段再替换，标定失败时保留上次可用的结果。
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, suffix='.yaml', delete=False) as pending:
        temporary_path = Path(pending.name)
    try:
        storage = open_storage(temporary_path, cv2.FILE_STORAGE_WRITE)
        try:
            for name, value in parameters.items():
                storage.write(name, value)
        finally:
            storage.release()
        temporary_path.replace(path)
    finally:
        temporary_path.unlink(missing_ok=True)


def newest_images(pattern, maximum_views=90):
    image_paths = [Path(path) for path in glob.glob(str(pattern))]
    image_paths.sort(key=lambda path: (path.stat().st_mtime_ns, str(path)))
    return [str(path) for path in image_paths[-maximum_views:]]


def write_intrinsics_to_et3(path, intrinsics):
    text = path.read_text(encoding='utf-8')
    parameters = {
        'image_width': int(intrinsics['image_width']),
        'image_height': int(intrinsics['image_height']),
        'camera_matrix': np.asarray(intrinsics['camera_matrix']).tolist(),
        'distortion_coefficients': np.asarray(
            intrinsics['distortion_coefficients']).reshape(-1).tolist(),
    }
    block = '# 相机内参由 scripts/camera_calibration.py intrinsics 自动更新。\n'
    block += yaml.safe_dump({'camera_calibration': parameters}, allow_unicode=True,
                            sort_keys=False)
    pattern = re.compile(
        r'(?:# 相机内参由 scripts/camera_calibration\.py intrinsics 自动更新。\n)?'
        r'^camera_calibration:\n(?:^[ \t]+.*\n)*', re.MULTILINE)
    if pattern.search(text):
        updated = pattern.sub(block, text, count=1)
    else:
        marker = '# =============================================================================\n# [全局]'
        if marker not in text:
            raise ValueError(f'{path} 缺少全局配置段标记')
        updated = text.replace(marker, block + '\n' + marker, 1)
    yaml.safe_load(updated)
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                     suffix='.yaml', delete=False) as pending:
        temporary_path = Path(pending.name)
        pending.write(updated)
    try:
        os.chmod(temporary_path, path.stat().st_mode & 0o777)
        temporary_path.replace(path)
    finally:
        temporary_path.unlink(missing_ok=True)


def calibrate_intrinsics(settings, directory):
    maximum_views = int(settings.get('maximum_views', 90))
    if maximum_views <= 0:
        raise ValueError('intrinsics.maximum_views 必须为正整数')
    image_paths = newest_images(directory / settings['image_pattern'], maximum_views)
    if not image_paths:
        raise ValueError('没有找到棋盘格照片，请检查 image_pattern')
    print(f'使用最新 {len(image_paths)} 张棋盘格照片求解内参')
    build_directory = PROJECT / 'build/camera_calibration'
    subprocess.run(['cmake', '-S', str(SOURCE), '-B', str(build_directory)], check=True)
    subprocess.run(['cmake', '--build', str(build_directory)], check=True)
    destination = directory / settings['file']
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as temporary:
        job_path = Path(temporary) / 'job.yaml'
        job = {key: settings[key] for key in ('board_columns', 'board_rows',
                                              'square_size_meters', 'minimum_views')}
        job['images'] = image_paths
        write_parameters(job_path, job)
        result = Path(temporary) / 'result.yaml'
        subprocess.run([str(build_directory / 'intrinsic_solver'), str(job_path), str(result)],
                       check=True)
        intrinsics = read_intrinsics(result)
        result.replace(destination)
    et3_path = Path(settings.get('et3_file', ET3_CONFIG))
    if not et3_path.is_absolute():
        et3_path = directory / et3_path
    write_intrinsics_to_et3(et3_path, intrinsics)
    print(f'已将内参写入全局配置 {et3_path}')
    return destination


def selected_pixels(image, count, max_width, world_points=None):
    """按世界点顺序点击像素，并提供一个跟随鼠标的放大窗口，方便精确对点。"""
    scale = min(1.0, max_width / image.shape[1])
    preview = cv2.resize(image, None, fx=scale, fy=scale)
    if preview.ndim == 2:
        preview = cv2.cvtColor(preview, cv2.COLOR_GRAY2BGR)
    points = []
    cursor = [preview.shape[1] // 2, preview.shape[0] // 2]
    window = 'Lab reference points'
    roi_window = 'ROI (4x)'

    def image_coordinates(preview_x, preview_y):
        # 像素坐标始终换算回原始分辨率，点击和放大都使用同一套坐标。
        return (preview_x * image.shape[1] / preview.shape[1],
                preview_y * image.shape[0] / preview.shape[0])

    def click(event, x, y, flags, data):
        if event == cv2.EVENT_MOUSEMOVE:
            cursor[:] = [x, y]
        elif event == cv2.EVENT_LBUTTONDOWN and len(points) < count:
            points.append(image_coordinates(x, y))
        elif event == cv2.EVENT_RBUTTONDOWN and points:
            points.pop()

    def draw_roi():
        x, y = image_coordinates(*cursor)
        half = 60
        left = int(max(0, min(image.shape[1] - 2 * half, x - half)))
        top = int(max(0, min(image.shape[0] - 2 * half, y - half)))
        roi = image[top:top + 2 * half, left:left + 2 * half]
        if roi.size == 0:
            return
        magnified = cv2.resize(roi, (480, 480), interpolation=cv2.INTER_NEAREST)
        center = (240, 240)
        cv2.line(magnified, (center[0] - 30, center[1]), (center[0] + 30, center[1]),
                 (0, 0, 255), 1)
        cv2.line(magnified, (center[0], center[1] - 30), (center[0], center[1] + 30),
                 (0, 0, 255), 1)
        cv2.putText(magnified, f'pixel ({x:.1f}, {y:.1f})', (8, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        cv2.imshow(roi_window, magnified)

    # WINDOW_NORMAL 允许自由缩放窗口；之前的 AUTOSIZE 窗口不能调整大小。
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window, preview.shape[1], preview.shape[0])
    cv2.namedWindow(roi_window, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(roi_window, 480, 480)
    cv2.setMouseCallback(window, click)
    try:
        while True:
            canvas = preview.copy()
            for index, (x, y) in enumerate(points, start=1):
                center = (round(x * preview.shape[1] / image.shape[1]),
                          round(y * preview.shape[0] / image.shape[0]))
                cv2.circle(canvas, center, 4, (0, 255, 0), -1)
                cv2.putText(canvas, str(index), (center[0] + 5, center[1] - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            # 顶部提示当前应该点第几个点，以及它对应的 map 坐标。
            if len(points) < count:
                prompt = f'Next point {len(points) + 1}/{count}'
                if world_points is not None and len(world_points) > len(points):
                    wx, wy, wz = world_points[len(points)]
                    prompt += f': map ({wx:.3f}, {wy:.3f}, {wz:.3f}) m'
            else:
                prompt = f'All {count} points selected: Enter = confirm, Backspace = undo'
            cv2.putText(canvas, prompt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.62, (0, 255, 255), 2)
            # 刚点击的点：显示像素坐标和它对应的世界坐标，方便核对顺序。
            if points:
                u, v = points[-1]
                last = f'Last click #{len(points)}: pixel ({u:.1f}, {v:.1f})'
                if world_points is not None and len(world_points) >= len(points):
                    wx, wy, wz = world_points[len(points) - 1]
                    last += f' -> map ({wx:.3f}, {wy:.3f}, {wz:.3f})'
                cv2.putText(canvas, last, (10, 56), cv2.FONT_HERSHEY_SIMPLEX,
                            0.55, (0, 255, 0), 2)
            u, v = image_coordinates(*cursor)
            cv2.putText(canvas, f'cursor pixel ({u:.1f}, {v:.1f})',
                        (10, canvas.shape[0] - 36), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (255, 255, 0), 2)
            cv2.putText(canvas,
                        'Left click add | Right click / Backspace undo | Enter confirm | Q cancel',
                        (10, canvas.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (200, 200, 200), 2)
            draw_roi()
            cv2.imshow(window, canvas)
            key = cv2.waitKey(25) & 255
            if key in (10, 13) and len(points) == count:
                return points
            if key in (8, 127) and points:
                points.pop()
            # 只响应显式取消键；不再用 WND_PROP_VISIBLE 判断，某些桌面环境下点击后
            # 该属性会短暂变为不可见，导致预览窗口被误关闭。
            if key in (27, ord('q'), ord('Q')):
                raise ValueError('已取消选点')
    finally:
        cv2.destroyAllWindows()


def solve_extrinsic(world_points, image_points, matrix, distortion, planar):
    """从多个 PnP 初值中选择全点重投影 RMS 最小的正深度解。"""
    world = np.ascontiguousarray(world_points, dtype=np.float64).reshape(-1, 3)
    pixels = np.ascontiguousarray(image_points, dtype=np.float64).reshape(-1, 2)
    if (len(world) < 4 or len(world) != len(pixels)
            or not np.isfinite(world).all() or not np.isfinite(pixels).all()
            or np.linalg.matrix_rank(pixels - pixels.mean(axis=0)) < 2):
        raise ValueError('PnP 需要至少四组有效对应点，图像点不能共线')
    origin = world.mean(axis=0)
    centered = world - origin
    if np.linalg.matrix_rank(centered) < 2:
        raise ValueError('PnP 参考点不能共线')

    # IPPE 的两组解均要检查。显式变换到以标记中心为原点的平面坐标，
    # 避免把实验室竖墙 (x 为常量) 当作 z=0 的地面。
    basis = np.eye(3)
    if planar:
        basis = np.linalg.svd(centered, full_matrices=False)[2]
        basis[2] = np.cross(basis[0], basis[1])
    local = np.ascontiguousarray(centered @ basis.T)
    methods = [getattr(cv2, 'SOLVEPNP_SQPNP', None),
               cv2.SOLVEPNP_IPPE if planar else cv2.SOLVEPNP_EPNP,
               cv2.SOLVEPNP_ITERATIVE]
    best = None
    for flag in methods:
        if flag is None:
            continue
        try:
            _, rotations, translations, _ = cv2.solvePnPGeneric(
                local, pixels, matrix, distortion, flags=flag)
        except cv2.error:
            continue
        for rvec, tvec in zip(rotations, translations):
            if not (np.isfinite(rvec).all() and np.isfinite(tvec).all()):
                continue
            try:
                rvec, tvec = cv2.solvePnPRefineLM(
                    local, pixels, matrix, distortion, rvec, tvec)
                rotation = cv2.Rodrigues(rvec)[0] @ basis
                translation = tvec.reshape(3, 1) - rotation @ origin[:, None]
                if not np.all(world @ rotation[2] + translation[2, 0] > 0):
                    continue
                rotation = cv2.Rodrigues(rotation)[0]
                projected = cv2.projectPoints(world, rotation, translation, matrix, distortion)[0]
            except cv2.error:
                continue
            cost = np.sum((projected.reshape(-1, 2) - pixels) ** 2)
            if np.isfinite(cost) and (best is None or cost < best[0]):
                best = cost, rotation, translation
    if best is None:
        raise ValueError('外参求解失败：未找到所有参考点均在相机前方的有效解')
    return best[1], best[2]


def suspect_clicks(world, pixels, matrix, distortion, threshold):
    """参考 EGA 的 RANSAC 做误点诊断。内点解不用于绕过全点验收。"""
    if len(world) < 6 or not np.isfinite(threshold) or threshold <= 0:
        return []
    try:
        solved, _, _, inliers = cv2.solvePnPRansac(
            world, pixels, matrix, distortion, iterationsCount=200,
            reprojectionError=threshold, confidence=0.999, flags=cv2.SOLVEPNP_EPNP)
    except cv2.error:
        return []
    if not solved or inliers is None or len(inliers) < max(5, 0.7 * len(world)):
        return []
    return (np.setdiff1d(np.arange(len(world)), inliers.ravel()) + 1).tolist()


def calibrate_extrinsics(settings, directory, intrinsics, max_width, profile_path=None):
    world_points = np.asarray(settings['world_points_meters'], dtype=np.float64)
    if (world_points.ndim != 2 or world_points.shape[1] != 3 or len(world_points) < 4
            or not np.isfinite(world_points).all()
            or np.linalg.matrix_rank(world_points - world_points.mean(axis=0)) < 2):
        raise ValueError('extrinsics.world_points_meters 至少需要 4 个不共线的 map 坐标 [x, y, z]（米），顺序与点击顺序一致')
    planar = np.linalg.matrix_rank(world_points - world_points.mean(axis=0)) < 3
    if planar:
        print('提示：所有参考点共面。建议至少有一个不同高度的点，外参会更稳定。', flush=True)
    pixels = settings['image_points_pixels']
    if not pixels:
        image = cv2.imread(str(directory / settings['reference_image']))
        if image is None:
            raise ValueError('无法读取实验室参考图像；先运行 capture，在预览窗口按 R 保存参考图')
        if 'image_width' in intrinsics and image.shape[:2] != (
                intrinsics['image_height'], intrinsics['image_width']):
            raise ValueError('参考图像与内参分辨率不同')
        pixels = selected_pixels(image, len(world_points), max_width, world_points)
    image_points = np.asarray(pixels, dtype=np.float64)
    if image_points.shape != (len(world_points), 2) or not np.isfinite(image_points).all():
        raise ValueError('每个参考点都需要对应原图上的一个像素坐标')
    matrix = intrinsics['camera_matrix']
    distortion = intrinsics['distortion_coefficients']
    # 约定与 T-DT 一致：相机点 = R * map 点 + t，平移单位与参考点一致。
    rotation, translation = solve_extrinsic(world_points, image_points, matrix, distortion, planar)
    camera_points = world_points @ cv2.Rodrigues(rotation)[0].T + translation.reshape(1, 3)
    projected, _ = cv2.projectPoints(world_points, rotation, translation, matrix, distortion)
    residuals = projected.reshape(-1, 2) - image_points
    point_errors = np.sqrt(np.sum(residuals ** 2, axis=1))
    error_pixels = float(np.sqrt(np.mean(point_errors ** 2)))
    maximum_error = float(settings['max_reprojection_error_pixels'])
    maximum_point_error = float(settings.get('max_point_reprojection_error_pixels', 5.0))
    print('逐点重投影误差（像素）：', flush=True)
    for index, error in enumerate(point_errors, start=1):
        print(f'  point {index}: {error:.3f}', flush=True)
    if not (np.isfinite(error_pixels) and 0 <= error_pixels <= maximum_error
            and np.isfinite(maximum_point_error) and point_errors.max() <= maximum_point_error
            and np.all(camera_points[:, 2] > 0)):
        suspects = suspect_clicks(world_points, image_points, matrix, distortion, maximum_point_error)
        hint = f' RANSAC 建议复核第 {suspects} 个点（从 1 开始）。' if suspects else ''
        raise ValueError(
            f'外参未通过检查：RMS {error_pixels:.3f} px，最大单点 {point_errors.max():.3f} px；'
            f'阈值 RMS {maximum_error:.1f} px、单点 {maximum_point_error:.1f} px。'
            '请检查选点顺序、参考图像分辨率或是否有误点。' + hint)
    parameters = {'world_rvec': rotation, 'world_tvec': translation,
                  'transform_direction': 'map_to_camera',
                  'reprojection_error_pixels': error_pixels,
                  'max_point_reprojection_error_pixels': float(point_errors.max())}
    destination = directory / settings['file']
    write_parameters(destination, parameters)
    print(f'外参重投影误差 RMS {error_pixels:.3f} 像素，最大单点 {point_errors.max():.3f} 像素')
    # 外参一改，相机流程读取的合并文件也必须同步；避免只跑了 extrinsics 而流程仍在用旧外参。
    if profile_path is not None:
        write_parameters(profile_path, {**intrinsics, **parameters})
        print(f'已同步更新合并标定文件 {profile_path}')
    return destination


# 与 radar_station/calibration/camera_calibration.cpp 相同的棋盘检测参数。
BOARD_DETECTION_FLAGS = (cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_FAST_CHECK
                         | cv2.CALIB_CB_NORMALIZE_IMAGE)
CORNER_SUBPIX_CRITERIA = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.0001)


def detect_board_corners(frame, board_size):
    """返回 (是否找到完整棋盘, 角点)。frame 可以是灰度或 BGR。"""
    gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, board_size, BOARD_DETECTION_FLAGS)
    if found:
        # 与参考程序一致：亚像素细化后再画圆和连线。
        cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), CORNER_SUBPIX_CRITERIA)
    return found, corners


def annotate_preview(frame, preview, board_size, found, corners, fps=None,
                     auto_progress=None):
    """在缩放后的预览图上画棋盘角点圆圈、连接线和状态文字。"""
    if found:
        scale = np.array([preview.shape[1] / frame.shape[1],
                          preview.shape[0] / frame.shape[0]], dtype=np.float32)
        cv2.drawChessboardCorners(preview, board_size, corners * scale, found)
    columns, rows = board_size
    if found:
        status = f'{columns}x{rows} corners: {len(corners)}'
        color = (0, 255, 0)
    else:
        status = f'{columns}x{rows}: no full chessboard'
        color = (0, 0, 255)
    cv2.putText(preview, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
    if fps is not None:
        fps_text = f'FPS {fps:.1f}'
        size, _ = cv2.getTextSize(fps_text, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
        cv2.putText(preview, fps_text, (preview.shape[1] - size[0] - 10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    if auto_progress is not None:
        cv2.putText(preview, auto_progress, (10, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 255, 255), 2)
    cv2.putText(preview, 'SPACE save | R reference | Q quit',
                (10, preview.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)


def should_auto_capture(found, saved_count, target_count, now, last_capture_time,
                        delay_seconds):
    """参考 radar_station 的自动采集条件：找到完整棋盘且距上次拍摄超过最小间隔。"""
    return found and saved_count < target_count and now - last_capture_time >= delay_seconds


def open_camera_stream(settings):
    """按 capture 配置打开唯一的海康相机并返回相机、数据流、像素格式和超时。"""
    import gi
    gi.require_version('Aravis', '0.8')
    from gi.repository import Aravis
    serial_number = str(settings['serial_number'])
    Aravis.update_device_list()
    devices = []
    for index in range(Aravis.get_n_devices()):
        vendor = (Aravis.get_device_vendor(index) or '').lower()
        if 'hik' not in vendor:
            continue
        if serial_number and serial_number != Aravis.get_device_serial_nbr(index):
            continue
        devices.append(Aravis.get_device_id(index))
    if len(devices) != 1:
        raise ValueError(f'匹配到 {len(devices)} 台海康相机，请检查连接和 serial_number')
    camera = Aravis.Camera.new(devices[0])
    pixel_format = settings['pixel_format']
    if pixel_format not in ('Mono8', 'BayerRG8'):
        raise ValueError('pixel_format 仅支持 Mono8 和 BayerRG8')
    camera.set_pixel_format_from_string(pixel_format)
    camera.set_acquisition_mode(Aravis.AcquisitionMode.CONTINUOUS)
    camera.set_string('TriggerMode', 'Off')
    if settings['exposure_microseconds'] is not None:
        exposure = float(settings['exposure_microseconds'])
        if exposure < 0:
            # 负数表示自动曝光；相机原 55.9ms 手动曝光会把帧率限制在约 18 FPS。
            camera.set_exposure_time_auto(Aravis.Auto.CONTINUOUS)
        else:
            camera.set_exposure_time_auto(Aravis.Auto.OFF)
            camera.set_exposure_time(exposure)
    if settings['frame_rate_hz'] is not None:
        camera.set_frame_rate(float(settings['frame_rate_hz']))
    timeout_microseconds = round(float(settings['frame_timeout_seconds']) * 1_000_000)
    if timeout_microseconds <= 0:
        raise ValueError('frame_timeout_seconds 必须大于零')
    stream = camera.create_stream(None, None)
    for _ in range(8):
        stream.push_buffer(Aravis.Buffer.new_allocate(camera.get_payload()))
    return camera, stream, pixel_format, timeout_microseconds


def grab_latest(stream, timeout_microseconds, *, with_timestamp=False):
    """等待一帧并丢弃积压，返回最新的原始图像数组。"""
    from gi.repository import Aravis
    buffer = stream.timeout_pop_buffer(timeout_microseconds)
    if buffer is None:
        raise ValueError('采集超时，请检查相机输出')
    while True:
        newer = stream.try_pop_buffer()
        if newer is None:
            break
        stream.push_buffer(buffer)
        buffer = newer
    try:
        if buffer.get_status() != Aravis.BufferStatus.SUCCESS:
            raise ValueError(f'图像传输失败 {buffer.get_status()}')
        if with_timestamp:
            received_at = time.time()
            buffer_time = buffer.get_system_timestamp() * 1e-9
            if buffer_time > 0 and abs(received_at - buffer_time) <= 5.0:
                timestamp, source = buffer_time, 'aravis_system'
            else:
                timestamp, source = received_at, 'host_dequeue'
        width = buffer.get_image_width()
        height = buffer.get_image_height()
        padding, _ = buffer.get_image_padding()
        stride = width + padding
        rows = np.frombuffer(bytes(buffer.get_image_data()), dtype=np.uint8,
                             count=height * stride).reshape(height, stride)
        image = rows[:, :width].copy()
        return (image, timestamp, received_at, source) if with_timestamp else image
    finally:
        stream.push_buffer(buffer)


def capture_reference(settings, destination):
    """采集一张外参参考图：用于之后在参考图上点击实验室参考点。"""
    camera, stream, pixel_format, timeout_microseconds = open_camera_stream(settings)
    destination.parent.mkdir(parents=True, exist_ok=True)
    print('调整相机视野，让实验室参考点清晰可见；空格或回车保存参考图，Q 取消。', flush=True)
    window = 'Reference image'
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    camera.start_acquisition()
    try:
        while True:
            frame = grab_latest(stream, timeout_microseconds)
            if pixel_format == 'BayerRG8':
                frame = cv2.cvtColor(frame, cv2.COLOR_BayerRGGB2BGR)
            preview_scale = min(1.0, settings['preview_max_width_pixels'] / frame.shape[1])
            preview = cv2.resize(frame, None, fx=preview_scale, fy=preview_scale)
            if preview.ndim == 2:
                preview = cv2.cvtColor(preview, cv2.COLOR_GRAY2BGR)
            cv2.imshow(window, preview)
            key = cv2.waitKey(1) & 255
            if key in (ord(' '), 10, 13):
                if not cv2.imwrite(str(destination), frame):
                    raise ValueError(f'图像写入失败 {destination}')
                print(destination, flush=True)
                return destination
            if key in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                raise ValueError('已取消参考图采集')
    finally:
        camera.stop_acquisition()
        cv2.destroyAllWindows()


def calibration_status(settings, directory, config_path):
    """列出内外参文件和参考点状态，并给出下一步命令。"""
    intrinsic_path = directory / settings['intrinsics']['file']
    extrinsic_settings = settings['extrinsics']
    extrinsic_path = directory / extrinsic_settings['file']
    reference_path = directory / extrinsic_settings['reference_image']
    profile_path = directory / settings['profile']
    world_points = extrinsic_settings.get('world_points_meters') or []
    image_points = extrinsic_settings.get('image_points_pixels') or []

    def state(path):
        return '已生成' if path.is_file() else '缺失'
    print(f'配置文件: {config_path.resolve()}')
    print(f'内参文件: {intrinsic_path.resolve()} ({state(intrinsic_path)})')
    print(f'外参参考图: {reference_path.resolve()} ({state(reference_path)})')
    print(f'世界参考点: {len(world_points)} 个（extrinsics.world_points_meters，单位米）')
    print(f'图像参考点: {len(image_points)} 个（留空则在参考图上点击）')
    print(f'外参文件: {extrinsic_path.resolve()} ({state(extrinsic_path)})')
    print(f'合并文件: {profile_path.resolve()} ({state(profile_path)})')
    if not intrinsic_path.is_file():
        print('下一步: ./scripts/camera_calibration.py capture 然后 intrinsics')
    elif not reference_path.is_file() and not image_points:
        print('下一步: ./scripts/camera_calibration.py reference 保存外参参考图')
    elif len(world_points) < 4:
        print('下一步: 编辑 laboratory.yaml 的 extrinsics.world_points_meters，'
              '按点击顺序填写至少 4 个 map 坐标 [x, y, z]，单位米')
    elif not extrinsic_path.is_file():
        print('下一步: ./scripts/camera_calibration.py extrinsics')
    else:
        print('外参已生成；重新运行 extrinsics 会自动同步合并文件。')


def capture_images(settings, intrinsics, directory, reference_path):
    camera, stream, pixel_format, timeout_microseconds = open_camera_stream(settings)
    destination = directory / settings['image_directory']
    destination.mkdir(parents=True, exist_ok=True)
    # 棋盘尺寸来自内参配置；缺少配置时只显示原始画面，不影响采集和保存。
    board_columns = int(intrinsics.get('board_columns', 0))
    board_rows = int(intrinsics.get('board_rows', 0))
    detect_board = board_columns >= 3 and board_rows >= 3
    board_size = (board_columns, board_rows)
    if detect_board:
        print(f'实时检测 {board_columns}x{board_rows} 棋盘：绿色圆圈与连线表示已找到完整棋盘。',
              flush=True)
    auto_capture = bool(settings.get('auto_capture_enabled', True))
    auto_capture_target = int(settings.get('auto_capture_target_views', 90))
    auto_capture_delay = float(settings.get('auto_capture_delay_seconds', 1.0))
    if auto_capture_target < 0 or auto_capture_delay < 0:
        raise ValueError('auto_capture_target_views 和 auto_capture_delay_seconds 必须非负')
    if auto_capture:
        print(f'自动拍摄：检测到完整棋盘后每 {auto_capture_delay:g}s 保存一张，'
              f'目标 {auto_capture_target} 张。', flush=True)
    print('空格手动保存棋盘图像，R 保存实验室参考图，Q 退出。', flush=True)
    # WINDOW_NORMAL 允许自由拖动/缩放窗口；默认 AUTOSIZE 窗口无法调整大小。
    window = 'Hikrobot calibration'
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    window_initialized = False
    # 检测与预览使用相同的高分辨率；未找到棋盘时先用小图快速门限判断，
    # 只有门限命中后才做全宽检测，兼顾角点精度和空画面时的预览流畅度。
    detection_width = int(settings.get('detection_max_width_pixels', 0))
    if detection_width <= 0:
        detection_width = 1 << 30  # 0/负数表示使用相机原始分辨率
    gate_width = int(settings.get('detection_gate_width_pixels', 640))
    if gate_width <= 0:
        gate_width = 640
    idle_interval = max(1, int(settings.get('idle_detection_interval_frames', 2)))
    detection_frame_index = 0
    last_found = False
    saved_auto = 0
    last_auto_capture_time = float('-inf')
    previous_frame_time = None
    smoothed_fps = 0.0
    next_fps_report = 0.0
    camera.start_acquisition()
    try:
        while True:
            frame = grab_latest(stream, timeout_microseconds)
            width = frame.shape[1]
            if pixel_format == 'BayerRG8':
                frame = cv2.cvtColor(frame, cv2.COLOR_BayerRGGB2BGR)
            detection_scale = min(1.0, detection_width / width)
            detection_frame = (cv2.resize(frame, None, fx=detection_scale, fy=detection_scale)
                               if detection_scale < 1.0 else frame)
            preview_scale = min(1.0, settings['preview_max_width_pixels'] / width)
            preview = cv2.resize(frame, None, fx=preview_scale, fy=preview_scale)
            if preview.ndim == 2:
                preview = cv2.cvtColor(preview, cv2.COLOR_GRAY2BGR)
            # 预览帧率：指数平滑，显示在右上角并每 2 秒打印一次，方便确认窗口是否流畅。
            frame_time = time.monotonic()
            if previous_frame_time is not None:
                instant_fps = 1.0 / max(frame_time - previous_frame_time, 1e-6)
                smoothed_fps = (instant_fps if smoothed_fps == 0.0
                                else 0.9 * smoothed_fps + 0.1 * instant_fps)
            previous_frame_time = frame_time
            # 找到棋盘后逐帧做全宽检测；未找到时每隔 idle_interval 帧做一次小图门限，
            # 门限命中后再回到全宽检测，避免空画面时每帧 90ms 的全图搜索。
            detection_frame_index += 1
            found, corners = False, None
            if detect_board:
                if last_found:
                    found, corners = detect_board_corners(detection_frame, board_size)
                elif detection_frame_index % idle_interval == 0:
                    gate_scale = min(1.0, gate_width / width)
                    gate_frame = (cv2.resize(frame, None, fx=gate_scale, fy=gate_scale)
                                  if gate_scale < 1.0 else frame)
                    gate_found, _ = detect_board_corners(gate_frame, board_size)
                    if gate_found:
                        found, corners = detect_board_corners(detection_frame, board_size)
                last_found = found

            # 检测到完整棋盘后自动保存，间隔和数量与 radar_station 的自动采集一致。
            if should_auto_capture(found, saved_auto, auto_capture_target, frame_time,
                                   last_auto_capture_time, auto_capture_delay):
                auto_path = destination / f'{time.time_ns()}.png'
                if not cv2.imwrite(str(auto_path), frame):
                    raise ValueError(f'图像写入失败 {auto_path}')
                saved_auto += 1
                last_auto_capture_time = frame_time
                print(f'自动拍摄 {saved_auto}/{auto_capture_target}: {auto_path}', flush=True)
                if saved_auto >= auto_capture_target:
                    print(f'已完成 {auto_capture_target} 张完整棋盘图像，'
                          '运行 intrinsics 子命令求解内参。', flush=True)
                    break

            if detect_board:
                progress = (f'AUTO {saved_auto}/{auto_capture_target}'
                            if auto_capture else None)
                annotate_preview(detection_frame, preview, board_size, found, corners,
                                 smoothed_fps, progress)
            if frame_time >= next_fps_report:
                print(f'预览 FPS: {smoothed_fps:.1f}', flush=True)
                next_fps_report = frame_time + 2.0
            if not window_initialized:
                cv2.resizeWindow(window, preview.shape[1], preview.shape[0])
                window_initialized = True
            cv2.imshow(window, preview)
            key = cv2.waitKey(1) & 255
            if key in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in (ord(' '), ord('r'), ord('R')):
                path = reference_path if key in (ord('r'), ord('R')) else destination / f'{time.time_ns()}.png'
                path.parent.mkdir(parents=True, exist_ok=True)
                if not cv2.imwrite(str(path), frame):
                    raise ValueError(f'图像写入失败 {path}')
                if key == ord(' ') and not found:
                    print(f'{path}（警告：当前帧未检测到完整棋盘）', flush=True)
                else:
                    print(path, flush=True)
    finally:
        camera.stop_acquisition()
        cv2.destroyAllWindows()
    return destination


def main():
    workflow = """
命令：
  capture     采集棋盘图；检测到完整棋盘自动拍 90 张（capture 参数）
  reference   采集外参参考图（按空格/回车保存，Q 取消）
  intrinsics  用棋盘图求解内参，生成 intrinsics.file
  extrinsics  在参考图上点击实验室参考点，求解外参并同步更新合并文件
  import      合并已有的内参/外参文件，生成 profile
  status      查看当前标定文件状态和下一步命令

外参标定最小流程：
  1. ./scripts/camera_calibration.py reference
  2. 编辑 laboratory.yaml 的 extrinsics.world_points_meters（map 坐标，米）
  3. ./scripts/camera_calibration.py extrinsics
"""
    parser = argparse.ArgumentParser(
        description=__doc__ + workflow,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command',
                        choices=['capture', 'reference', 'intrinsics', 'extrinsics',
                                 'import', 'status'])
    parser.add_argument('--config', type=Path, default=DEFAULT_SETTINGS)
    args = parser.parse_args()
    config_path = args.config.resolve()
    directory = config_path.parent
    settings = yaml.safe_load(config_path.read_text())
    parameter_paths = [directory / settings['intrinsics']['file'],
                       directory / settings['extrinsics']['file'],
                       directory / settings['profile'], config_path]
    if len({path.resolve() for path in parameter_paths}) != len(parameter_paths):
        raise ValueError('配置、内参、外参和合并文件必须使用不同路径')
    if args.command == 'status':
        calibration_status(settings, directory, config_path)
        return
    if args.command == 'reference':
        result = capture_reference(settings['capture'],
                                   directory / settings['extrinsics']['reference_image'])
        print(result.resolve())
        return
    if args.command == 'capture':
        result = capture_images(settings['capture'], settings['intrinsics'], directory,
                                directory / settings['extrinsics']['reference_image'])
    elif args.command == 'intrinsics':
        result = calibrate_intrinsics(settings['intrinsics'], directory)
    else:
        intrinsic_path = directory / settings['intrinsics']['file']
        if not intrinsic_path.is_file():
            raise ValueError(f'缺少内参文件 {intrinsic_path}；先运行 '
                             './scripts/camera_calibration.py intrinsics')
        intrinsics = read_intrinsics(intrinsic_path,
                                     settings['intrinsics'].get('imported_image_size'))
        if args.command == 'extrinsics':
            world_points = settings['extrinsics'].get('world_points_meters') or []
            if len(world_points) < 4:
                raise ValueError(
                    f'请在 {config_path} 的 extrinsics.world_points_meters 填写至少 4 个 '
                    'map 坐标 [x, y, z]（米），顺序与点击顺序一致')
            result = calibrate_extrinsics(settings['extrinsics'], directory, intrinsics,
                                          settings['capture']['preview_max_width_pixels'],
                                          directory / settings['profile'])
        else:
            extrinsic_path = directory / settings['extrinsics']['file']
            result = directory / settings['profile']
            extrinsics = read_extrinsics(extrinsic_path)
            write_parameters(result, {**intrinsics, **extrinsics})
    print(result.resolve())

if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, RuntimeError, KeyError, cv2.error,
            subprocess.CalledProcessError, yaml.YAMLError) as error:
        sys.exit(str(error))
