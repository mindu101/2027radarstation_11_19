#!/usr/bin/python3
# 来源：本工程用 OpenCV 投影生成棋盘测试图，核对内外参和 YAML 导入。
"""在临时目录生成标定板图像，验证命令行入口和 map 到相机的外参方向。"""
from pathlib import Path
import os
import subprocess
import tempfile

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
COMMAND = ROOT / 'scripts/camera_calibration.py'
CONFIG = ROOT / 'src/camera/calibration/config/laboratory.yaml'

import importlib.util
spec = importlib.util.spec_from_file_location('camera_calibration_tool', COMMAND)
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)


def check_vertical_plane():
    # 竖墙近正视，带亚像素误差。仅取首个正深度初值时会落在约 6.7 px 的局部极小值。
    world = np.float64([[3.79, .74, .49], [3.79, .74, .99],
                        [3.79, .34, .49], [3.79, .34, .99]])
    matrix = np.float64([[2344.918, 0., 685.596], [0., 2343.473, 569.489], [0., 0., 1.]])
    distortion = np.float64([-.053858, -.332939, .003428, -.005303, 0.])
    pixels = np.float64([[548.182, 774.632], [655.937, 463.579],
                         [782.327, 862.383], [879.032, 560.416]])
    r, t = tool.solve_extrinsic(world, pixels, matrix, distortion, planar=True)
    assert np.all(world @ cv2.Rodrigues(r)[0][2] + t[2, 0] > 0)
    residuals = cv2.projectPoints(world, r, t, matrix, distortion)[0].reshape(-1, 2) - pixels
    assert np.sqrt(np.mean(np.sum(residuals ** 2, axis=1))) < .3
    with np.testing.assert_raises(ValueError):
        tool.solve_extrinsic(world, np.zeros((4, 2)), matrix, distortion, planar=True)


def run():
    check_vertical_plane()
    with tempfile.TemporaryDirectory() as temporary:
        directory = Path(temporary)
        config = directory / 'settings.yaml'
        settings = yaml.safe_load(CONFIG.read_text())
        settings['intrinsics'].update(image_pattern='board-*.png', file='intrinsics.yaml',
                                      et3_file=str(directory / 'et3.yaml'))
        settings['extrinsics']['file'] = 'extrinsics.yaml'
        settings['profile'] = 'profile.yaml'
        config.write_text(yaml.safe_dump(settings))

        recent = []
        for index in range(95):
            image = directory / f'order-{index:03d}.png'
            image.touch()
            os.utime(image, ns=(index + 1, index + 1))
            recent.append(str(image))
        assert tool.newest_images(directory / 'order-*.png') == recent[-90:]

        et3 = directory / 'et3.yaml'
        et3.write_text('# custom comment\nlocalization:\n  mode: gicp\n\n'
                       '# =============================================================================\n'
                       '# [全局] test\n')
        tool.write_intrinsics_to_et3(et3, {
            'image_width': 640,
            'image_height': 480,
            'camera_matrix': np.eye(3),
            'distortion_coefficients': np.zeros((1, 5)),
        })
        et3_config = yaml.safe_load(et3.read_text())
        assert et3_config['localization']['mode'] == 'gicp'
        assert et3_config['camera_calibration']['image_width'] == 640
        assert '# custom comment' in et3.read_text()

        matrix = np.array([[800., 0., 320.], [0., 810., 240.], [0., 0., 1.]])
        # 实验室棋盘为 11x8 内角点，即 12x9 个方格。
        board = np.kron((np.indices((9, 12)).sum(axis=0) % 2).astype('uint8') * 255,
                        np.ones((50, 50), 'uint8'))
        corners = np.float32([[0, 0], [599, 0], [599, 449], [0, 449]])
        # 实际棋盘 12x9 格、单格 2cm，即 0.24m x 0.18m。
        world = np.float32([[0, 0, 0], [.24, 0, 0], [.24, .18, 0], [0, .18, 0]])
        for index in range(16):
            rotation = np.array([.27 * np.cos(index), .38 * np.sin(index), .03 * index])
            translation = np.array([-.10 + .02 * np.sin(index), -.08, .45 + .012 * index])
            pixels, _ = cv2.projectPoints(world, rotation, translation, matrix, None)
            transform = cv2.getPerspectiveTransform(corners, pixels.reshape(4, 2))
            image = cv2.warpPerspective(board, transform, (640, 480), borderValue=180)
            assert cv2.imwrite(str(directory / f'board-{index}.png'), image)

        # 采集预览的实时棋盘检测必须能画出与配置一致的完整棋盘角点。
        board_size = (settings['intrinsics']['board_columns'],
                      settings['intrinsics']['board_rows'])
        sample = cv2.imread(str(directory / 'board-0.png'))
        found, corners = tool.detect_board_corners(sample, board_size)
        assert found and len(corners) == board_size[0] * board_size[1]
        preview = cv2.resize(sample, None, fx=.5, fy=.5)
        preview = cv2.cvtColor(preview, cv2.COLOR_GRAY2BGR) if preview.ndim == 2 else preview
        tool.annotate_preview(sample, preview, board_size, found, corners)
        # 自动拍摄条件：必须有完整棋盘、未达目标张数、且超过最小间隔。
        assert not tool.should_auto_capture(False, 0, 90, 10., 0., 1.)
        assert tool.should_auto_capture(True, 0, 90, 10., 0., 1.)
        assert not tool.should_auto_capture(True, 3, 90, 10.5, 10., 1.)
        assert not tool.should_auto_capture(True, 89, 90, 10.5, 10., 1.)
        assert tool.should_auto_capture(True, 89, 90, 11.1, 10., 1.)
        assert not tool.should_auto_capture(True, 90, 90, 100., 0., 1.)

        def command(operation, check=True):
            return subprocess.run([str(COMMAND), operation, '--config', str(config)], check=check)
        command('intrinsics')
        storage = cv2.FileStorage(str(directory / 'intrinsics.yaml'), cv2.FILE_STORAGE_READ)
        fitted = storage.getNode('camera_matrix').mat()
        distortion = storage.getNode('distortion_coefficients').mat()
        storage.release()
        np.testing.assert_allclose(fitted.diagonal()[:2], matrix.diagonal()[:2], rtol=.04)

        world = np.float64([[0, 0, 0], [.2, 0, 0], [0, .2, 0], [.2, .2, 0],
                            [.1, .1, .1], [.15, .12, .04]])
        camera_rotation = np.array([.1, -.2, .06])
        camera_translation = np.array([-.05, -.1, 1.2])
        pixels, _ = cv2.projectPoints(world, camera_rotation, camera_translation, fitted, distortion)
        settings['extrinsics'].update(world_points_meters=world.tolist(),
                                      image_points_pixels=pixels.reshape(-1, 2).tolist())
        config.write_text(yaml.safe_dump(settings))
        command('extrinsics')
        # extrinsics 必须同步更新合并文件，否则相机流程仍在使用旧外参。
        path = directory / 'profile.yaml'
        assert path.is_file()
        storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
        np.testing.assert_allclose(storage.getNode('world_tvec').mat().ravel(), camera_translation)
        np.testing.assert_allclose(storage.getNode('world_rvec').mat().ravel(), camera_rotation)
        storage.release()
        command('import')
        storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
        np.testing.assert_allclose(storage.getNode('world_tvec').mat().ravel(), camera_translation)
        np.testing.assert_allclose(storage.getNode('world_rvec').mat().ravel(), camera_rotation)
        assert storage.getNode('transform_direction').string() == 'map_to_camera'
        assert storage.getNode('image_width').real() == 640
        storage.release()

        # 地面共面点是实验室常见情况；SQPNP 路径必须与真值一致。
        planar_world = np.float64([[0, 0, 0], [.3, 0, 0], [.3, .24, 0], [0, .24, 0],
                                   [.15, .12, 0], [.1, .2, 0], [.25, .05, 0], [.05, .1, 0]])
        planar_pixels, _ = cv2.projectPoints(planar_world, camera_rotation, camera_translation,
                                             fitted, distortion)
        settings['extrinsics'].update(
            world_points_meters=planar_world.tolist(),
            image_points_pixels=planar_pixels.reshape(-1, 2).tolist())
        config.write_text(yaml.safe_dump(settings))
        command('extrinsics')
        storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
        np.testing.assert_allclose(storage.getNode('world_tvec').mat().ravel(),
                                   camera_translation, atol=1e-6)
        np.testing.assert_allclose(storage.getNode('world_rvec').mat().ravel(),
                                   camera_rotation, atol=1e-6)
        storage.release()

        # 一个点故意偏 20 像素时，单点阈值必须拒绝，且不改写已有文件。
        settings['extrinsics']['image_points_pixels'][0][0] += 20.
        misclicked = np.asarray(settings['extrinsics']['image_points_pixels'])
        assert tool.suspect_clicks(planar_world, misclicked, fitted, distortion, 5.) == [1]
        config.write_text(yaml.safe_dump(settings))
        previous_planar = path.read_bytes()
        assert command('extrinsics', check=False).returncode != 0
        assert path.read_bytes() == previous_planar
        settings['extrinsics'].update(
            world_points_meters=world.tolist(),
            image_points_pixels=pixels.reshape(-1, 2).tolist())
        config.write_text(yaml.safe_dump(settings))
        command('import')

        previous = path.read_bytes()
        # T-DT 格式使用 dist_coeffs，且可能缺少图像尺寸。导入失败时保留已验证的配置。
        legacy_path = directory / 'tdt-intrinsics.yaml'
        legacy = cv2.FileStorage(str(legacy_path), cv2.FILE_STORAGE_WRITE)
        legacy.write('camera_matrix', fitted)
        legacy.write('dist_coeffs', distortion)
        legacy.release()
        settings['intrinsics']['file'] = legacy_path.name
        config.write_text(yaml.safe_dump(settings))
        assert command('import', check=False).returncode != 0
        assert path.read_bytes() == previous
        settings['intrinsics']['imported_image_size'] = [640, 480]
        config.write_text(yaml.safe_dump(settings))
        command('import')
        storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
        assert (storage.getNode('image_width').real(), storage.getNode('image_height').real()) == (640, 480)
        np.testing.assert_allclose(storage.getNode('camera_matrix').mat(), fitted)
        np.testing.assert_allclose(storage.getNode('distortion_coefficients').mat(), distortion)
        storage.release()
        previous = path.read_bytes()
        (directory / 'extrinsics.yaml').write_text('%YAML:1.0\n---\ninvalid: 1\n')
        assert command('import', check=False).returncode != 0
        assert path.read_bytes() == previous
        print('PASS: live chessboard overlay, intrinsic solve, planar/non-planar extrinsic, point-outlier rejection, YAML import and failed-import recovery')


if __name__ == '__main__':
    run()
