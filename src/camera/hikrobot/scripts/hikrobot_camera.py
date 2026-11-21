#!/usr/bin/env python3
# 来源：海康 MVS 的 General/GrabImage 示例；本项目适配 ROS 1 图像、标定消息与断线重连。
import ctypes
import math
from contextlib import ExitStack
from pathlib import Path
import time

import MvCameraControl_class as sdk
import numpy as np
import rospy
import tf.transformations as transforms
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image


class CalibrationLoader(yaml.SafeLoader):
    """只识别标定文件中需要的 OpenCV 矩阵标签。"""


def read_matrix(loader, node):
    fields = loader.construct_mapping(node, deep=True)
    matrix = np.array(fields['data'], dtype=float).reshape(fields['rows'], fields['cols'])
    if not np.all(np.isfinite(matrix)):
        raise ValueError('标定矩阵含非有限值')
    return matrix


CalibrationLoader.add_constructor('tag:yaml.org,2002:opencv-matrix', read_matrix)


def load_calibration(path, imported_image_size=None):
    text = path.read_text()
    if text.startswith('%YAML:1.0'):
        text = text.split('\n', 1)[1]
    profile = yaml.load(text, Loader=CalibrationLoader)
    matrix = profile['camera_matrix']
    if (matrix.shape != (3, 3) or min(matrix[0, 0], matrix[1, 1]) <= 0
            or not np.allclose(matrix[2], [0, 0, 1])):
        raise ValueError('内参矩阵无效')
    coefficient_key = 'distortion_coefficients' if 'distortion_coefficients' in profile else 'dist_coeffs'
    distortion = profile[coefficient_key].ravel().tolist()
    if len(distortion) not in (4, 5, 8):
        raise ValueError('CameraInfo 只支持本接口定义的 4、5 或 8 项畸变模型')
    information = CameraInfo()
    information.distortion_model = 'rational_polynomial' if len(distortion) == 8 else 'plumb_bob'
    information.D = distortion
    information.K = matrix.ravel().tolist()
    information.R = np.eye(3).ravel().tolist()
    information.P = np.column_stack([matrix, np.zeros(3)]).ravel().tolist()
    # 宽高属于标定时的像素系，不应由当前采集的分辨率推测。
    if 'image_width' in profile or 'image_height' in profile:
        calibration_size = [profile['image_width'], profile['image_height']]
    else:
        calibration_size = imported_image_size
    if not (isinstance(calibration_size, list) and len(calibration_size) == 2
            and all(type(value) is int and value > 0 for value in calibration_size)):
        raise ValueError('缺少标定分辨率，请设置 intrinsics.imported_image_size 为原标定的 [宽, 高]')
    information.width, information.height = calibration_size
    if 'world_rvec' not in profile and 'world_tvec' not in profile:
        return information, None
    if profile.get('transform_direction') != 'map_to_camera':
        raise ValueError('标定方向必须为 map_to_camera')
    # solvePnP 保存 map 到相机的变换；TF 的 child 位姿要表达在 parent(map) 中，故取逆。
    rotation_vector = profile['world_rvec'].reshape(3)
    angle = np.linalg.norm(rotation_vector)
    pose = transforms.rotation_matrix(angle, rotation_vector) if angle else np.eye(4)
    pose[:3, 3] = profile['world_tvec'].reshape(3)
    return information, np.linalg.inv(pose)


def publish_pose(broadcaster, pose, parent, child, stamp):
    transform = TransformStamped()
    transform.header.stamp = stamp
    transform.header.frame_id = parent
    transform.child_frame_id = child
    translation = transform.transform.translation
    translation.x, translation.y, translation.z = pose[:3, 3]
    rotation = transform.transform.rotation
    rotation.x, rotation.y, rotation.z, rotation.w = transforms.quaternion_from_matrix(pose)
    broadcaster.sendTransform(transform)


def check_result(code, operation):
    if code != 0:
        raise RuntimeError(f'{operation} 失败，MVS 错误 0x{code & 0xffffffff:08x}')


def device_text(value):
    return bytes(value).split(b'\0', 1)[0].decode('utf-8', 'replace')


def open_camera(resources, settings):
    devices = sdk.MV_CC_DEVICE_INFO_LIST()
    check_result(sdk.MvCamera.MV_CC_EnumDevices(sdk.MV_USB_DEVICE, devices), '枚举 USB 相机')
    matches = []
    for index in range(devices.nDeviceNum):
        device = devices.pDeviceInfo[index].contents
        details = device.SpecialInfo.stUsb3VInfo
        if 'hik' not in device_text(details.chManufacturerName).lower():
            continue
        serial_number = device_text(details.chSerialNumber)
        if not settings['serial_number'] or serial_number == str(settings['serial_number']):
            matches.append(device)
    if len(matches) != 1:
        raise RuntimeError(f'匹配到 {len(matches)} 台海康 USB 相机，请检查设备和 serial_number')
    camera = sdk.MvCamera()
    check_result(camera.MV_CC_CreateHandle(matches[0]), '创建相机句柄')
    resources.callback(camera.MV_CC_DestroyHandle)
    check_result(camera.MV_CC_OpenDevice(), '打开相机')
    resources.callback(camera.MV_CC_CloseDevice)
    for key, value in [('TriggerMode', 'Off'), ('AcquisitionMode', 'Continuous'),
                       ('PixelFormat', settings['pixel_format'])]:
        check_result(camera.MV_CC_SetEnumValueByString(key, value), key)
    if settings['exposure_microseconds'] is not None:
        check_result(camera.MV_CC_SetEnumValueByString('ExposureAuto', 'Off'), 'ExposureAuto')
        check_result(camera.MV_CC_SetFloatValue('ExposureTime', settings['exposure_microseconds']), '设置曝光')
    if settings['frame_rate_hz'] is not None:
        check_result(camera.MV_CC_SetBoolValue('AcquisitionFrameRateEnable', True), '启用帧率设置')
        check_result(camera.MV_CC_SetFloatValue('AcquisitionFrameRate', settings['frame_rate_hz']), '设置帧率')
    check_result(camera.MV_CC_StartGrabbing(), '开始采集')
    resources.callback(camera.MV_CC_StopGrabbing)
    return camera


def read_image(camera, timeout_ms, optical_frame):
    frame = sdk.MV_FRAME_OUT()
    check_result(camera.MV_CC_GetImageBuffer(frame, timeout_ms), '读取图像')
    try:
        metadata = frame.stFrameInfo
        image = Image()
        # 设备时钟未和 ROS 同步，使用该帧返回时的 ROS 时间，图像和内参共用此时间戳。
        image.header.stamp = rospy.Time.now()
        image.header.frame_id = optical_frame
        image.width, image.height = metadata.nWidth, metadata.nHeight
        encodings = {sdk.PixelType_Gvsp_Mono8: 'mono8', sdk.PixelType_Gvsp_BayerRG8: 'bayer_rggb8'}
        image.encoding = encodings.get(metadata.enPixelType, '')
        if not image.encoding or metadata.nFrameLen != image.width * image.height:
            raise RuntimeError('不支持的像素格式或载荷长度')
        image.step = image.width
        image.data = ctypes.string_at(frame.pBufAddr, metadata.nFrameLen)
        return image
    finally:
        check_result(camera.MV_CC_FreeImageBuffer(frame), '归还图像缓冲区')


def main():
    rospy.init_node('camera')
    config_path = Path(rospy.get_param('~config'))
    settings = yaml.safe_load(config_path.read_text())
    capture = settings['capture']
    timeout = float(capture['frame_timeout_seconds'])
    retry_delay = float(capture['reconnect_delay_seconds'])
    if not all(math.isfinite(value) and value > 0 for value in (timeout, retry_delay)):
        raise ValueError('相机超时和重连间隔必须为正数')
    timeout_ms = max(1, round(timeout * 1000))
    optical_frame = capture['optical_frame']
    image_publisher = rospy.Publisher('~image_raw', Image, queue_size=1)
    info_publisher = rospy.Publisher('~camera_info', CameraInfo, queue_size=1)
    broadcaster = tf2_ros.StaticTransformBroadcaster()
    information, pose = None, None
    profile_path = config_path.parent / settings['profile']
    if not profile_path.is_file():
        profile_path = config_path.parent / settings['intrinsics']['file']
    if profile_path.is_file():
        try:
            imported_image_size = settings['intrinsics'].get('imported_image_size')
            information, pose = load_calibration(profile_path, imported_image_size)
        except (KeyError, ValueError, TypeError, OSError, yaml.YAMLError) as error:
            rospy.logerr('无法使用标定文件 %s，按未标定状态发布：%s', profile_path, error)
    else:
        rospy.logwarn('尚无相机内参，按未标定状态发布')
    check_result(sdk.MvCamera.MV_CC_Initialize(), '初始化 MVS')
    try:
        while not rospy.is_shutdown():
            try:
                with ExitStack() as resources:
                    camera = open_camera(resources, capture)
                    pose_sent = False
                    while not rospy.is_shutdown():
                        image = read_image(camera, timeout_ms, optical_frame)
                        if information and (image.width, image.height) == (information.width, information.height):
                            metadata = information
                            if pose is not None and not pose_sent:
                                publish_pose(broadcaster, pose, capture['world_frame'], optical_frame, image.header.stamp)
                                pose_sent = True
                        else:
                            metadata = CameraInfo(width=image.width, height=image.height)
                            if information:
                                rospy.logwarn_throttle(5, '标定分辨率与实际图像不符，发布未标定 CameraInfo')
                        metadata.header = image.header
                        image_publisher.publish(image)
                        info_publisher.publish(metadata)
            except RuntimeError as error:
                rospy.logwarn_throttle(5, '相机连接中断，稍后重试：%s', error)
                time.sleep(retry_delay)
    finally:
        sdk.MvCamera.MV_CC_Finalize()


if __name__ == '__main__':
    main()
