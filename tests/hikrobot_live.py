#!/usr/bin/env python3
# 来源：本项目的实机验收，按 ROS sensor_msgs 契约核对海康图像和 CameraInfo。
import os
import signal
import socket
import subprocess
import time
from pathlib import Path
from threading import Event
from urllib.parse import urlparse

import rospy
from sensor_msgs.msg import CameraInfo, Image

master = urlparse(os.environ['ROS_MASTER_URI'])
with socket.socket() as probe:
    probe.bind(('127.0.0.1', master.port))
root = Path(__file__).resolve().parents[1]
log_path = root / '.logs/hikrobot-live-launch.log'
with log_path.open('w') as log:
    launch = subprocess.Popen(['roslaunch', '--port=' + str(master.port), 'et3_hikrobot',
                               'camera.launch'], stdout=log, stderr=log, start_new_session=True)
    try:
        rospy.init_node('camera_smoke_test', anonymous=True, disable_signals=True)
        images = {}
        camera_information = {}
        finished = Event()

        def record_image(image):
            if len(images) >= 24:
                return
            assert image.encoding in ('mono8', 'bayer_rggb8')
            assert len(image.data) == image.step * image.height and image.step == image.width
            images[image.header.stamp.to_nsec()] = (image.width, image.height, image.header.frame_id)
            if len(images) == 24:
                finished.set()

        def record_information(message):
            camera_information[message.header.stamp.to_nsec()] = (message.width, message.height,
                                                                  message.header.frame_id)
        information_subscriber = rospy.Subscriber('/radar/camera/camera_info', CameraInfo, record_information)
        image_subscriber = rospy.Subscriber('/radar/camera/image_raw', Image, record_image,
                                            queue_size=2, buff_size=8 * 1024 * 1024)
        if not finished.wait(20):
            raise RuntimeError(f'只收到 {len(images)} 帧，有关相机的详细信息见 {log_path}')
        time.sleep(.2)
        common = sorted(set(images) & set(camera_information))
        assert len(common) >= 20 and all(images[key] == camera_information[key] for key in common)
        duration_seconds = (common[-1] - common[0]) / 1e9
        print(f'PASS {len(images)} image stamps, {len(common)} paired CameraInfo, '
              f'{images[common[-1]]}, received {(len(common)-1)/duration_seconds:.1f} Hz')
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
            launch.wait()
