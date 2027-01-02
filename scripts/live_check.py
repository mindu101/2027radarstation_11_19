#!/usr/bin/env python3
# 来源：按本工程发布的 ROS 消息检查实机数据，供启动脚本判断就绪。
"""容器内实机启动检查：真实数据流比 Docker healthy / ROS 节点存在更可靠。"""
import argparse
import math
import threading
import time
from pathlib import Path

import rospy
import yaml
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Bool, Int32
from et3_radar_msgs.msg import TargetStateArray


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['raw', 'pipeline', 'camera'])
    parser.add_argument('--timeout', type=float, default=20)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('timeout must be positive and finite')
    rospy.init_node('et3_live_check', anonymous=True)
    if args.mode == 'camera':
        image = rospy.wait_for_message('/radar/camera/image_raw', Image, timeout=args.timeout)
        if image.width <= 0 or image.height <= 0 or image.step * image.height != len(image.data):
            raise ValueError('相机图像尺寸或数据长度无效')
        print(f'海康图像 {image.width} × {image.height}，{image.encoding}，{len(image.data)} 字节')
        return 0
    workspace_root = Path(__file__).resolve().parents[1]
    config_path = workspace_root / 'src/lidar/localization/config/et3.yaml'
    config = yaml.safe_load(config_path.read_text())
    checking_raw_cloud = args.mode == 'raw'
    lock = threading.Lock()
    stats = {}
    errors = []
    driver = config["localization"].get("expected_publisher", "/scan_frame")
    subscribers = []

    def receive(message, topic, expected_frame=None):
        with lock:
            if hasattr(message, 'header'):
                wrong_frame = message.header.frame_id != expected_frame
                missing_stamp = message.header.stamp.is_zero()
                if wrong_frame or missing_stamp:
                    errors.append(
                        '%s 坐标系/时间戳不符: frame=%s'
                        % (topic, message.header.frame_id)
                    )
                    return
            if checking_raw_cloud:
                publisher = (message._connection_header or {}).get('callerid')
                if driver and publisher != driver:
                    errors.append(f'忽略点云发布者 {publisher}，期待 {driver}')
                    return
                stamp = message.header.stamp.to_sec()
                if abs(rospy.Time.now().to_sec() - stamp) > 1.0:
                    errors.append('驱动点云时间戳与本机相差超过 1 秒')
                    return
                if stamp <= stats.get(topic, {}).get('stamp', 0):
                    return
                try:
                    points = point_cloud2.read_points(
                        message, field_names=('x', 'y', 'z'), skip_nans=True
                    )
                    # 找到首个有效非零点即可结束检查。
                    for point in points:
                        finite = all(math.isfinite(coordinate) for coordinate in point)
                        nonzero = any(coordinate != 0 for coordinate in point)
                        if finite and nonzero:
                            break
                    else:
                        return
                except Exception as exc:
                    errors.append(str(exc))
                    return
            now = time.monotonic()
            item = stats.setdefault(topic, {'count': 0, 'first': now})
            item.update(count=item['count']+1, last=now)
            if checking_raw_cloud:
                item.update(stamp=stamp, publisher=publisher)
            if hasattr(message, 'width'):
                item['points'] = message.width*message.height
            elif isinstance(message, Bool):
                item['ready'] = message.data
            elif hasattr(message, 'targets'):
                item['targets'] = len(message.targets)

    if checking_raw_cloud:
        topics = [(config['localization']['input_topic'], PointCloud2, config['lidar_frame'])]
    else:
        topics = [('/radar/cloud_map', PointCloud2, config['map_frame']),
                  ('/radar/background_ready', Bool, None),
                  ('/radar/foreground/high_cloud', PointCloud2, config['map_frame']),
                  ('/radar/foreground/low_cloud', PointCloud2, config['map_frame']),
                  ('/radar/tracks', TargetStateArray, config['map_frame'])]
    for topic, message_type, expected_frame in topics:
        # 默认参数绑定当前订阅的话题和坐标系，避免回调都使用循环最后一项。
        def on_message(message, topic=topic, expected_frame=expected_frame):
            receive(message, topic, expected_frame)

        subscriber = rospy.Subscriber(topic, message_type, on_message, queue_size=2, buff_size=4*1024*1024)
        subscribers.append(subscriber)
    request_publisher = None
    if checking_raw_cloud:
        request_publisher = rospy.Publisher('/ws_state_num', Int32, queue_size=1)
    started = time.monotonic()
    requested = False
    try:
        while not rospy.is_shutdown() and time.monotonic()-started < args.timeout:
            with lock:
                snapshot = {topic: dict(values) for topic, values in stats.items()}
            if checking_raw_cloud:
                raw_topic = topics[0][0]
                ready = snapshot.get(raw_topic, {}).get('count', 0) >= 5
            else:
                background_ready = snapshot.get('/radar/background_ready', {})
                high_cloud = snapshot.get('/radar/foreground/high_cloud', {})
                low_cloud = snapshot.get('/radar/foreground/low_cloud', {})
                tracks = snapshot.get('/radar/tracks', {})
                ready = (
                    background_ready.get('ready', False)
                    and snapshot.get('/radar/cloud_map', {}).get('count', 0) >= 5
                    and high_cloud.get('count', 0) >= 5
                    and low_cloud.get('count', 0) >= 2
                    and tracks.get('count', 0) >= 2
                )
            if ready:
                for topic, item in snapshot.items():
                    sample_seconds = item['last'] - item['first']
                    frequency_hz = (item['count'] - 1) / sample_seconds if sample_seconds > 0 else 0
                    summary = f"{topic}: {item['count']} 帧, {frequency_hz:.2f} Hz"
                    if 'publisher' in item:
                        summary += f", 发布者 {item['publisher']}"
                    if 'points' in item:
                        summary += f", {item['points']} 点/帧"
                    if 'targets' in item:
                        summary += f", {item['targets']} 条轨迹"
                    print(summary, flush=True)
                return 0
            elapsed_seconds = time.monotonic() - started
            waiting_for_raw_cloud = request_publisher is not None and not requested
            if waiting_for_raw_cloud and elapsed_seconds > 3 and request_publisher.get_num_connections():
                print('向真实驱动发送一次开始取流请求 /ws_state_num=1。', flush=True)
                request_publisher.publish(Int32(data=1))
                requested = True
            time.sleep(.1)
        print('检查超时，尚未确认%s。' % ('真实点云' if args.mode == 'raw' else '背景及双频输出'), flush=True)
        print('已收到: %s' % stats, flush=True)
        if errors:
            print('最近错误: %s' % errors[-1], flush=True)
        return 1
    finally:
        for sub in subscribers:
            sub.unregister()
        if request_publisher is not None:
            request_publisher.unregister()
        rospy.signal_shutdown('startup validation finished')


if __name__ == '__main__':
    raise SystemExit(main())
