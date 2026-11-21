#!/usr/bin/env python3
"""容器内实机启动检查：真实数据流比 Docker healthy / ROS 节点存在更可靠。"""
import argparse
import math
import threading
import time
from pathlib import Path

import rospy
import yaml
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Bool, Int32
from et3_radar_msgs.msg import TargetStateArray


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['raw', 'pipeline'])
    parser.add_argument('--timeout', type=float, default=20)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('timeout must be positive and finite')
    config = yaml.safe_load((Path(__file__).resolve().parents[1] /
                            'src/lidar/localization/config/radar.yaml').read_text())
    rospy.init_node('et3_live_check', anonymous=True)
    lock = threading.Lock()
    stats = {}
    errors = []
    subscribers = []

    def receive(msg, topic, frame=None):
        with lock:
            if hasattr(msg, 'header'):
                if msg.header.frame_id != frame or msg.header.stamp.is_zero():
                    errors.append('%s 坐标系/时间戳不符: frame=%s' % (topic, msg.header.frame_id))
                    return
            if args.mode == 'raw':
                try:
                    # 只检查到首个有效非零点即可，不为启动检查遍历整帧。
                    valid = any(all(math.isfinite(v) for v in p) and any(v != 0 for v in p)
                                for p in point_cloud2.read_points(msg, field_names=('x','y','z'), skip_nans=True))
                except Exception as exc:
                    errors.append(str(exc))
                    return
                if not valid:
                    return
            now = time.monotonic()
            item = stats.setdefault(topic, {'count': 0, 'first': now})
            item.update(count=item['count']+1, last=now)
            if hasattr(msg, 'width'):
                item['points'] = msg.width*msg.height
            elif isinstance(msg, Bool):
                item['ready'] = msg.data
            elif hasattr(msg, 'targets'):
                item['targets'] = len(msg.targets)

    if args.mode == 'raw':
        topics = [(config['localization']['input_topic'], PointCloud2, config['lidar_frame'])]
    else:
        topics = [('/radar/background_ready', Bool, None),
                  ('/radar/foreground/high_cloud', PointCloud2, config['map_frame']),
                  ('/radar/foreground/low_cloud', PointCloud2, config['map_frame']),
                  ('/radar/tracks', TargetStateArray, config['map_frame'])]
    for topic, cls, frame in topics:
        subscribers.append(rospy.Subscriber(topic, cls, lambda m,t=topic,f=frame:receive(m,t,f), queue_size=2))
    request = rospy.Publisher('/ws_state_num', Int32, queue_size=1) if args.mode == 'raw' else None
    started = time.monotonic()
    requested = False
    try:
        while not rospy.is_shutdown() and time.monotonic()-started < args.timeout:
            with lock:
                snapshot = {t: dict(v) for t,v in stats.items()}
                if args.mode == 'raw':
                    done = snapshot.get(topics[0][0], {}).get('count', 0) >= 5
                else:
                    done = (snapshot.get('/radar/background_ready', {}).get('ready', False)
                            and snapshot.get('/radar/foreground/high_cloud', {}).get('count',0) >= 5
                            and snapshot.get('/radar/foreground/low_cloud', {}).get('count',0) >= 2
                            and snapshot.get('/radar/tracks', {}).get('count',0) >= 2)
            if done:
                for topic, item in snapshot.items():
                    dt = item['last']-item['first']
                    hz = (item['count']-1)/dt if dt > 0 else 0
                    print('%s: %d 帧, %.2f Hz%s%s' % (
                        topic, item['count'], hz,
                        ', %d 点/帧' % item['points'] if 'points' in item else '',
                        ', %d 条轨迹' % item['targets'] if 'targets' in item else ''), flush=True)
                return 0
            if request is not None and not requested and time.monotonic()-started > 3 and request.get_num_connections():
                print('向真实驱动发送一次开始取流请求 /ws_state_num=1。', flush=True)
                request.publish(Int32(data=1))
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
        if request is not None:
            request.unregister()
        rospy.signal_shutdown('startup validation finished')


if __name__ == '__main__':
    raise SystemExit(main())
