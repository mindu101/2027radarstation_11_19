#!/usr/bin/env python3
"""用项目节点和真实设备检查无线电接收、裁判接收和小地图上报。"""
import argparse
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

from serial_io import stop  # 仅复用 roslaunch 进程组清理函数。


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--radio', default='/dev/ttyUSB0', help='容器内无线电接收口')
    args.add_argument('--referee', default='/dev/ttyUSB1', help='容器内裁判收发口')
    args.add_argument('--timeout', type=int, default=60, help='观测时限，默认 60 秒')
    options = args.parse_args()
    if options.timeout <= 0:
        args.error('--timeout 必须大于零')
    for device in (options.radio, options.referee):
        if not Path(device).is_char_device():
            args.error(f'找不到串口字符设备 {device}，请检查设备路径和容器映射')
    if os.path.samefile(options.radio, options.referee):
        args.error('无线电与裁判必须使用不同的串口')

    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}', ROS_IP='127.0.0.1')
    os.environ.pop('ROS_HOSTNAME', None)
    os.environ.pop('ROS_NAMESPACE', None)
    import rosgraph
    import rospy
    from diagnostic_msgs.msg import DiagnosticArray

    launch = subprocess.Popen(['roslaunch', '--port', str(port), 'et3_serial_receiver',
                               'serial_live.launch', 'radio_device:=' + options.radio,
                               'referee_device:=' + options.referee], start_new_session=True)
    try:
        start = time.monotonic()
        while not rosgraph.is_master_online():
            if launch.poll() is not None or time.monotonic() - start > 12:
                raise RuntimeError('独立 ROS master 启动失败')
            time.sleep(0.1)
        rospy.init_node('serial_live_test', disable_signals=True)
        states = {}

        def update(message, link):
            for status in message.status:
                values = {item.key: item.value for item in status.values}
                states[link] = (status.message, int(values['received_frames']),
                                int(values.get('minimap_frames_written', 0)))

        subscriptions = [rospy.Subscriber('/radar/' + link + '/status', DiagnosticArray,
                                          update, callback_args=link)
                         for link in ('radio', 'referee_link')]
        deadline = time.monotonic() + options.timeout
        last = None
        while time.monotonic() < deadline:
            if launch.poll() is not None or rospy.is_shutdown():
                raise RuntimeError('项目节点已退出，请查看上方 roslaunch 输出')
            radio, radio_rx, _ = states.get('radio', ('等待节点', 0, 0))
            referee, referee_rx, written = states.get('referee_link', ('等待节点', 0, 0))
            line = (f'无线电 {radio}，有效接收 {radio_rx} 帧 | 裁判 {referee}，'
                    f'有效接收 {referee_rx} 帧，小地图完整写出 {written} 帧')
            if line != last:
                print(line, flush=True)
                last = line
            if radio == 'receiving' and referee == 'connected' and referee_rx and written:
                print('PASS 无线电接收、裁判接收、裁判小地图本机写出均已观测到', flush=True)
                return 0
            time.sleep(0.25)
        print('未通过：观测超时。请根据最后一行区分端口未连接、未收到有效帧或缺少可上报位置。',
              file=sys.stderr)
        return 1
    finally:
        stop(launch)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, RuntimeError) as error:
        sys.exit(str(error))
