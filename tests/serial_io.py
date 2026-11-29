#!/usr/bin/env python3
"""在独立 ROS master 和两个虚拟串口上验证无线电接收、裁判接收及小地图发送。"""
import os
import select
import signal
import socket
import subprocess
import sys
import tempfile
import time
from contextlib import ExitStack
from pathlib import Path

# 复用 integration.py 中的固定参考帧，避免使用被测编码器生成预期结果。
POSITION = bytes.fromhex(
    'a5 18 00 06 93 01 0a 64 00 c8 00 e7 03 6f 00 '
    '2c 01 90 01 f4 01 58 02 09 03 6f 00 bc 02 20 03 95 9e')
RED_STATUS = bytes.fromhex(
    'a5 11 00 08 98 01 02 09 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 e3 19')
REPORT = bytes.fromhex(
    'a5 30 00 00 1e 05 03 64 00 c8 00 00 00 00 00 2c 01 90 01 f4 01 58 02 '
    '00 00 00 00 bc 02 20 03' + ' 00' * 24 + ' 6e 91')


def terminal(stack):
    master, slave = os.openpty()
    stack.callback(os.close, master)
    stack.callback(os.close, slave)
    return master, os.ttyname(slave)


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def wait_for(label, predicate, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise RuntimeError('等待超时：' + label)


def run():
    with ExitStack() as stack:
        tmp = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        radio, radio_device = terminal(stack)
        referee, referee_device = terminal(stack)
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 0))
            port = probe.getsockname()[1]
        os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}',
                          ROS_IP='127.0.0.1', ROS_HOME=str(tmp))
        os.environ.pop('ROS_HOSTNAME', None)
        os.environ.pop('ROS_NAMESPACE', None)
        import rosgraph
        import rospy
        from diagnostic_msgs.msg import DiagnosticArray
        from et3_radio_interface.msg import Position
        from et3_serial_receiver.msg import RefereeState
        from et3_vision_interface.msg import FusionTarget, FusionTargetArray

        launch = tmp / 'serial.launch'
        launch.write_text(f'''<launch>
          <node pkg="et3_serial_receiver" type="serial_receiver.py" name="radio" required="true">
            <rosparam file="$(find et3_serial_receiver)/config/radio.yaml"/>
            <param name="device" value="{radio_device}"/>
          </node>
          <node pkg="et3_serial_receiver" type="referee_link.py" name="referee" required="true">
            <rosparam file="$(find et3_serial_receiver)/config/referee_map.yaml"/>
            <param name="device" value="{referee_device}"/>
            <param name="enable_decisions" value="false"/>
            <param name="enable_sentry_positions" value="false"/>
          </node>
        </launch>''')
        process = subprocess.Popen(['roslaunch', '--port', str(port), str(launch)],
                                   start_new_session=True)
        stack.callback(stop, process)
        wait_for('独立 ROS master', rosgraph.is_master_online)
        rospy.init_node('serial_io_test', disable_signals=True)
        stack.callback(rospy.signal_shutdown, '串口测试结束')
        latest = {}
        def receive(message, topic):
            latest[topic] = message

        subscribers = {}
        for topic, kind in [('/radio/status', DiagnosticArray), ('/referee/status', DiagnosticArray),
                            ('/radio/position', Position), ('/referee/state', RefereeState)]:
            subscribers[topic] = rospy.Subscriber(topic, kind, receive, callback_args=topic)
        publisher = rospy.Publisher('/fusion/targets', FusionTargetArray, queue_size=1)
        for topic, expected in [('/radio/status', 'waiting for frame'), ('/referee/status', 'connected')]:
            wait_for(topic, lambda: topic in latest and latest[topic].status[0].message == expected)
        wait_for('无线电位置订阅连接', lambda: subscribers['/radio/position'].get_num_connections() > 0)
        wait_for('融合话题连接', lambda: publisher.get_num_connections() > 0)
        os.write(radio, POSITION[:4])
        time.sleep(0.05)
        os.write(radio, POSITION[4:])
        wait_for('无线电位置', lambda: '/radio/position' in latest)
        msg = latest['/radio/position']
        if list(zip(msg.x_cm, msg.y_cm)) != [(100, 200), (0, 0), (300, 400),
                                               (500, 600), (0, 0), (700, 800)]:
            raise ValueError('无线电位置或槽位顺序有误')
        print('PASS 无线电接收：分段位置帧还原为六槽厘米坐标', flush=True)

        os.write(referee, RED_STATUS)
        wait_for('裁判下行身份', lambda: '/referee/state' in latest and
                 (latest['/referee/state'].robot_id, latest['/referee/state'].self_color) == (9, 2))
        print('PASS 裁判接收：识别到红方雷达站 9 号', flush=True)

        targets = FusionTargetArray()
        targets.header.stamp = rospy.Time.now()
        targets.header.frame_id = 'map'
        for slot, x, y in [(0, 1, 2), (2, 3, 4), (3, 5, 6), (5, 7, 8)]:
            targets.targets.append(FusionTarget(target_id=slot, x_m=x, y_m=y, valid=True,
                                               source=FusionTarget.SOURCE_CAMERA))
        publisher.publish(targets)
        received = bytearray()
        deadline = time.monotonic() + 4
        while len(received) < len(REPORT):
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([referee], [], [], remaining)[0]:
                raise RuntimeError(f'裁判上报超时，收到 {len(received)}/{len(REPORT)} 字节')
            received.extend(os.read(referee, len(REPORT) - len(received)))
        if received != REPORT:
            raise ValueError('裁判上报与参考帧不同，实际为 ' + received.hex())
        print('PASS 裁判发送：0x0305 小地图上报的 57 字节全部匹配', flush=True)


if __name__ == '__main__':
    try:
        run()
    except (ImportError, OSError, RuntimeError, ValueError) as error:
        sys.exit(f'FAIL {error}')
