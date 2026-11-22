#!/usr/bin/env python3
# 来源：radar_station/src/dashboard.cpp 的 state.json 输出与
# T-DT_Radar/src/tdt_vision/resolve/src/resolve.cpp 的 DetectResult 发布方式。
# 容器内只负责把宿主相机流程的 JSON 快照翻译为 ROS 观测话题。
"""把宿主相机流程写出的 state.json 转换为 /radar/camera/observations。"""
import json
import math
import time
from pathlib import Path

import rospy
from et3_vision_interface.msg import CameraObservation, CameraObservationArray
from et3_vision_interface.msg import MatchInfo


def map_class(class_id, self_color, robot_numbers, class_ids):
    """返回 (side, robot_id)。

    类别只出现在一张表时，按该表返回绝对阵营，与己方颜色无关；
    两表共有的类别（当前为 254）无法单凭类别区分红蓝，返回未知，
    避免由遍历顺序决定身份。self_color 保留给未来需要额外身份信息的场景。
    """
    blue_table = class_ids['blue']
    red_table = class_ids['red']
    in_blue = class_id in blue_table
    in_red = class_id in red_table
    if in_blue and not in_red:
        index = blue_table.index(class_id)
        return (0, robot_numbers[index]) if index < len(robot_numbers) else (-1, 0)
    if in_red and not in_blue:
        index = red_table.index(class_id)
        return (2, robot_numbers[index]) if index < len(robot_numbers) else (-1, 0)
    return -1, 0


class CameraBridge:
    def __init__(self):
        self.state_file = Path(rospy.get_param('~state_file'))
        self.poll_period = float(rospy.get_param('~poll_period_seconds', 0.02))
        self.stale_after = float(rospy.get_param('~stale_after_seconds', 1.0))
        self.default_self_color = int(rospy.get_param('~default_self_color', -1))
        self.robot_numbers = [int(value) for value in rospy.get_param('~robot_numbers')]
        class_ids = rospy.get_param('~class_ids')
        self.class_ids = {'blue': [int(value) for value in class_ids['blue']],
                          'red': [int(value) for value in class_ids['red']]}
        if not (math.isfinite(self.poll_period) and self.poll_period > 0
                and math.isfinite(self.stale_after) and self.stale_after > 0):
            raise ValueError('轮询周期和超时时间必须为有限正数')
        self.self_color = self.default_self_color
        self.last_sequence = -1
        self.publisher = rospy.Publisher('camera/observations', CameraObservationArray, queue_size=1, latch=True)
        rospy.Subscriber('match_info', MatchInfo, self.receive_match_info, queue_size=1)

    def receive_match_info(self, message):
        # 裁判给出的颜色是唯一权威来源；未知值不覆盖默认配置。
        if message.self_color in (0, 2):
            self.self_color = message.self_color

    def read_snapshot(self):
        try:
            return json.loads(self.state_file.read_text())
        except (OSError, ValueError):
            return None

    def make_observation(self, target, header_stamp):
        observation = CameraObservation()
        observation.header.stamp = header_stamp
        observation.class_id = int(target.get('class_id', -1))
        observation.confidence = float(target.get('confidence', 0.0))
        observation.class_confidence = float(target.get('class_confidence', 0.0))
        observation.side, observation.robot_id = map_class(
            observation.class_id, self.self_color, self.robot_numbers, self.class_ids)
        position = target.get('position')
        observation.position_valid = (
            isinstance(position, list) and len(position) == 2
            and all(isinstance(value, (int, float)) and math.isfinite(value) for value in position))
        if observation.position_valid:
            observation.x_m, observation.y_m = float(position[0]), float(position[1])
        return observation

    def publish_snapshot(self, snapshot):
        # timestamp_ms 是快照写入时间，用来判断相机流程是否还在出图；
        # observation_timestamp_ms 是最后一次真实目标观测时间，用来让旧位置按时失效。
        # 两者必须分开：空场冷启动时 observation 为 0，但快照本身是新鲜的。
        write_ms = float(snapshot.get('timestamp_ms', 0) or 0)
        if write_ms <= 0:
            return
        observation_ms = float(snapshot.get('observation_timestamp_ms', write_ms) or 0)
        targets = snapshot.get('targets', []) or []
        now_seconds = time.time()
        write_seconds = write_ms / 1000.0
        observation_seconds = observation_ms / 1000.0 if observation_ms > 0 else 0.0

        message = CameraObservationArray()
        message.header.frame_id = 'map'
        # 相机流程停止或卡死：发空数组，让融合层按时间超时回退。
        if now_seconds - write_seconds > self.stale_after:
            message.header.stamp = rospy.Time.now()
            self.publisher.publish(message)
            return
        # 相机还在出图，但目标观测已经过期：旧位置不能再被当成新观测。
        if targets and (observation_seconds <= 0 or
                        now_seconds - observation_seconds > self.stale_after):
            message.header.stamp = rospy.Time.from_sec(write_seconds)
            self.publisher.publish(message)
            return
        # 有目标用来源帧时间；空场用快照时间，表示这一帧确实没有目标。
        stamp = rospy.Time.from_sec(
            observation_seconds if targets and observation_seconds > 0 else write_seconds)
        message.header.stamp = stamp
        for target in targets:
            message.observations.append(self.make_observation(target, stamp))
        self.publisher.publish(message)

    def run(self):
        period = rospy.Duration.from_sec(self.poll_period)
        while not rospy.is_shutdown():
            snapshot = self.read_snapshot()
            if snapshot is not None and snapshot.get('sequence') != self.last_sequence:
                self.last_sequence = snapshot.get('sequence')
                self.publish_snapshot(snapshot)
            rospy.sleep(period)


if __name__ == '__main__':
    rospy.init_node('camera_bridge')
    CameraBridge().run()
