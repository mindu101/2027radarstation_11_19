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
    """返回 (side, robot_id)。未知颜色时两侧表都尝试，仍无法唯一确定则视为未知。"""
    # 裁判颜色已知时先查己方表（与 radar_station 的 robot_classes 查找顺序一致），
    # 颜色未知时按蓝、红顺序各查一次；两张表都含哨兵类别 254，无法唯一确定时按先查到的一侧。
    sides = [self_color] if self_color in (0, 2) else [0, 2]
    for side in sides:
        table = class_ids['blue' if side == 0 else 'red']
        if class_id in table:
            index = table.index(class_id)
            if 0 <= index < len(robot_numbers):
                return side, robot_numbers[index]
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
        timestamp_seconds = float(snapshot.get('timestamp_ms', 0)) / 1000.0
        if timestamp_seconds <= 0:
            return
        stamp = rospy.Time.from_sec(timestamp_seconds)
        # 宿主与容器共享系统时钟；用 time.time() 判断快照过期，避免 ROS 时钟被重映射时误判。
        if time.time() - timestamp_seconds > self.stale_after:
            # 相机流程已停止或卡死：发布空数组，让融合层按时间超时回退。
            message = CameraObservationArray()
            message.header.stamp = rospy.Time.now()
            self.publisher.publish(message)
            return
        message = CameraObservationArray()
        message.header.stamp = stamp
        message.header.frame_id = 'map'
        for target in snapshot.get('targets', []):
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
