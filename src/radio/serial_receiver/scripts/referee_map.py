#!/usr/bin/env python3
# 已由 referee_link.py 取代：后者同时读取裁判下行、做决策并发送 0x0305。本文件仅保留作旧入口参考。
# 来源：radar_station_2027/messenger.cpp 的 0x0305 小地图上报与
# T-DT_Radar/src/fusion/kalman_filter/src/kalman_filter.cpp 的 12 槽融合输出。
# 本节点只读融合结果，按官方赛场坐标上报；上报串口与只读无线电串口严格分离。
import math
import os
import struct
import termios
import threading
import time

import rospy
from et3_serial_receiver.protocol import frame_checksum, header_checksum, open_serial_port
from et3_vision_interface.msg import FusionTargetArray, MatchInfo
from visualization_msgs.msg import Marker, MarkerArray


def minimap_frame(coordinates_cm, sequence):
    # 0x0305 前 12 个 uint16 为对方，后 12 个为己方；缺失槽填零。
    payload = struct.pack('<24H', *coordinates_cm)
    header = struct.pack('<BHB', 0xa5, len(payload), sequence)
    frame = header + bytes([header_checksum(header)]) + struct.pack('<H', 0x0305) + payload
    return frame + struct.pack('<H', frame_checksum(frame))


class RefereeMap:
    def __init__(self):
        self.device = rospy.get_param('~device')
        self.radio_input = rospy.get_param('radio/device', '/dev/ttyUSB0')
        self.field_frame = rospy.get_param('~field_frame')
        self.position_timeout = float(rospy.get_param('~position_timeout_seconds'))
        self.report_period = float(rospy.get_param('~report_period_seconds'))
        self.retry_delay = float(rospy.get_param('~reconnect_delay_seconds'))
        self.default_self_color = int(rospy.get_param('~default_self_color', -1))
        self.mirror_when_self_blue = bool(rospy.get_param('~mirror_when_self_blue', True))
        self.field_length_m = float(rospy.get_param('~field_length_m', 28.0))
        self.field_width_m = float(rospy.get_param('~field_width_m', 15.0))
        self.field_to_map_yaw_deg = float(rospy.get_param('~field_to_map_yaw_deg', 0.0))
        self.field_to_map_x_m = float(rospy.get_param('~field_to_map_x_m', 0.0))
        self.field_to_map_y_m = float(rospy.get_param('~field_to_map_y_m', 0.0))
        baud_rate = int(rospy.get_param('~baud_rate'))
        self.serial_speed = getattr(termios, 'B' + str(baud_rate), None)
        durations = (self.position_timeout, self.report_period, self.retry_delay)
        if self.serial_speed is None or baud_rate <= 0 or not all(math.isfinite(v) and v > 0 for v in durations):
            raise ValueError('裁判串口波特率和时限必须有效')
        self.self_color = self.default_self_color
        yaw = math.radians(self.field_to_map_yaw_deg)
        self.map_to_field_cosine = math.cos(yaw)
        self.map_to_field_sine = math.sin(yaw)
        self.snapshot = None
        self.snapshot_lock = threading.Lock()
        self.next_connection = 0.0
        self.descriptor = None
        self.sequence = 0
        self.display = rospy.Publisher('~markers', MarkerArray, queue_size=1, latch=True)
        rospy.Subscriber('fusion/targets', FusionTargetArray, self.receive_fusion, queue_size=1)
        rospy.Subscriber('radio/match_info', MatchInfo, self.receive_match_info, queue_size=1)

    def receive_match_info(self, message):
        if message.self_color in (0, 2):
            self.self_color = message.self_color

    def map_to_field(self, x_m, y_m):
        # field + t = R(yaw) * (map - t)，取逆得到官方赛场坐标。
        dx = x_m - self.field_to_map_x_m
        dy = y_m - self.field_to_map_y_m
        field_x = self.map_to_field_cosine * dx + self.map_to_field_sine * dy
        field_y = -self.map_to_field_sine * dx + self.map_to_field_cosine * dy
        if self.self_color == 0 and self.mirror_when_self_blue:
            field_x = self.field_length_m - field_x
            field_y = self.field_width_m - field_y
        return field_x, field_y

    def receive_fusion(self, message):
        if self.self_color not in (0, 2):
            return
        coordinates = [0] * 24
        for target in message.targets:
            if not target.valid or target.observation_age_seconds > self.position_timeout:
                continue
            field_x, field_y = self.map_to_field(target.x_m, target.y_m)
            # 自己的颜色决定蓝/红槽映射到对方/己方；槽位顺序与官方 1/2/3/4/5/7 一致。
            own_side_slot = target.target_id % 6
            is_opponent = (target.target_id >= 6) != (self.self_color == 2)
            base = 0 if is_opponent else 12
            coordinates[base + 2 * own_side_slot] = max(0, min(65535, round(field_x * 100.0)))
            coordinates[base + 2 * own_side_slot + 1] = max(0, min(65535, round(field_y * 100.0)))
        with self.snapshot_lock:
            stamp = message.header.stamp
            if self.snapshot and stamp < self.snapshot[0]:
                return
            expires = time.monotonic() + self.position_timeout
            self.snapshot = (stamp, expires, coordinates)

    def draw(self, coordinates):
        markers = MarkerArray()
        # 每个槽有唯一编号。无效或过期立即删除上一位置。
        for slot in range(12):
            marker = Marker()
            marker.header.frame_id = self.field_frame
            marker.ns = 'referee_field'
            marker.id = slot
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.DELETE
            x_cm = coordinates[2 * slot] if coordinates else 0
            y_cm = coordinates[2 * slot + 1] if coordinates else 0
            if x_cm and y_cm:
                marker.action = Marker.ADD
                marker.pose.position.x = x_cm / 100.0
                marker.pose.position.y = y_cm / 100.0
                marker.pose.orientation.w = 1.0
                marker.scale.z = 0.45
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, .8, .3, 1.0
                marker.text = str(slot if slot < 6 else slot - 6)
                marker.lifetime = rospy.Duration.from_sec(self.position_timeout)
            markers.markers.append(marker)
        self.display.publish(markers)

    def report(self, coordinates, now):
        if not self.device or now < self.next_connection:
            return
        try:
            if self.descriptor is None:
                if os.path.exists(self.radio_input) and os.path.samefile(self.device, self.radio_input):
                    raise OSError('上报口与只读无线电接收口指向同一设备')
                self.descriptor = open_serial_port(self.device, os.O_RDWR, self.serial_speed)
            frame = minimap_frame(coordinates, self.sequence)
            # 短帧一次提交；驱动短写按断线处理，下一帧从完整帧头重新同步。
            if os.write(self.descriptor, frame) != len(frame):
                raise OSError('裁判串口短写')
            self.sequence = (self.sequence + 1) % 256
        except (OSError, termios.error) as error:
            rospy.logwarn_throttle(5, '裁判小地图上报失败：%s', error)
            self.close()
            self.next_connection = now + self.retry_delay

    def close(self):
        if self.descriptor is not None:
            os.close(self.descriptor)
            self.descriptor = None

    def run(self):
        try:
            while not rospy.is_shutdown():
                now = time.monotonic()
                with self.snapshot_lock:
                    valid = self.snapshot is not None and now < self.snapshot[1]
                    coordinates = self.snapshot[2] if valid else None
                self.draw(coordinates)
                if coordinates is not None:
                    self.report(coordinates, now)
                time.sleep(self.report_period)
        finally:
            self.close()


if __name__ == '__main__':
    rospy.init_node('referee_map')
    RefereeMap().run()
