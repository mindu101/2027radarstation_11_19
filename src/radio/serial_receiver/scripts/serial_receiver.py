#!/usr/bin/env python3
# 来源：校验和帧布局来自 radar_station_2027，本工程以只读串口接入 ROS 诊断；
# 新增 0x0201 己方颜色解析与 0x0A01 的 T-DT 6 槽位置输出，供融合层使用。
"""持续只读监听串口，按 radar_station_2027 帧格式校验并发布链路诊断。"""
import math
import os
import select
import struct
import termios
import time

from et3_serial_receiver.protocol import frame_checksum, header_checksum, open_serial_port

import rospy
from et3_radio_interface.msg import Position
from et3_serial_receiver import referee_protocol as proto
from et3_serial_receiver.msg import (MatchResult, MatchStatus, RadioFieldPositions,
                                     RadioPassword, RadioState)
from et3_vision_interface.msg import MatchInfo
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue


MATCH_STATUS_COMMAND = 0x0001
MATCH_RESULT_COMMAND = 0x0002
ROBOT_STATUS_COMMAND = 0x0201
RADIO_POSITION_COMMAND = 0x0A01
MATCH_STATUS_PAYLOAD = struct.Struct('<BHQ')
# 0x0A01 线上顺序为 1、保留、3、4、保留、7；T-DT 的 6 槽顺序为 1、2、3、4、5、7。
RADIO_WIRE_TO_SLOT = (0, None, 2, 3, None, 5)


class SerialReceiver:
    def __init__(self):
        self.device = rospy.get_param('~device')
        baud_rate = int(rospy.get_param('~baud_rate'))
        self.serial_speed = getattr(termios, 'B' + str(baud_rate), None)
        if baud_rate <= 0 or self.serial_speed is None:
            raise ValueError('不支持的 baud_rate')
        self.reconnect_delay = float(rospy.get_param('~reconnect_delay_seconds'))
        self.diagnostic_period = float(rospy.get_param('~diagnostic_period_seconds'))
        self.stale_after = float(rospy.get_param('~stale_after_seconds'))
        for duration in (self.reconnect_delay, self.diagnostic_period, self.stale_after):
            if not math.isfinite(duration) or duration <= 0:
                raise ValueError('串口时间参数必须为有限正数')
        self.pending_bytes = bytearray()
        self.received_frames = 0
        self.rejected_frames = 0
        self.last_valid_time = None
        self.self_color = -1
        self.match_time = -200
        self.match_status_publisher = rospy.Publisher('~match_status', MatchStatus, queue_size=8)
        self.match_info_publisher = rospy.Publisher('~match_info', MatchInfo, queue_size=1)
        self.position_publisher = rospy.Publisher('~position', Position, queue_size=1)
        self.radio_state_publisher = rospy.Publisher('~state', RadioState, queue_size=1,
                                                     latch=True)
        self.password_publisher = rospy.Publisher('~password', RadioPassword,
                                                  queue_size=1, latch=True)
        self.radio_fields = {'hp': [0] * 6, 'ammo': [0] * 5,
                             'remaining_coins': 0, 'total_coins': 0,
                             'active_buffs': 0, 'terrain_and_control': 0,
                             'buff_data': [0] * 47, 'password': [0] * 6,
                             'password_received': False}
        self.field_positions_publisher = rospy.Publisher('~field_positions', RadioFieldPositions, queue_size=1)
        self.match_result_publisher = rospy.Publisher('~match_result', MatchResult, queue_size=8)
        self.publisher = rospy.Publisher('~status', DiagnosticArray, queue_size=1, latch=True)

    def consume(self, chunk):
        # 一次读取可能只有半帧，也可能含多帧。坏帧只跳过其帧头字节再同步。
        self.pending_bytes.extend(chunk)
        while self.pending_bytes:
            start = self.pending_bytes.find(b'\xa5')
            if start < 0:
                self.pending_bytes.clear()
                return
            del self.pending_bytes[:start]
            if len(self.pending_bytes) < 5:
                return
            payload_length = int.from_bytes(self.pending_bytes[1:3], 'little')
            if payload_length > 118 or header_checksum(self.pending_bytes[:4]) != self.pending_bytes[4]:
                self.rejected_frames += 1
                del self.pending_bytes[0]
                continue
            frame_length = 9 + payload_length
            if len(self.pending_bytes) < frame_length:
                return
            candidate = self.pending_bytes[:frame_length]
            expected_checksum = int.from_bytes(candidate[-2:], 'little')
            if frame_checksum(candidate[:-2]) != expected_checksum:
                self.rejected_frames += 1
                del self.pending_bytes[0]
                continue
            self.received_frames += 1
            self.last_valid_time = time.monotonic()
            command = int.from_bytes(candidate[5:7], 'little')
            self.publish_match_data(command, candidate[7:-2])
            del self.pending_bytes[:frame_length]

    def publish_match_data(self, command, payload):
        # 比赛时钟与赛果是独立事件。协议中的同步时间原样传递，ROS 时间取本机收帧时刻。
        if command == MATCH_STATUS_COMMAND and len(payload) == MATCH_STATUS_PAYLOAD.size:
            type_and_progress, remaining_seconds, sync_timestamp = MATCH_STATUS_PAYLOAD.unpack(payload)
            status = MatchStatus()
            status.header.stamp = rospy.Time.now()
            status.game_type = type_and_progress & 0x0f
            status.game_progress = type_and_progress >> 4
            status.remaining_seconds = remaining_seconds
            status.referee_sync_timestamp = sync_timestamp
            self.match_status_publisher.publish(status)
            # T-DT 用正数表示比赛中剩余秒数；这里保留裁判原始剩余秒数，未连接时为 -200。
            self.match_time = min(remaining_seconds, 32767)
            self.publish_match_info()
        elif command == ROBOT_STATUS_COMMAND and len(payload) >= 1:
            # 0x0201 首字节是机器人编号。按 radar_station_2027/messenger.cpp：
            # 100 段（如 109）是蓝方，1~99（如 9）是红方；本项目枚举 0=蓝、2=红。
            robot_id = payload[0]
            self.self_color = 0 if robot_id >= 100 else 2
            self.publish_match_info()
        elif command == RADIO_POSITION_COMMAND and len(payload) == 24:
            coordinates = list(struct.unpack('<12H', payload))
            # 官方无线电数据只有 1、3、4、7 号槽有定义，保留槽不能成为场地点位。
            coordinates[2:4] = [0, 0]
            coordinates[8:10] = [0, 0]
            stamp = rospy.Time.now()
            snapshot = RadioFieldPositions()
            snapshot.header.stamp = stamp
            snapshot.coordinates_cm = coordinates
            self.field_positions_publisher.publish(snapshot)
            # T-DT 融合层使用 6 槽敌方数组：1、2、3、4、5、7 号机器人。
            position = Position()
            position.header.stamp = stamp
            position.x_cm = [0] * 6
            position.y_cm = [0] * 6
            for slot, wire_slot in enumerate(RADIO_WIRE_TO_SLOT):
                if wire_slot is None:
                    continue
                position.x_cm[slot] = coordinates[2 * wire_slot]
                position.y_cm[slot] = coordinates[2 * wire_slot + 1]
            self.position_publisher.publish(position)
        elif command == MATCH_RESULT_COMMAND and len(payload) == 1:
            result = MatchResult()
            result.header.stamp = rospy.Time.now()
            result.winner = payload[0]
            self.match_result_publisher.publish(result)
        elif command == proto.RADIO_HP and len(payload) == 12:
            self.radio_fields['hp'] = proto.parse_radio_hp(payload)['hp']
            self.publish_radio_state()
        elif command == proto.RADIO_AMMO and len(payload) == 10:
            self.radio_fields['ammo'] = proto.parse_radio_ammo(payload)['ammo']
            self.publish_radio_state()
        elif command == proto.RADIO_TEAM_STATUS and len(payload) == 12:
            self.radio_fields.update(proto.parse_radio_team_status(payload))
            self.publish_radio_state()
        elif command == proto.RADIO_BUFFS and len(payload) == 47:
            self.radio_fields['buff_data'] = proto.parse_radio_buffs(payload)['buff_data']
            self.publish_radio_state()
        elif command == proto.RADIO_PASSWORD and len(payload) >= 6:
            password = proto.parse_radio_password(payload)['password']
            self.radio_fields['password'] = password
            self.radio_fields['password_received'] = True
            message = RadioPassword()
            message.header.stamp = rospy.Time.now()
            message.password = password
            self.password_publisher.publish(message)
            self.publish_radio_state()

    def publish_radio_state(self):
        message = RadioState()
        message.header.stamp = rospy.Time.now()
        for name, value in self.radio_fields.items():
            if name != 'password_received':
                setattr(message, name, value)
        message.password_received = self.radio_fields['password_received']
        self.radio_state_publisher.publish(message)

    def publish_match_info(self):
        message = MatchInfo()
        message.self_color = self.self_color
        message.match_time = self.match_time
        self.match_info_publisher.publish(message)

    def publish_status(self, connected):
        status = DiagnosticStatus()
        status.name = 'radio serial link'
        status.hardware_id = self.device
        age = None
        if self.last_valid_time is not None:
            age = time.monotonic() - self.last_valid_time
        if not connected:
            status.level, status.message = DiagnosticStatus.ERROR, 'disconnected'
        elif age is None:
            status.level, status.message = DiagnosticStatus.WARN, 'waiting for frame'
        elif age > self.stale_after:
            status.level, status.message = DiagnosticStatus.STALE, 'expired'
        else:
            status.level, status.message = DiagnosticStatus.OK, 'receiving'
        status.values = [KeyValue('received_frames', str(self.received_frames)),
                         KeyValue('rejected_frames', str(self.rejected_frames))]
        if age is not None:
            status.values.append(KeyValue('last_valid_frame_age_seconds', str(age)))
        message = DiagnosticArray()
        message.header.stamp = rospy.Time.now()
        message.status = [status]
        self.publisher.publish(message)

    def run(self):
        descriptor = None
        next_connection = 0.0
        next_report = 0.0
        try:
            while not rospy.is_shutdown():
                try:
                    now = time.monotonic()
                    if descriptor is None and now >= next_connection:
                        descriptor = open_serial_port(self.device, os.O_RDONLY, self.serial_speed)
                    if now >= next_report:
                        self.publish_status(descriptor is not None)
                        next_report = now + self.diagnostic_period
                    wait_seconds = min(0.25, max(0.0, next_report - time.monotonic()))
                    if descriptor is None:
                        time.sleep(min(wait_seconds, max(0.0, next_connection - now)))
                        continue
                    readable, _, _ = select.select([descriptor], [], [], wait_seconds)
                    if readable:
                        chunk = os.read(descriptor, 4096)
                        if not chunk:
                            raise OSError('end of serial input')
                        self.consume(chunk)
                except (OSError, termios.error) as error:
                    rospy.logwarn_throttle(5.0, 'Serial link: %s', error)
                    if descriptor is not None:
                        os.close(descriptor)
                        descriptor = None
                    self.pending_bytes.clear()
                    self.last_valid_time = None
                    next_connection = time.monotonic() + self.reconnect_delay
                    self.publish_status(False)
                    next_report = time.monotonic() + self.diagnostic_period
        finally:
            if descriptor is not None:
                os.close(descriptor)


if __name__ == '__main__':
    rospy.init_node('radio')
    SerialReceiver().run()
