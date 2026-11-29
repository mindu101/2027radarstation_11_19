#!/usr/bin/env python3
# 来源：radar_station_2027/messenger.cpp 的裁判下行、状态汇总、主动指令与决策逻辑；
# 以及本工程 referee_map.py 的 0x0305 小地图和场地坐标变换。
"""裁判串口：读取下行、汇总比赛状态、发送 0x0305 / 0x0121 / 0x0297。"""
import math
import os
import select
import struct
import termios
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from et3_serial_receiver import referee_protocol as proto
from et3_serial_receiver.msg import (ArmorFortify, MatchResult, MatchStatus,
                                     RadioPassword, RefereeState,
                                     RobotInteraction)
from et3_serial_receiver.protocol import header_checksum, open_serial_port
from et3_vision_interface.msg import FusionTargetArray, MatchInfo
from visualization_msgs.msg import Marker, MarkerArray


class RefereeLink:
    def __init__(self):
        self.device = rospy.get_param('~device')
        baud_rate = int(rospy.get_param('~baud_rate'))
        self.serial_speed = getattr(termios, 'B' + str(baud_rate), None)
        if baud_rate <= 0 or self.serial_speed is None:
            raise ValueError('不支持的 baud_rate')

        self.position_timeout = float(rospy.get_param('~position_timeout_seconds', 1.0))
        self.report_period = float(rospy.get_param('~report_period_seconds', 0.1))
        self.command_period = float(rospy.get_param('~command_period_seconds', 0.1))
        self.sentry_period = float(rospy.get_param('~sentry_period_seconds', 0.05))
        self.state_period = float(rospy.get_param('~state_period_seconds', 0.05))
        self.retry_delay = float(rospy.get_param('~reconnect_delay_seconds', 1.0))
        self.sentry_position_timeout = float(
            rospy.get_param('~sentry_position_timeout_seconds', 2.0))
        for value in (self.position_timeout, self.report_period, self.command_period,
                      self.sentry_period, self.state_period, self.retry_delay):
            if not math.isfinite(value) or value <= 0:
                raise ValueError('裁判串口时间参数必须为有限正数')

        self.field_frame = rospy.get_param('~field_frame', 'referee_field')
        self.default_self_color = int(rospy.get_param('~default_self_color', -1))
        self.mirror_when_self_blue = bool(rospy.get_param('~mirror_when_self_blue', True))
        self.field_length = float(rospy.get_param('~field_length_m', 28.0))
        self.field_width = float(rospy.get_param('~field_width_m', 15.0))
        yaw = math.radians(float(rospy.get_param('~field_to_map_yaw_deg', 0.0)))
        self.map_to_field_cos = math.cos(yaw)
        self.map_to_field_sin = math.sin(yaw)
        self.field_to_map_x = float(rospy.get_param('~field_to_map_x_m', 0.0))
        self.field_to_map_y = float(rospy.get_param('~field_to_map_y_m', 0.0))

        self.enable_decisions = bool(rospy.get_param('~enable_decisions', True))
        self.timer_thresholds = [float(value) for value in rospy.get_param(
            '~double_vulnerability_timer_seconds', [300.0, 180.0])]
        if len(self.timer_thresholds) != 2:
            raise ValueError('double_vulnerability_timer_seconds 需要两个值')
        self.outpost_hp_threshold = float(
            rospy.get_param('~double_vulnerability_outpost_hp', 1000.0))
        self.base_hp_threshold = float(
            rospy.get_param('~double_vulnerability_base_hp', 5000.0))
        self.dart_trigger_enabled = bool(rospy.get_param('~dart_trigger_enabled', True))
        self.enable_sentry_positions = bool(rospy.get_param('~enable_sentry_positions', True))
        self.sentry_robot_number = int(rospy.get_param('~sentry_robot_number', 7))
        self.radio_write_enabled = False  # 无线电口按规定只读，短帧不由本节点发送

        self.self_color = self.default_self_color
        self.robot_id = 0
        self.robot_level = 0
        self.robot_current_hp = 0
        self.robot_maximum_hp = 0
        self.shooter_barrel_heat_limit = 0
        self.chassis_power_limit = 0
        self.bullet_speed_limit = 0.0
        self.game_type = 0
        self.game_progress = 0
        self.stage_remain_time = 0
        self.sync_timestamp = 0
        self.winner = 0
        self.hp = {}
        self.ally_outpost_hp = 0
        self.ally_base_hp = 0
        self.enemy_outpost_hp = 0
        self.enemy_base_hp = 0
        self.ally_control_degree = 0
        self.enemy_control_degree = 0
        self.vulnerability = 0
        self.vulnerating = False
        self.encrypt_level = 0
        self.encrypt_changeable = False
        self.armor_fortify_active = False
        self.armor_fortify_remaining = 0
        self.fortify_center_x = 0
        self.fortify_center_y = 0
        self.fortify_radius = 0
        self.mark_progress = 0
        self.dart = {'dart_remaining_time': 0, 'dart_shot': 0, 'dart_count': 0,
                     'dart_target': 0}
        self.warning = {'warning_level': 0, 'warning_robot_id': 0, 'warning_count': 0}
        self.previous_dart_target = 0
        self.vulnerated = 0
        self.command_vulnerability = 0
        self.password_retries = 0
        self.guessed_password = [0] * 6
        self.armor_fortify_counter = 0
        self.request_fortify_center_x = 0
        self.request_fortify_center_y = 0
        self.last_interaction_cmd = 0
        self.last_interaction_sender = 0
        self.sentry_positions = None
        self.sentry_position_time = 0.0
        self.fusion_targets = None
        self.fusion_time = 0.0
        self.pending_bytes = bytearray()
        self.sequence = 0
        self.descriptor = None
        self.next_connection = 0.0
        self.minimap_frames_written = 0
        self.received_frames = 0
        self.unsupported_commands = set()

        self.state_publisher = rospy.Publisher('~state', RefereeState, queue_size=1, latch=True)
        self.match_status_publisher = rospy.Publisher('~match_status', MatchStatus, queue_size=4)
        self.match_result_publisher = rospy.Publisher('~match_result', MatchResult, queue_size=4)
        self.match_info_publisher = rospy.Publisher('radio/match_info', MatchInfo,
                                                    queue_size=1, latch=True)
        self.interaction_publisher = rospy.Publisher('~interaction', RobotInteraction,
                                                     queue_size=4)
        self.display = rospy.Publisher('~markers', MarkerArray, queue_size=1, latch=True)
        self.status_publisher = rospy.Publisher('~status', DiagnosticArray, queue_size=1)
        rospy.Subscriber('fusion/targets', FusionTargetArray, self.receive_fusion, queue_size=1)
        rospy.Subscriber('radio/password', RadioPassword, self.receive_password, queue_size=1)
        rospy.Subscriber('~armor_fortify_request', ArmorFortify,
                         self.receive_armor_fortify, queue_size=1)

    # ---------- 下行解析与决策 ----------
    def receive_fusion(self, message):
        self.fusion_targets = message
        self.fusion_time = time.monotonic()

    def receive_password(self, message):
        self.guessed_password = [int(value) & 0xFF for value in message.password]
        self.password_retries = 3

    def receive_armor_fortify(self, message):
        self.armor_fortify_counter = int(message.counter) if message.enabled else 0
        self.request_fortify_center_x = int(message.center_x_cm)
        self.request_fortify_center_y = int(message.center_y_cm)

    def team(self):
        return 1 if self.robot_id >= 100 else 0

    def trigger_double_vulnerability(self, amount=1):
        if not self.enable_decisions or self.game_progress != 4:
            return
        self.vulnerated = min(2, self.vulnerated + amount)

    def update_self_color(self):
        if self.robot_id:
            self.self_color = 0 if self.robot_id >= 100 else 2

    def dispatch(self, command, payload):
        if command == proto.GAME_STATUS and len(payload) == 11:
            status = proto.parse_game_status(payload)
            self.game_type = status['game_type']
            self.game_progress = status['game_progress']
            self.stage_remain_time = status['stage_remain_time']
            self.sync_timestamp = status['sync_timestamp']
            if self.game_progress == 4 and self.enable_decisions:
                if self.stage_remain_time < self.timer_thresholds[0] and self.vulnerated < 1:
                    self.vulnerated = 1
                elif self.stage_remain_time < self.timer_thresholds[1] and self.vulnerated < 2:
                    self.vulnerated = 2
            else:
                self.vulnerated = 0
                self.command_vulnerability = 0
            message = MatchStatus()
            message.header.stamp = rospy.Time.now()
            message.game_type = self.game_type
            message.game_progress = self.game_progress
            message.remaining_seconds = self.stage_remain_time
            message.referee_sync_timestamp = self.sync_timestamp
            self.match_status_publisher.publish(message)
        elif command == proto.GAME_RESULT and len(payload) == 1:
            self.winner = proto.parse_game_result(payload)['winner']
            message = MatchResult()
            message.header.stamp = rospy.Time.now()
            message.winner = self.winner
            self.match_result_publisher.publish(message)
        elif command == proto.GAME_ROBOT_HP and len(payload) == 24:
            self.hp = proto.parse_game_robot_hp(payload)
            self.ally_base_hp = self.hp['ally_base_hp']
            self.enemy_base_hp = self.hp['enemy_base_hp']
            # 红方时 R 路是己方前哨站，蓝方时 B 路为己方。
            if self.self_color == 2:
                self.ally_outpost_hp = self.hp['outpost_r_hp']
                self.enemy_outpost_hp = self.hp['outpost_b_hp']
            else:
                self.ally_outpost_hp = self.hp['outpost_b_hp']
                self.enemy_outpost_hp = self.hp['outpost_r_hp']
            self.ally_control_degree = self.hp['ally_control_degree']
            self.enemy_control_degree = self.hp['enemy_control_degree']
            if self.game_progress == 4 and self.enable_decisions:
                if (self.ally_outpost_hp < self.outpost_hp_threshold
                        and self.vulnerated < 1):
                    self.vulnerated = 1
                elif (self.ally_base_hp < self.base_hp_threshold
                      and self.vulnerated < 2):
                    self.vulnerated = 2
        elif command == proto.REFEREE_WARNING and len(payload) == 3:
            self.warning = proto.parse_referee_warning(payload)
        elif command == proto.DART_INFO and len(payload) == 3:
            dart = proto.parse_dart_info(payload)
            target_changed = dart['dart_target'] != self.previous_dart_target
            self.previous_dart_target = dart['dart_target']
            self.dart = dart
            if (target_changed and self.dart_trigger_enabled
                    and self.game_progress == 4 and self.vulnerability > 0):
                self.trigger_double_vulnerability()
        elif command == proto.ROBOT_STATUS and len(payload) >= 1:
            status = proto.parse_robot_status(payload)
            self.robot_id = status['robot_id']
            self.robot_level = status['robot_level']
            self.robot_current_hp = status['robot_current_hp']
            self.robot_maximum_hp = status['robot_maximum_hp']
            self.shooter_barrel_heat_limit = status['shooter_barrel_heat_limit']
            self.chassis_power_limit = status['chassis_power_limit']
            self.bullet_speed_limit = status['bullet_speed_limit']
            self.update_self_color()
            self.publish_match_info()
        elif command == proto.RADAR_MARK and len(payload) == 2:
            self.mark_progress = proto.parse_radar_mark(payload)['mark_progress']
        elif command == proto.RADAR_INFO and len(payload) == 8:
            info = proto.parse_radar_info(payload)
            if info['vulnerability'] > self.vulnerability:
                self.command_vulnerability = min(2, self.command_vulnerability + 1)
            if info['encrypt_level'] > self.encrypt_level:
                self.password_retries = 0
            self.vulnerability = info['vulnerability']
            self.vulnerating = bool(info['vulnerating'])
            self.encrypt_level = info['encrypt_level']
            self.encrypt_changeable = bool(info['encrypt_changeable'])
            self.armor_fortify_active = bool(info['armor_fortify_active'])
            self.armor_fortify_remaining = info['armor_fortify_remaining']
            self.fortify_center_x = info['fortify_center_x']
            self.fortify_center_y = info['fortify_center_y']
            self.fortify_radius = info['fortify_radius']
        elif command == proto.ROBOT_INTERACTION and len(payload) >= 6:
            interaction = proto.parse_interaction(payload)
            self.last_interaction_cmd = interaction['data_cmd_id']
            self.last_interaction_sender = interaction['sender_id']
            if 'positions' in interaction:
                self.sentry_positions = interaction['positions']
                self.sentry_position_time = time.monotonic()
            message = RobotInteraction()
            message.header.stamp = rospy.Time.now()
            message.data_cmd_id = interaction['data_cmd_id']
            message.sender_id = interaction['sender_id']
            message.receiver_id = interaction['receiver_id']
            message.payload = list(interaction['payload'])
            self.interaction_publisher.publish(message)
        elif command == proto.RADIO_PASSWORD and len(payload) >= 6:
            self.guessed_password = list(payload[:6])
            self.password_retries = 3
        else:
            if command not in self.unsupported_commands:
                self.unsupported_commands.add(command)
                rospy.logwarn('referee: unsupported or malformed command 0x%04x (%d bytes)',
                              command, len(payload))

    def consume(self, chunk):
        self.pending_bytes.extend(chunk)
        while self.pending_bytes:
            start = self.pending_bytes.find(b'\xa5')
            if start < 0:
                self.pending_bytes.clear()
                return
            del self.pending_bytes[:start]
            if len(self.pending_bytes) < 5:
                return
            length = int.from_bytes(self.pending_bytes[1:3], 'little')
            frame_length = 9 + length
            if length > 118 or header_checksum(self.pending_bytes[:4]) != self.pending_bytes[4]:
                del self.pending_bytes[0]
                continue
            if len(self.pending_bytes) < frame_length:
                return
            frame = bytes(self.pending_bytes[:frame_length])
            decoded = proto.decode_frame(frame)
            if decoded is None:
                del self.pending_bytes[0]
                continue
            self.received_frames += 1
            self.dispatch(*decoded)
            del self.pending_bytes[:frame_length]

    # ---------- 坐标与状态发布 ----------
    def map_to_field(self, x, y):
        dx = x - self.field_to_map_x
        dy = y - self.field_to_map_y
        field_x = self.map_to_field_cos * dx + self.map_to_field_sin * dy
        field_y = -self.map_to_field_sin * dx + self.map_to_field_cos * dy
        if self.self_color == 0 and self.mirror_when_self_blue:
            field_x = self.field_length - field_x
            field_y = self.field_width - field_y
        return field_x, field_y

    def publish_match_info(self):
        message = MatchInfo()
        message.self_color = self.self_color
        message.match_time = self.stage_remain_time if self.game_progress else -200
        self.match_info_publisher.publish(message)

    def publish_state(self):
        message = RefereeState()
        message.header.stamp = rospy.Time.now()
        message.robot_id = self.robot_id
        message.self_color = self.self_color
        message.robot_level = self.robot_level
        message.robot_current_hp = self.robot_current_hp
        message.robot_maximum_hp = self.robot_maximum_hp
        message.shooter_barrel_heat_limit = self.shooter_barrel_heat_limit
        message.chassis_power_limit = self.chassis_power_limit
        message.bullet_speed_limit = self.bullet_speed_limit
        message.game_type = self.game_type
        message.game_progress = self.game_progress
        message.stage_remain_time = self.stage_remain_time
        message.sync_timestamp = self.sync_timestamp
        message.winner = self.winner
        message.ally_1_hp = self.hp.get('ally_1_hp', 0)
        message.ally_3_hp = self.hp.get('ally_3_hp', 0)
        message.ally_4_hp = self.hp.get('ally_4_hp', 0)
        message.ally_7_hp = self.hp.get('ally_7_hp', 0)
        message.damage_difference = self.hp.get('damage_difference', 0)
        message.ally_outpost_hp = self.ally_outpost_hp
        message.ally_base_hp = self.ally_base_hp
        message.enemy_outpost_hp = self.enemy_outpost_hp
        message.enemy_base_hp = self.enemy_base_hp
        message.ally_control_degree = self.ally_control_degree
        message.enemy_control_degree = self.enemy_control_degree
        message.vulnerability = self.vulnerability
        message.vulnerating = self.vulnerating
        message.encrypt_level = self.encrypt_level
        message.encrypt_changeable = self.encrypt_changeable
        message.armor_fortify_active = self.armor_fortify_active
        message.armor_fortify_remaining = self.armor_fortify_remaining
        message.fortify_center_x = self.fortify_center_x
        message.fortify_center_y = self.fortify_center_y
        message.fortify_radius = self.fortify_radius
        message.mark_progress = self.mark_progress
        for key, value in self.dart.items():
            setattr(message, key, value)
        for key, value in self.warning.items():
            setattr(message, key, value)
        message.double_vulnerability_triggered = self.vulnerated
        message.double_vulnerability_sent = self.command_vulnerability
        message.password_retries = self.password_retries
        message.last_interaction_cmd = self.last_interaction_cmd
        message.last_interaction_sender = self.last_interaction_sender
        self.state_publisher.publish(message)
        self.publish_match_info()

    def publish_status(self):
        status = DiagnosticStatus()
        status.name = 'referee link'
        status.hardware_id = self.device
        if self.descriptor is None:
            status.level, status.message = DiagnosticStatus.ERROR, 'disconnected'
        else:
            status.level, status.message = DiagnosticStatus.OK, 'connected'
        status.values = [
            KeyValue('received_frames', str(self.received_frames)),
            KeyValue('minimap_frames_written', str(self.minimap_frames_written)),
            KeyValue('robot_id', str(self.robot_id)),
            KeyValue('self_color', str(self.self_color)),
            KeyValue('vulnerated', str(self.vulnerated)),
            KeyValue('command_vulnerability', str(self.command_vulnerability)),
            KeyValue('password_retries', str(self.password_retries)),
            KeyValue('unsupported_commands',
                     ','.join(f'0x{value:04x}' for value in sorted(self.unsupported_commands))),
        ]
        message = DiagnosticArray()
        message.header.stamp = rospy.Time.now()
        message.status = [status]
        self.status_publisher.publish(message)

    # ---------- 主动发送 ----------
    def field_coordinates(self):
        """返回 24 个 uint16（12 对方 + 12 己方），单位厘米。"""
        if self.self_color not in (0, 2) or self.fusion_targets is None:
            return None
        if time.monotonic() - self.fusion_time > self.position_timeout:
            return None
        coordinates = [0] * 24
        for target in self.fusion_targets.targets:
            if not target.valid or target.observation_age_seconds > self.position_timeout:
                continue
            field_x, field_y = self.map_to_field(target.x_m, target.y_m)
            slot = target.target_id % 6
            is_opponent = (target.target_id >= 6) != (self.self_color == 2)
            base = 0 if is_opponent else 12
            coordinates[base + 2 * slot] = max(0, min(65535, round(field_x * 100.0)))
            coordinates[base + 2 * slot + 1] = max(0, min(65535, round(field_y * 100.0)))
        if (self.sentry_positions is not None
                and time.monotonic() - self.sentry_position_time <= self.sentry_position_timeout):
            for slot in range(6):
                x_cm = round(self.sentry_positions[2 * slot] * 100.0)
                y_cm = round(self.sentry_positions[2 * slot + 1] * 100.0)
                if x_cm or y_cm:
                    coordinates[12 + 2 * slot] = max(0, min(65535, x_cm))
                    coordinates[12 + 2 * slot + 1] = max(0, min(65535, y_cm))
        return coordinates if any(coordinates) else None

    def draw_markers(self, coordinates):
        markers = MarkerArray()
        for slot in range(12):
            marker = Marker()
            marker.header.frame_id = self.field_frame
            marker.header.stamp = rospy.Time.now()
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

    def send(self, frame):
        if self.descriptor is None:
            return False
        try:
            if os.write(self.descriptor, frame) != len(frame):
                raise OSError('short write')
            self.sequence = (self.sequence + 1) % 256
            return True
        except (OSError, termios.error) as error:
            rospy.logwarn_throttle(5.0, '裁判串口写入失败：%s', error)
            self.close()
            self.next_connection = time.monotonic() + self.retry_delay
            return False

    def send_radar_command(self):
        if not self.enable_decisions or self.game_progress != 4 or not self.robot_id:
            return
        if not (self.vulnerability > 0 or self.encrypt_changeable
                or self.password_retries > 0 or self.armor_fortify_counter > 0):
            return
        radar_command = min(self.vulnerated, self.command_vulnerability)
        password_command = 0
        password = [0] * 6
        if self.password_retries > 0:
            password_command = 2
            password = self.guessed_password
            self.password_retries -= 1
        elif self.encrypt_changeable:
            password_command = 1
            password = proto.generate_password(6)
        frame = proto.build_radar_command(
            self.robot_id, radar_command, password_command, password,
            self.armor_fortify_counter, self.request_fortify_center_x,
            self.request_fortify_center_y, self.sequence)
        self.send(frame)

    def send_sentry_positions(self):
        if not self.enable_sentry_positions or not self.robot_id:
            return
        if self.self_color not in (0, 2) or self.fusion_targets is None:
            return
        if time.monotonic() - self.fusion_time > self.position_timeout:
            return
        positions = [0.0] * 12
        for target in self.fusion_targets.targets:
            if not target.valid or target.observation_age_seconds > self.position_timeout:
                continue
            # 只发送“对方”位置给己方哨兵。
            if (target.target_id >= 6) == (self.self_color == 2):
                continue
            slot = target.target_id % 6
            field_x, field_y = self.map_to_field(target.x_m, target.y_m)
            positions[2 * slot], positions[2 * slot + 1] = field_x, field_y
        if not any(positions):
            return
        frame = proto.build_sentry_positions(
            self.robot_id, self.team(), positions, self.sequence,
            self.sentry_robot_number)
        self.send(frame)

    def close(self):
        if self.descriptor is not None:
            os.close(self.descriptor)
            self.descriptor = None

    def run(self):
        next_status = 0.0
        next_state = 0.0
        next_report = 0.0
        next_command = 0.0
        next_sentry = 0.0
        try:
            while not rospy.is_shutdown():
                now = time.monotonic()
                if self.descriptor is None and now >= self.next_connection:
                    try:
                        if os.path.exists(self.device) and os.path.exists(
                                rospy.get_param('radio/device', '/dev/ttyUSB0')) \
                                and os.path.samefile(self.device, rospy.get_param(
                                    'radio/device', '/dev/ttyUSB0')):
                            raise OSError('裁判口与只读无线电接收口指向同一设备')
                        self.descriptor = open_serial_port(
                            self.device, os.O_RDWR, self.serial_speed)
                    except (OSError, termios.error) as error:
                        rospy.logwarn_throttle(5.0, '裁判串口打开失败：%s', error)
                        self.next_connection = now + self.retry_delay

                if self.descriptor is not None:
                    try:
                        readable, _, _ = select.select([self.descriptor], [], [], 0.01)
                        if readable:
                            chunk = os.read(self.descriptor, 4096)
                            if not chunk:
                                raise OSError('end of serial input')
                            self.consume(chunk)
                    except (OSError, termios.error) as error:
                        rospy.logwarn_throttle(5.0, '裁判串口读取失败：%s', error)
                        self.close()
                        self.pending_bytes.clear()
                        self.next_connection = time.monotonic() + self.retry_delay

                now = time.monotonic()
                if now >= next_status:
                    self.publish_status()
                    next_status = now + 1.0
                if now >= next_state:
                    self.publish_state()
                    next_state = now + self.state_period
                if now >= next_report:
                    coordinates = self.field_coordinates()
                    self.draw_markers(coordinates)
                    if coordinates is not None and self.send(proto.build_minimap(coordinates, self.sequence)):
                        self.minimap_frames_written += 1
                    next_report = now + self.report_period
                if now >= next_command:
                    self.send_radar_command()
                    next_command = now + self.command_period
                if now >= next_sentry:
                    self.send_sentry_positions()
                    next_sentry = now + self.sentry_period
                time.sleep(0.005)
        finally:
            self.close()


if __name__ == '__main__':
    rospy.init_node('referee_link')
    RefereeLink().run()
