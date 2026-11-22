# 来源：radar_station_2027/messenger.h/.cpp 的帧布局与 CRC，适配本项目 ROS 1 节点。
"""2027 裁判/无线电协议编解码；不依赖 ROS，便于伪串口测试复用。"""
import random
import struct

from .protocol import frame_checksum, header_checksum

GAME_STATUS = 0x0001
GAME_RESULT = 0x0002
GAME_ROBOT_HP = 0x0003
REFEREE_WARNING = 0x0104
DART_INFO = 0x0105
ROBOT_STATUS = 0x0201
RADAR_MARK = 0x020C
RADAR_INFO = 0x020E
ROBOT_INTERACTION = 0x0301
RADAR_MAP = 0x0305
RADIO_POSITION = 0x0A01
RADIO_HP = 0x0A02
RADIO_AMMO = 0x0A03
RADIO_TEAM_STATUS = 0x0A04
RADIO_BUFFS = 0x0A05
RADIO_PASSWORD = 0x0A06

INTERACTION_ALLY_POSITION = 0x0279
RADAR_COMMAND = 0x0121
SENTRY_POSITIONS = 0x0297
REFEREE_RECEIVER_ID = 0x8080

PASSWORD_ALPHABET = (0x5A, 0x55, 0x33, 0x30, 0x6F)


def encode_frame(cmd_id, payload, sequence):
    """header(5) + cmd(2) + payload + CRC16(2)。"""
    header = struct.pack('<BHB', 0xA5, len(payload), sequence & 0xFF)
    frame = header + bytes([header_checksum(header)]) + struct.pack('<H', cmd_id) + payload
    return frame + struct.pack('<H', frame_checksum(frame))


def decode_frame(frame):
    """校验完整帧，返回 (cmd_id, payload)；失败返回 None。"""
    if len(frame) < 9 or frame[0] != 0xA5:
        return None
    length = int.from_bytes(frame[1:3], 'little')
    if len(frame) != 9 + length:
        return None
    if header_checksum(frame[:4]) != frame[4]:
        return None
    if int.from_bytes(frame[-2:], 'little') != frame_checksum(frame[:-2]):
        return None
    return int.from_bytes(frame[5:7], 'little'), frame[7:-2]


def parse_game_status(payload):
    game_type_and_progress, remain, sync = struct.unpack('<BHQ', payload)
    return {'game_type': game_type_and_progress & 0x0F,
            'game_progress': game_type_and_progress >> 4,
            'stage_remain_time': remain, 'sync_timestamp': sync}


def parse_game_result(payload):
    return {'winner': payload[0]}


def parse_game_robot_hp(payload):
    fields = struct.unpack('<HHHHhHHHHHHH', payload)
    names = ('ally_1_hp', 'reserved', 'ally_3_hp', 'ally_4_hp', 'damage_difference',
             'ally_7_hp', 'outpost_r_hp', 'ally_base_hp', 'outpost_b_hp',
             'enemy_base_hp', 'ally_control_degree', 'enemy_control_degree')
    return dict(zip(names, fields))


def parse_referee_warning(payload):
    level, robot_id, count = struct.unpack('<BBB', payload)
    return {'warning_level': level, 'warning_robot_id': robot_id, 'warning_count': count}


def parse_dart_info(payload):
    remaining, word = struct.unpack('<BH', payload)
    return {'dart_remaining_time': remaining, 'dart_shot': word & 0x7,
            'dart_count': (word >> 3) & 0x7, 'dart_target': (word >> 6) & 0x7}


def parse_robot_status(payload):
    result = {'robot_id': payload[0], 'robot_level': 0, 'robot_current_hp': 0,
              'robot_maximum_hp': 0, 'shooter_barrel_heat_limit': 0,
              'chassis_power_limit': 0, 'bullet_speed_limit': 0.0}
    if len(payload) >= 17:
        (robot_id, level, current_hp, maximum_hp, _cooling, heat_limit,
         power_limit, bullet_speed) = struct.unpack_from('<BBHHHHHf', payload)
        result.update(robot_id=robot_id, robot_level=level,
                      robot_current_hp=current_hp, robot_maximum_hp=maximum_hp,
                      shooter_barrel_heat_limit=heat_limit,
                      chassis_power_limit=power_limit,
                      bullet_speed_limit=bullet_speed)
    return result


def parse_radar_mark(payload):
    return {'mark_progress': struct.unpack('<H', payload)[0]}


def parse_radar_info(payload):
    first, second = payload[0], payload[1]
    center_x, center_y, radius = struct.unpack_from('<HHH', payload, 2)
    return {'vulnerability': first & 0x3, 'vulnerating': (first >> 2) & 0x1,
            'encrypt_level': (first >> 3) & 0x3,
            'encrypt_changeable': (first >> 5) & 0x1,
            'armor_fortify_active': second & 0x1,
            'armor_fortify_remaining': (second >> 1) & 0x7,
            'fortify_center_x': center_x, 'fortify_center_y': center_y,
            'fortify_radius': radius}


def parse_interaction(payload):
    data_cmd_id, sender, receiver = struct.unpack_from('<HHH', payload)
    result = {'data_cmd_id': data_cmd_id, 'sender_id': sender,
              'receiver_id': receiver, 'payload': payload[6:]}
    if data_cmd_id == INTERACTION_ALLY_POSITION and len(payload) >= 54:
        result['positions'] = list(struct.unpack_from('<12f', payload, 6))
    return result


def parse_radio_hp(payload):
    return {'hp': list(struct.unpack('<6H', payload))}


def parse_radio_ammo(payload):
    return {'ammo': list(struct.unpack('<5H', payload))}


def parse_radio_team_status(payload):
    remaining, total, buffs, terrain = struct.unpack('<HHII', payload)
    return {'remaining_coins': remaining, 'total_coins': total,
            'active_buffs': buffs, 'terrain_and_control': terrain}


def parse_radio_buffs(payload):
    return {'buff_data': list(payload)}


def parse_radio_password(payload):
    return {'password': list(payload[:6])}


def generate_password(length=6):
    return [random.choice(PASSWORD_ALPHABET) for _ in range(length)]


def build_minimap(coordinates_cm, sequence):
    """0x0305：前 12 个 uint16 为对方，后 12 个为己方，单位厘米。"""
    return encode_frame(RADAR_MAP, struct.pack('<24H', *coordinates_cm), sequence)


def build_radar_command(robot_id, radar_cmd, password_cmd, password,
                        armor_fortify_cmd, fortify_center_x, fortify_center_y,
                        sequence):
    """0x0301/0x0121：13 字节自主决策数据。"""
    password_bytes = bytes(int(value) & 0xFF for value in password)[:6].ljust(6, b'\0')
    command = struct.pack('<BB6sBHH', int(radar_cmd) & 0xFF, int(password_cmd) & 0xFF,
                          password_bytes, int(armor_fortify_cmd) & 0xFF,
                          int(fortify_center_x) & 0xFFFF,
                          int(fortify_center_y) & 0xFFFF)
    payload = struct.pack('<HHH', RADAR_COMMAND, int(robot_id) & 0xFF,
                          REFEREE_RECEIVER_ID) + command
    return encode_frame(ROBOT_INTERACTION, payload, sequence)


def build_sentry_positions(robot_id, team, positions_meters, sequence, sentry_number=7):
    """0x0301/0x0297：向己方哨兵发送 12 个 float 坐标，单位米。"""
    receiver = (int(team) & 0x1) * 100 + int(sentry_number)
    floats = list(positions_meters)[:12] + [0.0] * max(0, 12 - len(positions_meters))
    payload = struct.pack('<HHH', SENTRY_POSITIONS, int(robot_id) & 0xFF, receiver)
    payload += struct.pack('<12f', *[float(value) for value in floats[:12]])
    return encode_frame(ROBOT_INTERACTION, payload, sequence)
