# 来源：按 radar_station_2027/RM_CRC.h 校验官方帧；本工程以 POSIX 接口配置独立串口。
import os
import termios
import tty


def header_checksum(data):
    checksum = 0xff
    for byte in data:
        checksum ^= byte
        for _ in range(8):
            high_bit = checksum & 0x80
            checksum = (checksum << 1) & 0xff
            if high_bit:
                checksum ^= 0x31
    return checksum


def frame_checksum(data):
    checksum = 0xffff
    for byte in data:
        checksum ^= byte
        for _ in range(8):
            low_bit = checksum & 1
            checksum >>= 1
            if low_bit:
                checksum ^= 0x8408
    return checksum


def open_serial_port(device, access_mode, serial_speed):
    descriptor = os.open(device, access_mode | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        tty.setraw(descriptor, termios.TCSANOW)
        attributes = termios.tcgetattr(descriptor)
        attributes[2] |= termios.CLOCAL | termios.CREAD
        attributes[2] &= ~termios.CRTSCTS
        attributes[4:6] = [serial_speed, serial_speed]
        termios.tcsetattr(descriptor, termios.TCSANOW, attributes)
    except (OSError, termios.error):
        os.close(descriptor)
        raise
    return descriptor
