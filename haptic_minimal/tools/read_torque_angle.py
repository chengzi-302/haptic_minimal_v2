"""Read the STM32 CRC-protected torque/angle stream in Thonny with pyserial."""

import binascii
import struct
from dataclasses import dataclass


FRAME_HEADER = b"\xa5\x5a"
SAMPLES = struct.Struct("<ff")
CRC = struct.Struct("<H")
CRC_OFFSET = len(FRAME_HEADER) + SAMPLES.size
FRAME_SIZE = CRC_OFFSET + CRC.size


@dataclass
class DecodeStats:
    crc_errors: int = 0


def decode_frames(buffer, stats=None):
    """Yield verified samples, keeping partial frames for the next COM/BLE read."""
    while len(buffer) >= FRAME_SIZE:
        start = buffer.find(FRAME_HEADER)
        if start < 0:
            # A trailing A5 may be the first byte of the next header.
            keep = 1 if buffer[-1] == FRAME_HEADER[0] else 0
            del buffer[:len(buffer) - keep]
            return
        del buffer[:start]
        if len(buffer) < FRAME_SIZE:
            return
        received_crc, = CRC.unpack_from(buffer, CRC_OFFSET)
        if received_crc != binascii.crc_hqx(buffer[:CRC_OFFSET], 0xffff):
            if stats is not None:
                stats.crc_errors += 1
            # A valid header can begin inside this candidate after a lost byte.
            del buffer[:1]
            continue
        sample = SAMPLES.unpack_from(buffer, len(FRAME_HEADER))
        del buffer[:FRAME_SIZE]
        yield sample


def main():
    import serial
    from serial.tools import list_ports

    ports = sorted(list_ports.comports())
    if len(ports) == 1:
        port = ports[0].device
    else:
        for item in ports:
            print(f"{item.device}  {item.description}")
        port = input("输入 USB 转串口的端口名（例如 COM5）：").strip()
        if not port:
            return

    try:
        with serial.Serial(port, baudrate=460800, timeout=1) as connection:
            print(f"正在从 {port} 读取力矩和相对角度，nan 表示该通道采样无效。")
            buffer = bytearray()
            while True:
                buffer.extend(connection.read(connection.in_waiting or 1))
                for torque_nm, angle_deg in decode_frames(buffer):
                    print(f"力矩 {torque_nm:.3f} N·m，角度 {angle_deg:.3f} °")
    except serial.SerialException as error:
        print(f"串口连接失败：{error}")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
