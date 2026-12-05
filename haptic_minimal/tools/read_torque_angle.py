"""Read the STM32 CRC-protected torque/angle stream in Thonny with pyserial."""

import binascii
import struct
from dataclasses import dataclass


FRAME_HEADER = b"\xa5\x5a"
TIMED_HEADER = b"\xa6\x6a"
DIAG_HEADER = b"\xa7\x7a"
PWM_REPLY_HEADER = b"\xb5\x5b"
PWM_REPLY = struct.Struct("<HH")
SAMPLES = struct.Struct("<ff")
TIMED_SAMPLES = struct.Struct("<Iff")
DIAG_SAMPLES = struct.Struct("<IffHH")
CRC = struct.Struct("<H")
CRC_OFFSET = len(FRAME_HEADER) + SAMPLES.size
FRAME_SIZE = CRC_OFFSET + CRC.size
RAW_ADC_INVALID = 0xFFFF
ZERO_ADC_INVALID = 0xFFFF
ZERO_ADC_SCALE = 16.0
ADC_REFERENCE_V = 3.3
ADC_COUNTS_RANGE = 4096.0


@dataclass
class DecodeStats:
    crc_errors: int = 0


PAYLOADS = {
    FRAME_HEADER: SAMPLES,
    TIMED_HEADER: TIMED_SAMPLES,
    DIAG_HEADER: DIAG_SAMPLES,
    PWM_REPLY_HEADER: PWM_REPLY,
}


def decode_frames(buffer, stats=None, on_pwm=None, include_tick=False, include_adc=False):
    """Yield verified samples, keeping partial frames for the next COM/BLE read."""
    while len(buffer) >= 2:
        header = bytes(buffer[:2])
        if header not in PAYLOADS:
            starts = [(offset, key) for key in PAYLOADS if (offset := buffer.find(key)) >= 0]
            if not starts:
                keep = int(any(buffer[-1] == key[0] for key in PAYLOADS))
                del buffer[:len(buffer) - keep]
                return
            start, header = min(starts)
            del buffer[:start]
        payload = PAYLOADS[header]
        crc_offset = len(header) + payload.size
        size = crc_offset + CRC.size
        if len(buffer) < size:
            return
        received_crc, = CRC.unpack_from(buffer, crc_offset)
        if received_crc != binascii.crc_hqx(buffer[:crc_offset], 0xffff):
            if stats is not None:
                stats.crc_errors += 1
            # A valid header can begin inside this candidate after a lost byte.
            del buffer[:1]
            continue
        values = payload.unpack_from(buffer, len(header))
        del buffer[:size]
        if header == PWM_REPLY_HEADER:
            if on_pwm is not None:
                on_pwm(*values)
        else:
            raw_adc = None
            zero_adc = None
            zero_invalid = False
            if header == DIAG_HEADER:
                tick, torque, angle, raw_u16, zero_u16 = values
                raw_adc = None if raw_u16 == RAW_ADC_INVALID else raw_u16
                zero_invalid = zero_u16 == ZERO_ADC_INVALID
                zero_adc = None if zero_invalid else zero_u16 / ZERO_ADC_SCALE
            elif header == TIMED_HEADER:
                tick, torque, angle = values
            else:
                torque, angle = values
                tick = None
            if include_adc:
                yield (
                    (torque, angle, tick, raw_adc, zero_adc, zero_invalid)
                    if include_tick
                    else (torque, angle, raw_adc, zero_adc, zero_invalid)
                )
            else:
                yield (torque, angle, tick) if include_tick else (torque, angle)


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
                for torque_nm, angle_deg, raw_adc, zero_adc, _ in decode_frames(
                    buffer, include_adc=True
                ):
                    adc_info = ""
                    if raw_adc is not None:
                        voltage = raw_adc * ADC_REFERENCE_V / ADC_COUNTS_RANGE
                        adc_info = f"，ADC {raw_adc:4d} ({voltage:.3f} V)"
                        if zero_adc is not None:
                            adc_info += f"，N0 {zero_adc:.1f}"
                    print(f"力矩 {torque_nm:.3f} N·m，角度 {angle_deg:.3f} °{adc_info}")
    except serial.SerialException as error:
        print(f"串口连接失败：{error}")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
