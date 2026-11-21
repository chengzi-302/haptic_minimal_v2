"""Build a CRC-protected UART frame. Does not open a serial port."""
import argparse
import sys

def crc16(data: bytes) -> int:
    crc = 0xffff
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xffff
    return crc

def encode(payload: str) -> str:
    return f"{payload}*{crc16(payload.encode('ascii')):04X}\r\n"

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('payload', help='e.g. CMD,0,0,HELLO,0')
    args = parser.parse_args()
    sys.stdout.buffer.write(encode(args.payload).encode('ascii'))
