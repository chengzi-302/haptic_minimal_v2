"""Run in Thonny's local Python to read the STM32 torque stream."""

import serial
from serial.tools import list_ports


def main():
    ports = sorted(list_ports.comports())
    if len(ports) == 1:
        port = ports[0].device
    else:
        for item in ports:
            print(f"{item.device}  {item.description}")
        port = input("输入 USB 转串口的端口名（例如 COM5）：").strip().upper()
        if not port:
            return

    try:
        with serial.Serial(port, baudrate=115200, timeout=1) as connection:
            print(f"正在从 {port} 读取力矩（N·m）。按 Thonny 的停止按钮结束。")
            while True:
                line = connection.readline()
                if line.startswith(b"TORQUE,") and line.endswith(b"\n"):
                    print(line.decode("ascii", errors="replace").strip())
    except serial.SerialException as error:
        print(f"串口连接失败：{error}")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
