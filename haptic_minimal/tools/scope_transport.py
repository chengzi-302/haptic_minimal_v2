"""Background discovery and receive-only transports for the torque/angle scope."""

import asyncio
from collections import deque
from threading import Lock

from PyQt5.QtCore import QThread, pyqtSignal

from read_torque_angle import DecodeStats, decode_frames


SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NOTIFY_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
MAX_PENDING_SAMPLES = 10_000


class _Worker(QThread):
    error = pyqtSignal(str)

    def __init__(self, mode):
        super().__init__()
        self.mode = mode

    def run(self):
        try:
            if self.mode == "com":
                self._com()
            else:
                asyncio.run(self._until_interrupted())
        except Exception as exc:
            if not self.isInterruptionRequested():
                self.error.emit(f"通信失败：{exc or '设备响应超时'}")

    async def _until_interrupted(self):
        # Keep discovery, GATT calls and cancellation on the same event loop.
        task = asyncio.create_task(self._ble())
        while not task.done() and not self.isInterruptionRequested():
            await asyncio.wait({task}, timeout=0.05)
        if not task.done():
            task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            if not self.isInterruptionRequested():
                raise


class ScanWorker(_Worker):
    devices = pyqtSignal(list)

    def _com(self):
        from serial.tools import list_ports

        ports = sorted(list_ports.comports())
        self.devices.emit([(f"{p.device}  {p.description}", p.device) for p in ports])

    async def _ble(self):
        from bleak import BleakScanner

        # Some UART modules advertise their name but omit the service UUID.
        found = await asyncio.wait_for(
            BleakScanner.discover(timeout=4.0, return_adv=True), timeout=12.0
        )
        choices = []
        for device, advertisement in found.values():
            name = advertisement.local_name or device.name or "未命名设备"
            choices.append((f"{name}  ·  {device.address}", device))
        self.devices.emit(sorted(choices, key=lambda item: item[0].casefold()))


class StreamWorker(_Worker):
    connected = pyqtSignal()

    def __init__(self, mode, target, service_uuid=SERVICE_UUID, notify_uuid=NOTIFY_UUID):
        super().__init__(mode)
        self.target = target
        self.service_uuid = service_uuid
        self.notify_uuid = notify_uuid
        self._buffer = bytearray()
        self._pending = deque(maxlen=MAX_PENDING_SAMPLES)
        self._count = 0
        self._stats = DecodeStats()
        self._lock = Lock()

    def _receive(self, data):
        with self._lock:
            self._buffer.extend(data)
            batch = list(decode_frames(self._buffer, self._stats))
            self._pending.extend(batch)
            self._count += len(batch)

    def take_samples(self):
        """Return the first valid frame index, pending samples and total CRC failures."""
        with self._lock:
            first = self._count - len(self._pending)
            samples = list(self._pending)
            self._pending.clear()
            return first, samples, self._stats.crc_errors

    def _com(self):
        import serial

        with serial.Serial(self.target, baudrate=460800, bytesize=serial.EIGHTBITS,
                           parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                           timeout=0.05) as port:
            if self.isInterruptionRequested():
                return
            self.connected.emit()
            while not self.isInterruptionRequested():
                data = port.read(min(4096, port.in_waiting or 1))
                if data:
                    self._receive(data)

    async def _ble(self):
        from bleak import BleakClient

        disconnected = asyncio.Event()
        client = BleakClient(self.target, disconnected_callback=lambda _: disconnected.set())
        try:
            await asyncio.wait_for(client.connect(), timeout=15)
            service = client.services.get_service(self.service_uuid)
            if service is None:
                raise RuntimeError(f"设备未提供所选服务 {self.service_uuid}，请核对模块的服务 UUID。")
            characteristic = service.get_characteristic(self.notify_uuid)
            if characteristic is None or not {"notify", "indicate"}.intersection(characteristic.properties):
                raise RuntimeError("设备未提供所选通知通道，请核对模块的接收 Notify UUID。")
            await asyncio.wait_for(
                client.start_notify(characteristic, lambda _, data: self._receive(data)),
                timeout=10,
            )
            self.connected.emit()
            await disconnected.wait()
            raise RuntimeError("蓝牙设备已断开连接。")
        finally:
            if client.is_connected:
                await asyncio.wait_for(client.disconnect(), timeout=4)
