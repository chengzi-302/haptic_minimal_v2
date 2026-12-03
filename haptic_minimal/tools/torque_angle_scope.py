"""Live torque and handle-angle plots for the STM32 CRC-protected stream."""

import sys
import time
from collections import deque
from pathlib import Path
from uuid import UUID

import numpy as np
import pyqtgraph as pg
from PyQt5 import QtCore, QtGui, QtWidgets as W

from scope_transport import NOTIFY_UUID, SERVICE_UUID, ScanWorker, StreamWorker


SAMPLE_HZ = 1000
WINDOW_SECONDS = 10
HISTORY_SIZE = SAMPLE_HZ * WINDOW_SECONDS + 1
TORQUE_COLOR = "#315fc1"
ANGLE_COLOR = "#10796c"


class ChannelPlot(W.QFrame):
    def __init__(self, title, unit, color, show_time_axis):
        super().__init__()
        self.setObjectName("panel")
        self.unit = unit
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(16, 9, 16, 8)
        layout.setSpacing(2)
        heading = W.QHBoxLayout()
        label = W.QLabel(title)
        label.setObjectName("plotTitle")
        heading.addWidget(label)
        heading.addStretch()
        self.value = W.QLabel()
        self.value.setStyleSheet(f"color: {color}; font: bold 19px 'Consolas';")
        self.show_value(float("nan"))
        heading.addWidget(self.value)
        layout.addLayout(heading)

        self.plot = pg.PlotWidget(background="w")
        self.plot.showGrid(x=True, y=True, alpha=0.16)
        self.plot.setMouseEnabled(x=False, y=False)
        self.plot.getPlotItem().hideButtons()
        self.plot.getViewBox().setDefaultPadding(0.08)
        for side in ("left", "bottom"):
            axis = self.plot.getAxis(side)
            axis.setPen("#a9b6c6")
            axis.setTextPen("#56677b")
            axis.enableAutoSIPrefix(False)
        self.plot.getAxis("left").setWidth(65)
        if show_time_axis:
            self.plot.setLabel("bottom", "采样时间", units="s")
        else:
            self.plot.getAxis("bottom").setStyle(showValues=False)
        self.curve = self.plot.plot(pen=pg.mkPen(color, width=1.5), connect="finite")
        layout.addWidget(self.plot, 1)

    def show_value(self, value):
        text = f"{value:.3f}" if np.isfinite(value) else "—"
        self.value.setText(f"{text} {self.unit}")


class ScopeWindow(W.QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("手柄力矩与角度")
        self.resize(960, 700)
        self.setMinimumSize(700, 480)
        self.scan = None
        self.stream = None
        self.connected = False
        self.stopping = False
        self.closing = False
        self.service_uuid = SERVICE_UUID
        self.notify_uuid = NOTIFY_UUID
        self.times = deque(maxlen=HISTORY_SIZE)
        self.torque = deque(maxlen=HISTORY_SIZE)
        self.angle = deque(maxlen=HISTORY_SIZE)
        self.next_index = 0
        self.rate_index = 0
        self.rate_tick = 0.0

        root = W.QVBoxLayout(self)
        root.setContentsMargins(22, 16, 22, 16)
        root.setSpacing(10)
        header = W.QHBoxLayout()
        title = W.QLabel("手柄力矩与角度")
        title.setObjectName("title")
        header.addWidget(title)
        header.addStretch()
        self.status = W.QLabel("未连接")
        self.status.setObjectName("status")
        header.addWidget(self.status)
        root.addLayout(header)

        controls = W.QFrame()
        controls.setObjectName("panel")
        bar = W.QHBoxLayout(controls)
        bar.setContentsMargins(12, 10, 12, 10)
        self.mode = W.QComboBox()
        self.mode.addItem("串口 (COM)", "com")
        self.mode.addItem("蓝牙直连 (BLE)", "ble")
        self.device = W.QComboBox()
        self.device.setMinimumContentsLength(14)
        self.device.setSizeAdjustPolicy(W.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.scan_btn = W.QPushButton()
        self.uuid_btn = W.QPushButton("UUID 设置")
        self.connect_btn = W.QPushButton()
        self.connect_btn.setObjectName("primary")
        for label, widget in (("连接方式", self.mode), ("设备", self.device)):
            bar.addWidget(W.QLabel(label))
            bar.addWidget(widget, 1 if widget is self.device else 0)
        bar.addWidget(self.scan_btn)
        bar.addWidget(self.uuid_btn)
        bar.addWidget(self.connect_btn)
        root.addWidget(controls)
        self.notice = W.QLabel()
        self.notice.setWordWrap(True)
        self.notice.setStyleSheet("color: #87521d;")
        self.notice.hide()
        root.addWidget(self.notice)

        self.torque_plot = ChannelPlot("力矩", "N·m", TORQUE_COLOR, False)
        self.angle_plot = ChannelPlot("相对角度", "°", ANGLE_COLOR, True)
        root.addWidget(self.torque_plot, 1)
        root.addWidget(self.angle_plot, 1)
        self.torque_plot.plot.setXLink(self.angle_plot.plot)
        self.angle_plot.plot.setXRange(0, WINDOW_SECONDS, padding=0)

        self.mode.currentIndexChanged.connect(self.mode_changed)
        self.device.currentIndexChanged.connect(self.sync_controls)
        self.scan_btn.clicked.connect(self.start_scan)
        self.uuid_btn.clicked.connect(self.edit_uuids)
        self.connect_btn.clicked.connect(self.toggle_connection)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.update_plots)
        self.timer.start(33)
        self.sync_controls()
        QtCore.QTimer.singleShot(0, self.start_scan)

    def sync_controls(self):
        idle = self.scan is None and self.stream is None and not self.closing
        ble = self.mode.currentData() == "ble"
        self.mode.setEnabled(idle)
        self.device.setEnabled(idle)
        self.scan_btn.setEnabled(idle)
        self.scan_btn.setText("扫描蓝牙" if ble else "刷新串口")
        self.uuid_btn.setVisible(ble)
        self.uuid_btn.setEnabled(idle)
        text = "断开" if self.connected else ("取消连接" if self.stream else "连接")
        self.connect_btn.setText(text)
        self.connect_btn.setEnabled(
            not self.stopping and not self.closing and
            (self.stream is not None or (idle and self.device.currentData() is not None))
        )

    def message(self, text=""):
        self.notice.setText(text)
        self.notice.setVisible(bool(text))

    def mode_changed(self):
        self.device.clear()
        self.message()
        self.status.setText("未连接")
        self.sync_controls()
        if self.mode.currentData() == "com":
            self.start_scan()
        else:
            self.message("点击“扫描蓝牙”，选择手柄的透传模块。")

    def start_scan(self):
        if self.scan or self.stream or self.closing:
            return
        self.message()
        self.status.setText("正在查找设备…")
        self.scan = ScanWorker(self.mode.currentData())
        self.scan.devices.connect(self.show_devices)
        self.scan.error.connect(self.message)
        self.scan.finished.connect(self.scan_finished)
        self.sync_controls()
        self.scan.start()

    def show_devices(self, choices):
        selected = self.device.currentText()
        self.device.clear()
        for label, target in choices:
            self.device.addItem(label, target)
        index = self.device.findText(selected)
        if index >= 0:
            self.device.setCurrentIndex(index)
        if not choices:
            self.message("没有找到蓝牙设备，请确认模块已上电再扫描。" if self.mode.currentData() == "ble"
                         else "没有找到串口。请连接 USB 转串口，或先在 Windows 配对蓝牙串口。")

    def scan_finished(self):
        self.scan.deleteLater()
        self.scan = None
        self.status.setText("未连接")
        self.sync_controls()
        if self.closing:
            self.close()

    def edit_uuids(self):
        dialog = W.QDialog(self)
        dialog.setWindowTitle("BLE 透传 UUID")
        form = W.QFormLayout(dialog)
        service = W.QLineEdit(self.service_uuid)
        notify = W.QLineEdit(self.notify_uuid)
        service.setMinimumWidth(310)
        form.addRow("透传服务", service)
        form.addRow("接收通知", notify)
        buttons = W.QDialogButtonBox(W.QDialogButtonBox.Ok | W.QDialogButtonBox.Cancel)
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        form.addRow(buttons)
        if dialog.exec_() == W.QDialog.Accepted:
            try:
                self.service_uuid, self.notify_uuid = (str(UUID(field.text().strip()))
                                                       for field in (service, notify))
                self.message()
            except ValueError:
                self.message("请输入模块的完整 128 位 UUID。")

    def toggle_connection(self):
        if self.stream:
            self.stopping = True
            self.status.setText("正在断开…")
            self.stream.requestInterruption()
        else:
            target = self.device.currentData()
            if target is None:
                return
            self.message()
            self.status.setText("正在连接…")
            self.stream = StreamWorker(self.mode.currentData(), target, self.service_uuid, self.notify_uuid)
            self.stream.connected.connect(self.stream_opened)
            self.stream.error.connect(self.message)
            self.stream.finished.connect(self.stream_finished)
            self.stream.start()
        self.sync_controls()

    def stream_opened(self):
        if self.stopping or self.closing:
            return
        self.connected = True
        self.times.clear()
        self.torque.clear()
        self.angle.clear()
        for channel in (self.torque_plot, self.angle_plot):
            channel.curve.setData([], [])
            channel.show_value(float("nan"))
        self.angle_plot.plot.setXRange(0, WINDOW_SECONDS, padding=0)
        self.next_index = self.rate_index = 0
        self.rate_tick = time.monotonic()
        self.status.setText("已连接 · 等待数据 · CRC 错误 0")
        self.sync_controls()

    def stream_finished(self):
        self.update_plots()
        self.stream.deleteLater()
        self.stream = None
        self.connected = self.stopping = False
        self.status.setText("已断开")
        self.sync_controls()
        if self.closing:
            self.close()

    def update_plots(self):
        if not self.connected:
            return
        first, batch, crc_errors = self.stream.take_samples()
        if batch:
            if self.times and first != self.next_index:
                self.times.append((first - 1) / SAMPLE_HZ)
                self.torque.append(float("nan"))
                self.angle.append(float("nan"))
            self.next_index = first + len(batch)
            self.times.extend(i / SAMPLE_HZ for i in range(first, self.next_index))
            torques, angles = zip(*batch)
            self.torque.extend(torques)
            self.angle.extend(angles)
            x = np.fromiter(self.times, dtype=float)
            for channel, values in ((self.torque_plot, self.torque), (self.angle_plot, self.angle)):
                channel.curve.setData(x, np.fromiter(values, dtype=float))
                channel.show_value(values[-1])
            right = max(WINDOW_SECONDS, x[-1])
            self.angle_plot.plot.setXRange(right - WINDOW_SECONDS, right, padding=0)
        now = time.monotonic()
        elapsed = now - self.rate_tick
        if elapsed >= 1 and not self.stopping:
            rate = (self.next_index - self.rate_index) / elapsed
            self.status.setText(f"已连接 · 有效 {rate:.0f} 帧/秒 · CRC 错误 {crc_errors}")
            self.rate_tick, self.rate_index = now, self.next_index

    def closeEvent(self, event):
        if self.scan or self.stream:
            self.closing = True
            for worker in (self.scan, self.stream):
                if worker:
                    worker.requestInterruption()
            self.status.setText("正在关闭…")
            self.sync_controls()
            event.ignore()
        else:
            event.accept()


def main():
    # Qt 5's default wheel plugin path can lose non-ASCII characters on Windows.
    wheel_plugins = Path(QtCore.__file__).parent / "Qt5" / "plugins"
    if wheel_plugins.is_dir():
        QtCore.QCoreApplication.addLibraryPath(str(wheel_plugins))
    W.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling)
    app = W.QApplication(sys.argv)
    app.setFont(QtGui.QFont("Microsoft YaHei UI", 10))
    app.setStyleSheet("""
        QWidget { background: #f4f6f9; color: #213248; }
        QFrame#panel { background: white; border: 1px solid #dbe2e9; border-radius: 8px; }
        QLabel { background: transparent; }
        QLabel#title { font-size: 23px; font-weight: bold; }
        QLabel#plotTitle { font-size: 16px; font-weight: bold; }
        QLabel#status { color: #465e75; }
        QPushButton, QComboBox, QLineEdit { background: white; border: 1px solid #bac7d5;
            border-radius: 4px; padding: 4px 8px; min-height: 21px; }
        QPushButton:hover { background: #edf3fa; }
        QPushButton#primary { background: #294f85; color: white; padding: 4px 15px; }
        QPushButton:disabled, QComboBox:disabled, QPushButton#primary:disabled {
            background: #f0f2f5; color: #89949e; }
    """)
    window = ScopeWindow()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
