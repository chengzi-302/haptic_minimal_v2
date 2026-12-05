"""Live torque and handle-angle plots for the STM32 CRC-protected stream."""

import csv
import sys
import time
from collections import deque
from pathlib import Path
from secrets import randbelow
from uuid import UUID

import numpy as np
import pyqtgraph as pg
from PyQt5 import QtCore, QtGui, QtWidgets as W

from read_torque_angle import ADC_COUNTS_RANGE, ADC_REFERENCE_V
from scope_transport import (NOTIFY_UUID, PWM_QUERY, PWM_REFRESH, PWM_REJECTED,
                             SERVICE_UUID, WRITE_UUID, ScanWorker, StreamWorker)
from torque_filter import TorqueFilter


SAMPLE_HZ = 1000
WINDOW_SECONDS = 10
HISTORY_SIZE = SAMPLE_HZ * WINDOW_SECONDS + 1
PWM_REFRESH_INTERVAL = 0.10
PWM_REPLY_TIMEOUT = 0.40
PWM_RAMP_TARGET = 300  # 30.0%, in permille
PWM_RAMP_SECONDS = 10.0
TORQUE_COLOR = "#315fc1"
ANGLE_COLOR = "#10796c"


class ChannelPlot(W.QFrame):
    def __init__(self, title, unit, color, show_time_axis, signed=False, decimals=3):
        super().__init__()
        self.setObjectName("panel")
        self.unit = unit
        self.signed = signed
        self.decimals = decimals
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(16, 9, 16, 8)
        layout.setSpacing(2)
        heading = W.QHBoxLayout()
        self.title_label = W.QLabel(title)
        self.title_label.setObjectName("plotTitle")
        heading.addWidget(self.title_label)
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

    def set_meta(self, title, unit, signed=False, decimals=3):
        self.title_label.setText(title)
        self.unit = unit
        self.signed = signed
        self.decimals = decimals

    def show_value(self, value):
        sign_prefix = "+" if self.signed else ""
        spec = f"{sign_prefix}.{self.decimals}f"
        text = format(value, spec) if np.isfinite(value) else "—"
        self.value.setText(f"{text} {self.unit}" if self.unit else text)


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
        self.write_uuid = WRITE_UUID
        self.pwm_token = randbelow(65536)
        self.pwm_pending = None
        self.pwm_limit = 0
        self.pwm_applied = 0
        self.pwm_confirmed = None
        self.pwm_next_refresh = 0.0
        self.pwm_ramp_active = False
        self.pwm_ramp_started = None
        self.times = deque(maxlen=HISTORY_SIZE)
        self.torque = deque(maxlen=HISTORY_SIZE)
        self.filtered_torque = deque(maxlen=HISTORY_SIZE)
        self.adc_raw = deque(maxlen=HISTORY_SIZE)
        self.adc_zero = deque(maxlen=HISTORY_SIZE)
        self.has_adc_telemetry = False
        self.board_zero_invalid = False
        self.torque_filter = TorqueFilter(SAMPLE_HZ)
        self.torque_display_zero = None
        self.last_sample_at = 0.0
        self.last_board_tick = None
        self.angle = deque(maxlen=HISTORY_SIZE)
        self.pwm_history = deque(maxlen=HISTORY_SIZE)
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

        pwm_panel = W.QFrame()
        pwm_panel.setObjectName("panel")
        pwm_layout = W.QVBoxLayout(pwm_panel)
        pwm_layout.setContentsMargins(12, 8, 12, 8)
        pwm_bar = W.QHBoxLayout()
        pwm_layout.addLayout(pwm_bar)
        self.pwm_input = W.QDoubleSpinBox()
        self.pwm_input.setDecimals(1)
        self.pwm_input.setSingleStep(0.1)
        self.pwm_input.setSuffix(" %")
        self.pwm_apply = W.QPushButton("应用")
        self.pwm_zero = W.QPushButton("归零")
        self.pwm_status = W.QLabel("未连接")
        self.pwm_ramp_btn = W.QPushButton("10 秒升至 30%")
        self.pwm_ramp_btn.setToolTip("板端确认归零后开始，达到 30% 后保持；点击「归零」停止")
        pwm_bar.addWidget(W.QLabel("台架 PWM（功率级断电）"))
        pwm_bar.addWidget(self.pwm_input)
        pwm_bar.addWidget(self.pwm_apply)
        pwm_bar.addWidget(self.pwm_zero)
        pwm_bar.addStretch()
        self.adc_view = W.QCheckBox("ADC 码值曲线")
        self.adc_view.setToolTip("切换上方图表为 PC4 原始 ADC 码值 (0–4095)，直接观察模拟工作点与是否削顶")
        pwm_bar.addWidget(self.adc_view)
        self.filter_enabled = W.QCheckBox("力矩滤波")
        self.filter_enabled.setChecked(True)
        self.filter_enabled.setToolTip("3 点中值与 15 Hz 低通，可切回原始力矩")
        pwm_bar.addWidget(self.filter_enabled)
        ramp_bar = W.QHBoxLayout()
        ramp_bar.addWidget(self.pwm_ramp_btn)
        ramp_bar.addWidget(self.pwm_status, 1)
        pwm_layout.addLayout(ramp_bar)
        root.addWidget(pwm_panel)
        self.notice = W.QLabel()
        self.notice.setWordWrap(True)
        self.notice.setStyleSheet("color: #87521d;")
        self.notice.hide()
        root.addWidget(self.notice)
        self.diag_banner = W.QLabel()
        self.diag_banner.setWordWrap(True)
        self.diag_banner.hide()
        root.addWidget(self.diag_banner)

        self.torque_plot = ChannelPlot("力矩", "N·m", TORQUE_COLOR, False, signed=True)
        self.angle_plot = ChannelPlot("相对角度", "°", ANGLE_COLOR, True)
        self.zero_line = pg.InfiniteLine(
            pos=0, angle=0, pen=pg.mkPen("#8796a9", style=QtCore.Qt.DashLine)
        )
        self.torque_plot.plot.addItem(self.zero_line, ignoreBounds=True)
        torque_info = W.QHBoxLayout()
        self.torque_raw_status = W.QLabel("板端原始：—")
        self.torque_zero_btn = W.QPushButton("显示归零")
        self.torque_zero_btn.setToolTip("手柄无载并静止时使用，仅扣除上位机显示偏移")
        self.export_btn = W.QPushButton("保存原始波形")
        self.export_btn.setEnabled(False)
        self.export_btn.setToolTip("导出当前窗口的板端力矩、角度、原始 ADC 码值/电压和最近确认的 PWM")
        torque_info.addWidget(self.torque_raw_status, 1)
        torque_info.addWidget(self.torque_zero_btn)
        torque_info.addWidget(self.export_btn)
        self.torque_plot.layout().insertLayout(1, torque_info)
        self.adc_status = W.QLabel("PC4 ADC：—")
        self.adc_status.setStyleSheet("color: #465e75; font-size: 12px;")
        self.torque_plot.layout().insertWidget(2, self.adc_status)
        root.addWidget(self.torque_plot, 1)
        root.addWidget(self.angle_plot, 1)
        self.torque_plot.plot.setXLink(self.angle_plot.plot)
        self.angle_plot.plot.setXRange(0, WINDOW_SECONDS, padding=0)

        self.mode.currentIndexChanged.connect(self.mode_changed)
        self.device.currentIndexChanged.connect(self.sync_controls)
        self.scan_btn.clicked.connect(self.start_scan)
        self.uuid_btn.clicked.connect(self.edit_uuids)
        self.connect_btn.clicked.connect(self.toggle_connection)
        self.pwm_apply.clicked.connect(self.apply_pwm)
        self.pwm_zero.clicked.connect(self.zero_pwm)
        self.pwm_ramp_btn.clicked.connect(self.start_pwm_ramp)
        self.adc_view.toggled.connect(self.view_mode_changed)
        self.filter_enabled.toggled.connect(self.refresh_curves)
        self.torque_zero_btn.clicked.connect(self.toggle_torque_zero)
        self.export_btn.clicked.connect(self.export_samples)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.poll_pwm)
        self.timer.timeout.connect(self.update_plots)
        self.timer.start(33)
        self.sync_controls()
        QtCore.QTimer.singleShot(0, self.start_scan)

    def view_mode_changed(self):
        self.sync_controls()
        self.refresh_curves()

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
        pwm_ready = self.connected and self.pwm_limit > 0 and not self.stopping and not self.closing
        manual_ready = pwm_ready and not self.pwm_ramp_active
        self.pwm_input.setEnabled(manual_ready)
        applying = self.pwm_pending is not None and self.pwm_pending[1] != PWM_REFRESH
        self.pwm_apply.setEnabled(manual_ready and not applying)
        self.pwm_zero.setEnabled(pwm_ready)
        self.pwm_ramp_btn.setEnabled(manual_ready and not applying and self.pwm_limit >= PWM_RAMP_TARGET)
        self.filter_enabled.setEnabled(not self.adc_view.isChecked())
        self.torque_zero_btn.setEnabled(
            self.connected and not self.stopping and not self.closing and not self.adc_view.isChecked()
        )

    def send_pwm(self, request):
        self.pwm_token = (self.pwm_token + 1) % 65536
        now = time.monotonic()
        self.pwm_pending = (self.pwm_token, request, now + PWM_REPLY_TIMEOUT)
        self.pwm_next_refresh = now + PWM_REFRESH_INTERVAL
        self.stream.send_pwm(self.pwm_token, request)
        if request != PWM_REFRESH:
            self.pwm_confirmed = None
            self.sync_controls()

    def apply_pwm(self):
        self.message()
        self.pwm_status.setText("等待板端确认…")
        self.send_pwm(round(self.pwm_input.value() * 10))

    def zero_pwm(self):
        self.pwm_ramp_active = False
        self.pwm_input.setValue(0)
        self.apply_pwm()

    def start_pwm_ramp(self):
        if not self.pwm_ramp_btn.isEnabled():
            return
        self.message()
        self.pwm_ramp_active = True
        self.pwm_ramp_started = None
        self.pwm_input.setValue(0)
        self.pwm_status.setText("自动升 PWM：等待板端确认 0.0%…")
        self.send_pwm(0)

    def probe_pwm(self):
        if self.connected and not self.stopping:
            self.pwm_status.setText("检测台架 PWM…")
            self.send_pwm(PWM_QUERY)

    def receive_pwm(self, token, value):
        if not self.connected or self.stopping or self.closing or self.pwm_pending is None:
            return
        expected, request, deadline = self.pwm_pending
        if token != expected:
            return
        now = time.monotonic()
        if now >= deadline:
            self.poll_pwm()
            return
        self.pwm_pending = None
        if request == PWM_QUERY:
            self.pwm_limit = value if 0 < value <= 1000 else 0
            self.pwm_input.setMaximum(self.pwm_limit / 10)
            self.pwm_status.setText("可手动输入" if self.pwm_limit else "固件未启用台架 PWM")
        elif value == PWM_REJECTED or value > self.pwm_limit or (self.pwm_ramp_active and value != request):
            self.pwm_applied = 0
            self.pwm_confirmed = None
            self.pwm_status.setText("板端拒绝或已超时")
            if self.pwm_ramp_active:
                self.pwm_ramp_active = False
                self.message("自动升 PWM 已停止：板端未确认请求的占空比。")
                if request != 0:
                    self.pwm_input.setValue(0)
                    self.pwm_status.setText("等待归零确认…")
                    self.send_pwm(0)
        else:
            self.pwm_applied = value
            self.pwm_confirmed = value
            self.pwm_next_refresh = now + PWM_REFRESH_INTERVAL
            if self.pwm_ramp_active:
                if self.pwm_ramp_started is None:
                    self.pwm_ramp_started = now
                self.pwm_input.setValue(value / 10)
                if value == PWM_RAMP_TARGET:
                    self.pwm_ramp_active = False
                    self.pwm_status.setText("自动升 PWM 完成 · 保持 30.0%")
                else:
                    self.pwm_status.setText(f"自动升 PWM：板端已应用 {value / 10:.1f}%")
            else:
                self.pwm_status.setText(f"板端已应用 {value / 10:.1f}%")
        self.sync_controls()

    def poll_pwm(self):
        if not self.connected or self.stopping or self.closing:
            return
        now = time.monotonic()
        if self.pwm_pending is not None:
            token, request, deadline = self.pwm_pending
            if now >= deadline:
                if self.pwm_ramp_active:
                    self.pwm_input.setValue(0)
                    self.pwm_ramp_active = False
                self.pwm_pending = None
                self.pwm_applied = 0
                self.pwm_confirmed = None
                if request == PWM_QUERY:
                    self.pwm_status.setText("未收到台架 PWM 回执")
                elif request == 0:
                    self.pwm_status.setText("归零未确认，已停止续期")
                else:
                    self.message("连续未收到 PWM 回执，已停止续期并发送归零请求。")
                    self.pwm_status.setText("等待归零确认…")
                    self.send_pwm(0)
                self.sync_controls()
            elif now >= self.pwm_next_refresh:
                # Retry the same request and token without extending its deadline.
                ramp_step_can_retry = self.pwm_ramp_active and now + PWM_REFRESH_INTERVAL < deadline
                if request in (0, PWM_REFRESH) or ramp_step_can_retry:
                    self.stream.send_pwm(token, request)
                    self.pwm_next_refresh = now + PWM_REFRESH_INTERVAL
        elif self.pwm_ramp_active and self.pwm_ramp_started is not None:
            elapsed = now - self.pwm_ramp_started
            if elapsed >= PWM_RAMP_SECONDS or now >= self.pwm_next_refresh:
                duty = min(PWM_RAMP_TARGET, int(elapsed * (PWM_RAMP_TARGET / PWM_RAMP_SECONDS)))
                if duty > self.pwm_applied:
                    self.send_pwm(duty)
        elif self.pwm_applied and now >= self.pwm_next_refresh:
            self.send_pwm(PWM_REFRESH)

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
        writer = W.QLineEdit(self.write_uuid)
        service.setMinimumWidth(310)
        form.addRow("透传服务", service)
        form.addRow("接收通知", notify)
        form.addRow("发送写入", writer)
        buttons = W.QDialogButtonBox(W.QDialogButtonBox.Ok | W.QDialogButtonBox.Cancel)
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        form.addRow(buttons)
        if dialog.exec_() == W.QDialog.Accepted:
            try:
                self.service_uuid, self.notify_uuid, self.write_uuid = (
                    str(UUID(field.text().strip())) for field in (service, notify, writer)
                )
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
            self.stream = StreamWorker(self.mode.currentData(), target, self.service_uuid,
                                       self.notify_uuid, self.write_uuid)
            self.stream.connected.connect(self.stream_opened)
            self.stream.reconnecting.connect(self.stream_reconnecting)
            self.stream.reconnected.connect(self.stream_reconnected)
            self.stream.pwm_available.connect(self.probe_pwm)
            self.stream.pwm_reply.connect(self.receive_pwm)
            self.stream.error.connect(self.message)
            self.stream.finished.connect(self.stream_finished)
            self.stream.start()
        self.sync_controls()

    def stream_reconnecting(self, reason):
        if self.stopping or self.closing:
            return
        self.pwm_ramp_active = False
        self.pwm_pending = None
        self.pwm_applied = self.pwm_limit = 0
        self.pwm_confirmed = None
        self.pwm_input.setValue(0)
        self.pwm_status.setText("等待可写通道")
        self.message(reason)
        self.status.setText("重连蓝牙中…")
        self.sync_controls()

    def stream_reconnected(self):
        if self.stopping or self.closing:
            return
        self.message()
        self.status.setText("已自动恢复蓝牙连接")

    def stream_opened(self):
        if self.stopping or self.closing:
            return
        self.connected = True
        self.times.clear()
        self.torque.clear()
        self.filtered_torque.clear()
        self.adc_raw.clear()
        self.adc_zero.clear()
        self.has_adc_telemetry = False
        self.board_zero_invalid = False
        self.torque_filter.reset()
        self.torque_display_zero = None
        self.last_sample_at = 0.0
        self.last_board_tick = None
        self.torque_zero_btn.setText("显示归零")
        self.torque_raw_status.setText("板端原始：—")
        self.adc_status.setText("PC4 ADC：等待数据…")
        self.show_diagnosis("", "")
        self.angle.clear()
        self.pwm_history.clear()
        self.export_btn.setEnabled(False)
        self.pwm_status.setText("等待可写通道")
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
        self.pwm_ramp_active = False
        self.pwm_pending = None
        self.pwm_applied = self.pwm_limit = 0
        self.pwm_confirmed = None
        self.pwm_input.setValue(0)
        self.pwm_status.setText("已断开")
        self.status.setText("已断开")
        self.sync_controls()
        if self.closing:
            self.close()

    def update_plots(self):
        if not self.connected:
            return
        first, batch, crc_errors = self.stream.take_samples()
        if batch:
            self.last_sample_at = time.monotonic()
            self.append_samples(first, batch)
            self.next_index = first + len(batch)
            self.export_btn.setEnabled(True)
            self.refresh_curves()
        now = time.monotonic()
        elapsed = now - self.rate_tick
        if elapsed >= 1 and not self.stopping:
            rate = (self.next_index - self.rate_index) / elapsed
            self.status.setText(f"已连接 · 有效 {rate:.0f} 帧/秒 · CRC 错误 {crc_errors}")
            self.rate_tick, self.rate_index = now, self.next_index

    def append_samples(self, first, batch):
        for index, sample in enumerate(batch, first):
            if len(sample) >= 6:
                torque, angle, tick, raw_adc, zero_adc, zero_invalid = sample
            else:
                torque, angle, tick = sample[:3]
                raw_adc = zero_adc = None
                zero_invalid = False
            if raw_adc is not None or zero_adc is not None or zero_invalid:
                self.has_adc_telemetry = True
            if zero_invalid:
                self.board_zero_invalid = True
            elif zero_adc is not None:
                self.board_zero_invalid = False

            missing = index == first and first != self.next_index
            period = None
            if tick is None:
                timestamp = index / SAMPLE_HZ
            elif self.last_board_tick is None:
                timestamp = self.times[-1] + 0.02 if self.times else 0.0
            else:
                ticks = (tick - self.last_board_tick) & 0xffffffff
                missing = missing or ticks > 150
                # Reset the displayed time base after a device restart or a long gap.
                period = 0.02 if ticks > 60_000 else max(ticks, 1) / 1000
                timestamp = self.times[-1] + period
            self.last_board_tick = tick
            if missing and self.times:
                self.times.append((self.times[-1] + timestamp) / 2)
                self.torque.append(float("nan"))
                self.filtered_torque.append(float("nan"))
                self.adc_raw.append(float("nan"))
                self.adc_zero.append(float("nan"))
                self.angle.append(float("nan"))
                self.pwm_history.append(None)
                self.torque_filter.reset()
            self.times.append(timestamp)
            self.torque.append(torque)
            self.filtered_torque.append(self.torque_filter.update(torque, period))
            self.adc_raw.append(float("nan") if raw_adc is None else float(raw_adc))
            self.adc_zero.append(float("nan") if zero_adc is None else float(zero_adc))
            self.angle.append(angle)
            self.pwm_history.append(self.pwm_confirmed)
        while self.times[0] < self.times[-1] - WINDOW_SECONDS:
            for history in (self.times, self.torque, self.filtered_torque,
                            self.adc_raw, self.adc_zero, self.angle, self.pwm_history):
                history.popleft()

    def show_diagnosis(self, level, text):
        if not text:
            self.diag_banner.hide()
            return
        if level == "error":
            style = ("background: #fdecea; color: #8a1f17; border: 1px solid #f5c2c0;"
                     " border-radius: 6px; padding: 6px 10px;")
        else:
            style = ("background: #fff8e6; color: #7a4f01; border: 1px solid #f3d58d;"
                     " border-radius: 6px; padding: 6px 10px;")
        self.diag_banner.setStyleSheet(style)
        self.diag_banner.setText(text)
        self.diag_banner.show()

    def diagnose_window(self, x, raw_torque, angle, adc_vals, latest_zero):
        finite_adc = adc_vals[np.isfinite(adc_vals)]
        if finite_adc.size:
            adc_min = int(round(float(finite_adc.min())))
            adc_max = int(round(float(finite_adc.max())))
            v_min = adc_min * ADC_REFERENCE_V / ADC_COUNTS_RANGE
            v_max = adc_max * ADC_REFERENCE_V / ADC_COUNTS_RANGE
            if adc_min <= 5:
                z_txt = (
                    f"{latest_zero:.1f} ({latest_zero * ADC_REFERENCE_V / ADC_COUNTS_RANGE:.3f} V)"
                    if np.isfinite(latest_zero) else "—"
                )
                return (
                    "error",
                    f"⚠ 硬件负向削顶：窗口内 PC4 接近 0 V 下限端轨（最低 ADC = {adc_min}，{v_min:.3f} V；"
                    f"板端零点 N0 = {z_txt}）。第二级运放 U24 (AD8605) 输出饱和，请检查 R69 偏置或 RPT_REFV。",
                )
            if adc_max >= 4090:
                return (
                    "error",
                    f"⚠ 硬件正向削顶：窗口内 PC4 接近 3.3 V 上限端轨（最高 ADC = {adc_max}，{v_max:.3f} V）。"
                    "请增大 R22 降低增益或检查偏置。",
                )
        if self.board_zero_invalid:
            return (
                "warn",
                "⚠ 板端零点尚未建立，力矩读数使用默认基准。请在开机位置松手。若提示持续，请保持无载并重新上电。",
            )
        if finite_adc.size:
            if (np.isfinite(latest_zero) and latest_zero < 1800) or adc_min < 1740:
                z_txt = (
                    f"{latest_zero:.1f} ({latest_zero * ADC_REFERENCE_V / ADC_COUNTS_RANGE:.3f} V)"
                    if np.isfinite(latest_zero) else "—"
                )
                return (
                    "warn",
                    f"⚠ 模拟工作点偏低：N0 = {z_txt}，最低 ADC = {adc_min} ({v_min:.3f} V)，已进入 "
                    "AD8221 单电源下限饱和区（约 1.1–1.4 V，且桥路共模 1.78 V < 1.9 V）。"
                    "请测量 U11 (1.65 V)、U10 7 脚电压并检查 R68 分压。",
                )

        valid = np.isfinite(x) & np.isfinite(raw_torque) & np.isfinite(angle)
        if np.count_nonzero(valid) >= 40:
            xv, tv, av = x[valid], raw_torque[valid], angle[valid]
            if xv[-1] - xv[0] >= 1.5 and av.max() - av.min() >= 25.0:
                step = max(1, min(10, xv.size // 4))
                dt = xv[step:] - xv[:-step]
                da = av[step:] - av[:-step]
                good_dt = (dt > 0.02) & (dt < 0.5)
                if np.any(good_dt):
                    vel = np.zeros_like(dt)
                    vel[good_dt] = da[good_dt] / dt[good_dt]
                    t_mid = tv[step:]
                    still_mask = good_dt & (np.abs(vel) < 5.0)
                    baseline = (
                        float(np.median(t_mid[still_mask]))
                        if np.count_nonzero(still_mask) >= 5 else 0.0
                    )
                    fwd_mask = good_dt & (vel > 15.0)
                    rev_mask = good_dt & (vel < -15.0)
                    if np.count_nonzero(fwd_mask) >= 8 and np.count_nonzero(rev_mask) >= 8:
                        dt_fwd = float(np.median(t_mid[fwd_mask])) - baseline
                        dt_rev = float(np.median(t_mid[rev_mask])) - baseline
                        hi = max(abs(dt_fwd), abs(dt_rev))
                        lo = min(abs(dt_fwd), abs(dt_rev))
                        if hi >= 0.8 and (dt_fwd * dt_rev >= 0 or lo < 0.22 * hi):
                            if np.isfinite(latest_zero):
                                v_n0 = latest_zero * ADC_REFERENCE_V / ADC_COUNTS_RANGE
                                return (
                                    "warn",
                                    f"⚡ 检测到正反向力矩不对称（正转 {dt_fwd:+.2f} N·m / 反转 {dt_rev:+.2f} N·m，"
                                    f"N0 = {latest_zero:.1f} / {v_n0:.3f} V）：请断电并锁死手柄做“双向静态手推测试”——"
                                    f"① 若锁死反推 ADC 仍卡在 {latest_zero:.0f} 附近，系 AD8221 桥路共模偏低 (1.78V<1.9V) 单侧截止"
                                    "（减小/短接 R68 抬高桥压即可修复）；② 若锁死反推 ADC 能正常跨过 N0，系反转机械传力脱开"
                                    "（单向轴承/联轴器间隙/传感器单侧止转限位）。",
                                )
                            return (
                                "warn",
                                f"⚡ 检测到正反向力矩不对称（正转 {dt_fwd:+.2f} N·m / 反转 {dt_rev:+.2f} N·m）："
                                "请烧录最新 Keil 固件读取 PC4 原始 ADC 与 N0 电压，区分模拟前端削顶与机械单向脱开。",
                            )
        if finite_adc.size >= 40 and np.isfinite(latest_zero):
            pos_excursion = float(finite_adc.max()) - latest_zero
            neg_excursion = latest_zero - float(finite_adc.min())
            neg_samples = int(np.count_nonzero(finite_adc < latest_zero - 1.5))
            if pos_excursion >= 25.0 and neg_excursion <= 10.0 and neg_samples >= 15:
                v_n0 = latest_zero * ADC_REFERENCE_V / ADC_COUNTS_RANGE
                return (
                    "warn",
                    f"⚡ 检测到单侧 ADC 幅度受限（ΔADC -{neg_excursion:.1f} / +{pos_excursion:.1f}，"
                    f"N0 = {latest_zero:.1f} / {v_n0:.3f} V 静态工作点正常）："
                    f"若已在锁死手柄状态下反推而 ADC 仍卡在 {latest_zero - neg_excursion:.0f} 附近，"
                    "系 AD8221 桥路共模偏低 (1.78V<1.9V) 导致反向截止（减小/短接 R68 抬高桥压至 2.5V 可修复）；"
                    "若系来回转动时所测，请锁死手柄静态反推排除反转机械传力脱开。",
                )
        return ("", "")

    def refresh_curves(self):
        if not self.times:
            return
        x = np.fromiter(self.times, dtype=float)
        raw = np.fromiter(self.torque, dtype=float)
        adc_vals = np.fromiter(self.adc_raw, dtype=float)
        zero_vals = np.fromiter(self.adc_zero, dtype=float)
        angle_vals = np.fromiter(self.angle, dtype=float)

        finite_raw = raw[np.isfinite(raw)]
        raw_now = f"{raw[-1]:+.3f} N·m" if np.isfinite(raw[-1]) else "—"
        raw_status = f"板端原始：{raw_now}"
        if finite_raw.size:
            raw_status += f"　窗口范围 [{finite_raw.min():+.3f}, {finite_raw.max():+.3f}] N·m"
        if self.torque_display_zero is not None:
            raw_status += f"　显示零点 {self.torque_display_zero:+.3f}"
        self.torque_raw_status.setText(raw_status)

        finite_zeros = zero_vals[np.isfinite(zero_vals)]
        latest_zero = float(finite_zeros[-1]) if finite_zeros.size else float("nan")
        finite_adc = adc_vals[np.isfinite(adc_vals)]
        if self.has_adc_telemetry:
            if np.isfinite(adc_vals[-1]):
                cur_adc = int(round(float(adc_vals[-1])))
                cur_v = cur_adc * ADC_REFERENCE_V / ADC_COUNTS_RANGE
                adc_text = f"PC4 ADC：{cur_adc} ({cur_v:.3f} V)"
            else:
                adc_text = "PC4 ADC：无效"
            if self.board_zero_invalid:
                adc_text += "　板端零点 N0：未建立"
            elif np.isfinite(latest_zero):
                z_v = latest_zero * ADC_REFERENCE_V / ADC_COUNTS_RANGE
                adc_text += f"　板端零点 N0：{latest_zero:.1f} ({z_v:.3f} V)"
            if finite_adc.size:
                a_min = int(round(float(finite_adc.min())))
                a_max = int(round(float(finite_adc.max())))
                adc_text += f"　窗口 ADC [{a_min}, {a_max}]"
                if np.isfinite(latest_zero):
                    adc_text += f" (Δ {a_min - latest_zero:+.1f} / {a_max - latest_zero:+.1f})"
            self.adc_status.setText(adc_text)
        else:
            self.adc_status.setText(
                "PC4 ADC：当前收到旧版遥测帧 (A6 6A)，烧录新版 Keil 固件后可实时显示原始 ADC 码值与电压"
            )

        level, diag_text = self.diagnose_window(x, raw, angle_vals, adc_vals, latest_zero)
        self.show_diagnosis(level, diag_text)

        if self.adc_view.isChecked():
            self.torque_plot.set_meta("PC4 原始 ADC", "count", signed=False, decimals=0)
            ref_pos = latest_zero if np.isfinite(latest_zero) else 2048.0
            self.zero_line.setValue(ref_pos)
            self.torque_plot.curve.setData(x, adc_vals)
            self.torque_plot.show_value(adc_vals[-1])
            if finite_adc.size:
                lo = max(0.0, min(float(finite_adc.min()), ref_pos) - 12.0)
                hi = min(4095.0, max(float(finite_adc.max()), ref_pos) + 12.0)
                if hi <= lo:
                    hi = min(4095.0, lo + 20.0)
                self.torque_plot.plot.setYRange(lo, hi, padding=0.06)
        else:
            self.torque_plot.set_meta("力矩", "N·m", signed=True, decimals=3)
            self.zero_line.setValue(0.0)
            torque = (
                np.fromiter(self.filtered_torque, dtype=float)
                if self.filter_enabled.isChecked() else raw
            )
            if self.torque_display_zero is not None:
                torque = torque - self.torque_display_zero
            self.torque_plot.curve.setData(x, torque)
            self.torque_plot.show_value(torque[-1])
            finite_torque = torque[np.isfinite(torque)]
            if finite_torque.size:
                self.torque_plot.plot.setYRange(min(-0.05, float(finite_torque.min())),
                                                max(0.05, float(finite_torque.max())), padding=0.06)

        self.angle_plot.curve.setData(x, angle_vals)
        self.angle_plot.show_value(self.angle[-1])
        right = max(WINDOW_SECONDS, x[-1])
        self.angle_plot.plot.setXRange(right - WINDOW_SECONDS, right, padding=0)

    def toggle_torque_zero(self):
        if self.torque_display_zero is None:
            timestamps = np.fromiter(self.times, dtype=float)
            if not timestamps.size or time.monotonic() - self.last_sample_at > 0.5:
                self.message("请松开手柄，等收到连续有效的力矩数据后再显示归零。")
                return
            recent = timestamps >= timestamps[-1] - 0.2
            samples = np.fromiter(self.torque, dtype=float)[recent]
            if timestamps[-1] - timestamps[recent][0] < 0.17 or not np.isfinite(samples).all():
                self.message("请松开手柄，等收到连续有效的力矩数据后再显示归零。")
                return
            self.torque_display_zero = float(np.median(samples))
        else:
            self.torque_display_zero = None
        self.torque_zero_btn.setText("恢复板端零点" if self.torque_display_zero is not None else "显示归零")
        self.message()
        self.refresh_curves()

    def export_samples(self):
        samples = list(
            zip(self.times, self.torque, self.angle, self.adc_raw, self.adc_zero, self.pwm_history)
        )
        if not samples:
            return
        path, _ = W.QFileDialog.getSaveFileName(self, "保存原始波形", "torque_direction.csv", "CSV (*.csv)")
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8-sig", newline="") as output:
                writer = csv.writer(output)
                writer.writerow((
                    "sample_time_s",
                    "board_torque_nm",
                    "relative_angle_deg",
                    "adc_raw_counts",
                    "adc_voltage_v",
                    "board_zero_adc_counts",
                    "last_confirmed_pwm_percent",
                ))
                writer.writerows((
                    f"{timestamp:.3f}",
                    f"{torque:.6f}" if np.isfinite(torque) else "",
                    f"{angle:.4f}" if np.isfinite(angle) else "",
                    int(round(raw_adc)) if np.isfinite(raw_adc) else "",
                    f"{raw_adc * ADC_REFERENCE_V / ADC_COUNTS_RANGE:.4f}" if np.isfinite(raw_adc) else "",
                    f"{zero_adc:.2f}" if np.isfinite(zero_adc) else "",
                    "" if duty is None else duty / 10,
                ) for timestamp, torque, angle, raw_adc, zero_adc, duty in samples)
        except OSError as error:
            self.message(f"波形保存失败：{error}")
        else:
            self.message(f"已保存 {len(samples)} 条原始记录。")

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
