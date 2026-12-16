#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
smartcar_assistant.py
智能车上位机调试软件

通过 TCP 协议与 STC32G144K 单片机（WiFi-SPI 模块）通信，兼容逐飞助手(Seekfree Assistant)协议：
  - 接收摄像头图像（MT9V03X 188x120 灰度）并叠加左右边线、中线
  - 接收示波器遥测数据（目标状态/误差/舵机角/置信度/目标坐标/电机占空比等）实时数值与曲线
  - 下发参数帧（0x55）到单片机，通道1 用作小车启停

依赖: Python 3.8+, PyQt5, numpy
运行: python smartcar_assistant.py
"""

import sys
import os
import socket
import struct
import time
import threading
import csv
from datetime import datetime
from collections import deque

import numpy as np
from PyQt5.QtCore import Qt, QThread, pyqtSignal, QTimer, QSize, QRectF, QPointF
from PyQt5.QtGui import QImage, QPixmap, QPainter, QPen, QColor, QFont, QPainterPath, QBrush
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QSpinBox, QDoubleSpinBox,
    QHBoxLayout, QVBoxLayout, QGridLayout, QSplitter, QTabWidget, QCheckBox, QGroupBox,
    QStatusBar, QFileDialog, QMessageBox, QScrollArea, QFrame, QComboBox, QSlider
)

# ==============================================================================
# 协议常量
# ==============================================================================
SEEKFREE_SEND_HEAD = 0xAA          # 单片机 -> 上位机 帧头
SEEKFREE_RECEIVE_HEAD = 0x55       # 上位机 -> 单片机 帧头

SEEKFREE_ASSISTANT_CAMERA_FUNCTION = 0x02        # 摄像头图像
SEEKFREE_ASSISTANT_CAMERA_DOT_FUNCTION = 0x03    # 摄像头边线/打点
SEEKFREE_ASSISTANT_CAMERA_OSCILLOSCOPE = 0x10    # 示波器（高4位）

SEEKFREE_ASSISTANT_RECEIVE_SET_PARAMETER = 0x20  # 参数设置

# 遥测通道定义（与单片机 main.c assistant_send_telemetry 对应）
# 通道分配(电机/舵机/编码器数据):
# 0: 目标状态  1: 视觉误差  2: 舵机角度指令
# 3: 左轮编码器(实际转速)  4: 右轮编码器(实际转速)
# 5: 左电机duty指令  6: 右电机duty指令  7: 差速激活
TELEMETRY_CHANNELS = [
    ("round_state", "roundabout state", 0, 7),
    ("visual_error", "visual error", -100, 100),
    ("steer_angle", "servo command", 50, 90),
    ("round_conf", "roundabout confidence", 0, 100),
    ("gap_lost", "gap lost rows 27-66", 0, 40),
    ("lower_valid", "lower valid rows 67-118", 0, 52),
    ("corner_x", "corner x", 0, 188),
    ("imu_turn_angle", "IMU accumulated angle (deg)", 0, 320),
]

# 环岛诊断状态枚举（与 image.h roundabout_state_enum 对应）
ROUNDABOUT_STATE_NAMES = {
    0: "0 NONE(无环岛)",
    1: "1 LEFT_CAND(左环岛候选)",
    2: "2 PRE_ENTER(预入环右线补线)",
    3: "3 LEFT_ENTER(左转入环)",
    4: "4 LEFT_EXIT(IMU达到出环角度)",
    5: "5 LEFT_FINISH(环岛结束)",
}

# 图像尺寸
IMAGE_W = 188
IMAGE_H = 120


# ==============================================================================
# 协议解析器
# ==============================================================================
class SeekfreeProtocolParser:
    """解析逐飞助手二进制协议（0xAA 帧头）。

    帧类型:
      0x02       摄像头图像帧 (头8字节 + 图像数据)
      0x03       摄像头边线帧 (头8字节 + N组边线数据)
      0x10|n     示波器帧   (4 + n*4 字节, 含校验和)
    """

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data: bytes):
        """送入 TCP 原始字节，返回已解析的帧列表。"""
        self.buffer.extend(data)
        frames = []
        while True:
            frame = self._try_parse_one()
            if frame is None:
                break
            frames.append(frame)
        return frames

    def _try_parse_one(self):
        if len(self.buffer) < 2:
            return None
        # 寻找帧头 0xAA
        if self.buffer[0] != 0xAA:
            idx = self.buffer.find(0xAA)
            if idx < 0:
                self.buffer.clear()
            else:
                del self.buffer[:idx]
            if len(self.buffer) < 2:
                return None

        func = self.buffer[1]
        if func == SEEKFREE_ASSISTANT_CAMERA_FUNCTION:
            return self._parse_camera_image()
        elif func == SEEKFREE_ASSISTANT_CAMERA_DOT_FUNCTION:
            return self._parse_camera_dot()
        elif (func & 0xF0) == SEEKFREE_ASSISTANT_CAMERA_OSCILLOSCOPE:
            return self._parse_oscilloscope()
        else:
            # 未知功能码，跳过当前帧头继续搜索
            del self.buffer[:1]
            return None

    def _parse_camera_image(self):
        HEADER_LEN = 8
        if len(self.buffer) < HEADER_LEN:
            return None
        b = self.buffer
        camera_type_byte = b[2]
        camera_type = (camera_type_byte >> 5) & 0x07
        no_image = (camera_type_byte >> 4) & 0x01
        boundary_num = camera_type_byte & 0x0F
        # STC32 小端架构。seekfree_assistant.c 中 width/height 做了字节序翻转
        # (width<<8 | width>>8)，翻转后值 188(0x00BC) -> 0xBC00
        # 在小端内存中存储为 [0x00, 0xBC]，但 WiFi SPI 传输按内存顺序送出
        # 实测日志字节序为 [BC, 00]，故按小端读取 (低字节在前)
        width = b[4] | (b[5] << 8)
        height = b[6] | (b[7] << 8)

        if no_image:
            del self.buffer[:HEADER_LEN]
            return {"type": "camera_image", "camera_type": camera_type,
                    "width": width, "height": height, "boundary_num": boundary_num,
                    "data": None}

        # 根据摄像头类型计算图像大小
        if camera_type == 2:        # MT9V03X 灰度
            image_size = width * height
        elif camera_type == 1:      # OV7725 二值化
            image_size = (width * height + 7) // 8
        elif camera_type == 3:      # SCC8660 RGB565
            image_size = width * height * 2
        else:
            image_size = width * height

        total = HEADER_LEN + image_size
        if len(self.buffer) < total:
            return None  # 数据不完整，等待更多数据

        image_data = bytes(b[HEADER_LEN:total])
        del self.buffer[:total]
        return {"type": "camera_image", "camera_type": camera_type,
                "width": width, "height": height, "boundary_num": boundary_num,
                "data": image_data}

    def _parse_camera_dot(self):
        # 结构体 seekfree_assistant_camera_dot_struct 共 8 字节:
        #   [0] head=0xAA  [1] function=0x03  [2] dot_type  [3] length
        #   [4-5] dot_num(大端)  [6] valid_flag  [7] reserve
        # dot_type: bit7-6=boundary_type(0=X,1=Y,2=XY)  bit5=is_16bit  bit3-0=boundary_num
        # 数据区: X_BOUNDARY→boundary_num 个 X 数组; Y_BOUNDARY→boundary_num 个 Y 数组;
        #         XY_BOUNDARY→每个 slot 先 X 后 Y, 共 2*boundary_num 个数组
        HEADER_LEN = 8
        if len(self.buffer) < HEADER_LEN:
            return None
        b = self.buffer
        dot_type = b[2]
        boundary_type = (dot_type >> 6) & 0x03   # 0=X 1=Y 2=XY
        is_16bit = (dot_type >> 5) & 0x01
        boundary_num = dot_type & 0x0F
        # STC32 小端架构，dot_num 按小端读取
        dot_num = b[4] | (b[5] << 8)
        valid_flag = b[6]

        elem_size = dot_num * (2 if is_16bit else 1)

        # 根据边界类型和 boundary_num 确定数据数组顺序
        arrays = []
        for slot in range(boundary_num):
            if boundary_type == 0:       # X_BOUNDARY
                arrays.append(("x", slot))
            elif boundary_type == 1:     # Y_BOUNDARY
                arrays.append(("y", slot))
            elif boundary_type == 2:     # XY_BOUNDARY: 先 X 后 Y
                arrays.append(("x", slot))
                arrays.append(("y", slot))

        total = HEADER_LEN + len(arrays) * elem_size
        if len(self.buffer) < total:
            return None

        boundaries = []
        offset = HEADER_LEN
        for axis, slot in arrays:
            raw = bytes(b[offset:offset + elem_size])
            offset += elem_size
            if is_16bit:
                # STC32 小端架构，坐标值按小端解包
                vals = list(struct.unpack("<%dH" % dot_num, raw))
            else:
                vals = list(raw)
            boundaries.append({"axis": axis, "slot": slot, "values": vals})

        del self.buffer[:total]
        return {"type": "camera_dot", "boundary_type": boundary_type,
                "dot_num": dot_num, "valid_flag": valid_flag,
                "is_16bit": is_16bit, "boundaries": boundaries}

    def _parse_oscilloscope(self):
        channel_count = self.buffer[1] & 0x0F
        packet_size = 4 + channel_count * 4
        if len(self.buffer) < packet_size:
            return None

        packet = self.buffer[:packet_size]
        # 校验和：整包求和(校验位置0)的低8位
        expected_sum = (sum(packet) - packet[2]) & 0xFF
        if expected_sum != packet[2]:
            # 校验失败，跳过帧头继续
            del self.buffer[:1]
            return None

        channels = []
        for i in range(channel_count):
            off = 4 + i * 4
            raw = bytes(packet[off:off + 4])
            val = struct.unpack("<f", raw)[0]   # 小端 float (STC32 小端架构)
            channels.append(val)

        del self.buffer[:packet_size]
        return {"type": "oscilloscope", "channels": channels}


def build_parameter_frame(channel: int, value: float) -> bytes:
    """构造上位机 -> 单片机的参数帧 (0x55)。

    字节序说明: 下位机 seekfree_assistant.c 收到 dat 后会做字节反转(原本为小端STM32设计)。
    STC32G 是大端架构, 反转后恰好得到大端 float, 能被正确解析。
    因此上位机必须发小端 float, 让下位机反转后变成大端。
    """
    dat = struct.pack("<f", float(value))   # 小端 float (配合下位机反转逻辑)
    frame = bytearray(8)
    frame[0] = SEEKFREE_RECEIVE_HEAD
    frame[1] = SEEKFREE_ASSISTANT_RECEIVE_SET_PARAMETER
    frame[2] = channel & 0xFF
    frame[3] = 0   # checksum 占位
    frame[4:8] = dat
    frame[3] = sum(frame) & 0xFF
    return bytes(frame)


# ==============================================================================
# TCP 服务器线程
# ==============================================================================
class TcpServerThread(QThread):
    """在后台监听 TCP 端口，接受单片机连接，解析协议并上报。"""

    frame_received = pyqtSignal(dict)       # 解析出一帧
    status_changed = pyqtSignal(str, bool)  # (描述, 是否已连接)
    log_message = pyqtSignal(str)           # 日志
    bytes_count_changed = pyqtSignal(int)   # 累计接收字节数
    frames_count_changed = pyqtSignal(int)  # 累计解析帧数

    def __init__(self, port=8186):
        super().__init__()
        self.port = port
        self._running = False
        self._server_sock = None
        self._client_sock = None
        self._parser = SeekfreeProtocolParser()
        self._send_lock = threading.Lock()
        self._pending_params = deque()      # 待发送的 (channel, value)
        self._bytes_received = 0
        self._frames_parsed = 0

    def request_send_parameter(self, channel: int, value: float):
        """主线程调用：请求发送参数（线程安全）。"""
        self._pending_params.append((channel, value))

    def stop(self):
        self._running = False
        self._close_server()

    def _close_server(self):
        if self._client_sock:
            try:
                self._client_sock.close()
            except Exception:
                pass
            self._client_sock = None
        if self._server_sock:
            try:
                self._server_sock.close()
            except Exception:
                pass
            self._server_sock = None

    def run(self):
        self._running = True
        try:
            self._server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._server_sock.bind(("0.0.0.0", self.port))
            self._server_sock.listen(1)
            self._server_sock.settimeout(0.5)
            self.log_message.emit("TCP 服务器已启动，监听端口 %d" % self.port)
            self.status_changed.emit("等待单片机连接...", False)
        except Exception as e:
            self.log_message.emit("服务器启动失败: %s" % str(e))
            self.status_changed.emit("服务器启动失败", False)
            return

        while self._running:
            # 接受新连接
            if self._client_sock is None:
                try:
                    self._client_sock, addr = self._server_sock.accept()
                    self._client_sock.settimeout(0.2)
                    self._parser = SeekfreeProtocolParser()
                    self._bytes_received = 0
                    self._frames_parsed = 0
                    self.bytes_count_changed.emit(0)
                    self.frames_count_changed.emit(0)
                    self.log_message.emit("单片机已连接: %s:%d" % addr)
                    self.status_changed.emit("已连接 %s:%d" % addr, True)
                except socket.timeout:
                    continue
                except OSError:
                    break

            # 读取数据
            try:
                data = self._client_sock.recv(4096)
                if not data:
                    # 连接断开
                    self.log_message.emit("单片机断开连接")
                    self.status_changed.emit("等待单片机连接...", False)
                    self._client_sock.close()
                    self._client_sock = None
                    continue

                # 原始数据诊断日志
                self._bytes_received += len(data)
                if self._bytes_received <= 64 or (self._bytes_received % 4096) < len(data):
                    hex_preview = " ".join("%02X" % b for b in data[:32])
                    self.log_message.emit(
                        "收到 %d 字节 (累计 %d): %s%s" % (
                            len(data), self._bytes_received, hex_preview,
                            " ..." if len(data) > 32 else ""))
                self.bytes_count_changed.emit(self._bytes_received)

                frames = self._parser.feed(data)
                if frames:
                    self._frames_parsed += len(frames)
                    self.frames_count_changed.emit(self._frames_parsed)
                for f in frames:
                    self.frame_received.emit(f)
            except socket.timeout:
                pass
            except OSError:
                self.log_message.emit("连接异常断开")
                self.status_changed.emit("等待单片机连接...", False)
                if self._client_sock:
                    try:
                        self._client_sock.close()
                    except Exception:
                        pass
                    self._client_sock = None
                continue

            # 发送待发参数
            while self._pending_params:
                ch, val = self._pending_params.popleft()
                if self._client_sock:
                    try:
                        frame = build_parameter_frame(ch, val)
                        with self._send_lock:
                            self._client_sock.sendall(frame)
                        self.log_message.emit("参数已发送: 通道%d = %.3f" % (ch, val))
                    except Exception as e:
                        self.log_message.emit("参数发送失败: %s" % str(e))

        self._close_server()
        self.status_changed.emit("已停止", False)
        self.log_message.emit("TCP 服务器已停止")


# ==============================================================================
# 发送模式状态指示灯
# ==============================================================================
class SendModeIndicator(QWidget):
    """发送模式指示灯: 显示当前指令模式 + 实际收图/收遥测状态。

    四种模式显示:
      模式1 蓝  "边线+遥测"      默认(不发图像, 节省带宽)
      模式2 绿  "图像+边线+遥测"  全功能调试
      模式3 橙  "只边线"          最小数据
      模式4 灰  "全停"            不发送
    收图异常时文字后追加 "(无数据)" 提示。
    """

    MODE_INFO = {
        1: ("#3388aa", "模式1:边线+遥测"),
        2: ("#33aa33", "模式2:图像+边线+遥测"),
        3: ("#aa6633", "模式3:只边线"),
        4: ("#888888", "模式4:全停"),
    }

    def __init__(self):
        super().__init__()
        self._mode = 1                # 指令模式(上位机请求)
        self._receiving_image = False
        self._receiving_boundary = False
        self._receiving_telemetry = False
        self._last_image_time = None
        self._last_boundary_time = None
        self._last_telemetry_time = None
        self._init_ui()
        # 定时检查收图/收遥测是否中断
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._check_timeout)
        self._timer.start(1000)

    def _init_ui(self):
        layout = QHBoxLayout(self)
        layout.setContentsMargins(4, 0, 4, 0)
        # 状态圆点
        self._dot = QLabel("\u25CF")   # ●
        self._dot.setFixedSize(16, 16)
        self._dot.setAlignment(Qt.AlignCenter)
        layout.addWidget(self._dot)
        # 状态文字
        self._label = QLabel("模式1:边线+遥测")
        self._label.setMinimumWidth(180)
        layout.addWidget(self._label)
        self._update_display()

    def set_mode(self, mode: int):
        """上位机下发模式后调用。"""
        if self._mode != mode and mode in self.MODE_INFO:
            self._mode = mode
            self._update_display()

    def on_image_received(self):
        self._receiving_image = True
        self._last_image_time = time.time()
        self._update_display()

    def on_boundary_received(self):
        self._receiving_boundary = True
        self._last_boundary_time = time.time()
        self._update_display()

    def on_telemetry_received(self):
        self._receiving_telemetry = True
        self._last_telemetry_time = time.time()
        self._update_display()

    def _check_timeout(self):
        """检查是否超过3秒没收到对应数据(用于诊断下位机是否真的在发)。"""
        now = time.time()
        changed = False
        if self._receiving_image and self._last_image_time and now - self._last_image_time > 3.0:
            self._receiving_image = False
            changed = True
        if self._receiving_boundary and self._last_boundary_time and now - self._last_boundary_time > 3.0:
            self._receiving_boundary = False
            changed = True
        if self._receiving_telemetry and self._last_telemetry_time and now - self._last_telemetry_time > 3.0:
            self._receiving_telemetry = False
            changed = True
        if changed:
            self._update_display()

    def _update_display(self):
        color, text = self.MODE_INFO.get(self._mode, ("#888888", "未知模式"))
        # 异常提示: 指令要求发但实际没收到
        warns = []
        if self._mode == 2 and not self._receiving_image:
            warns.append("无图像")
        if self._mode in (1, 2, 3) and not self._receiving_boundary:
            warns.append("无边线")
        if self._mode in (1, 2) and not self._receiving_telemetry:
            warns.append("无遥测")
        if warns:
            text = text + " (%s)" % "/".join(warns)
        self._dot.setStyleSheet("color: %s; font-size: 18px; font-weight: bold;" % color)
        self._label.setText(text)
        self._label.setStyleSheet("color: %s; font-weight: bold;" % color)


# ==============================================================================
# 图像显示控件
# ==============================================================================
class ImageDisplayWidget(QWidget):
    """显示摄像头灰度图像并叠加左右边线、中线。"""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(IMAGE_W * 2, IMAGE_H * 2)
        self._image_data = None       # bytes, 灰度
        self._boundaries = None       # list of dict
        self._scale = 3
        self._show_boundaries = True
        self._show_grid = False
        self._frame_count = 0
        self._fps = 0.0
        self._fps_timer = time.time()
        self._fps_frames = 0
        self._display_rect = None
        self._last_click_img_pos = None

    def update_image(self, frame: dict):
        self._image_data = frame.get("data")
        self._frame_count += 1
        self._fps_frames += 1
        now = time.time()
        if now - self._fps_timer >= 1.0:
            self._fps = self._fps_frames / (now - self._fps_timer)
            self._fps_timer = now
            self._fps_frames = 0
        self.update()

    def update_boundaries(self, frame: dict):
        self._boundaries = frame.get("boundaries")
        self.update()

    def clear_display(self):
        self._image_data = None
        self._boundaries = None
        self.update()

    def set_show_boundaries(self, on: bool):
        self._show_boundaries = on
        self.update()

    def set_show_grid(self, on: bool):
        self._show_grid = on
        self.update()

    def get_current_image(self):
        return self._image_data

    @staticmethod
    def _compact_ranges(rows):
        if not rows:
            return "无"
        ranges = []
        start = rows[0]
        prev = rows[0]
        for row in rows[1:]:
            if row == prev + 1:
                prev = row
            else:
                ranges.append((start, prev))
                start = row
                prev = row
        ranges.append((start, prev))
        parts = []
        for start, end in ranges[:8]:
            if start == end:
                parts.append("%d" % start)
            else:
                parts.append("%d-%d" % (start, end))
        if len(ranges) > 8:
            parts.append("...")
        return ",".join(parts)

    def _get_x_boundary_values(self, slot):
        if not self._boundaries:
            return None
        for bd in self._boundaries:
            if bd.get("axis") == "x" and bd.get("slot") == slot:
                return bd.get("values")
        return None

    def _line_row_diagnostics(self):
        left = self._get_x_boundary_values(0)
        right = self._get_x_boundary_values(2)
        if not left or not right:
            return None

        valid_rows = []
        lost_rows = []
        for row in range(min(len(left), len(right), IMAGE_H)):
            lx = left[row]
            rx = right[row]
            width = rx - lx
            valid = (
                1 < lx < IMAGE_W - 2
                and 1 < rx < IMAGE_W - 2
                and 25 <= width <= 175
            )
            if valid:
                valid_rows.append(row)
            else:
                lost_rows.append(row)
        return valid_rows, lost_rows

    def _row_width_info(self, row):
        left = self._get_x_boundary_values(0)
        right = self._get_x_boundary_values(2)
        if not left or not right or row >= min(len(left), len(right)):
            return None
        lx = left[row]
        rx = right[row]
        return lx, rx, rx - lx

    def _width_samples_text(self):
        left = self._get_x_boundary_values(0)
        right = self._get_x_boundary_values(2)
        if not left or not right:
            return None
        sample_rows = (20, 30, 40, 50, 60, 80, 100, 118)
        parts = []
        max_row = min(len(left), len(right), IMAGE_H) - 1
        for row in sample_rows:
            if row <= max_row:
                lx = left[row]
                rx = right[row]
                width = rx - lx
                if 1 < lx < IMAGE_W - 2 and 1 < rx < IMAGE_W - 2 and width > 0:
                    parts.append("%d:%d" % (row, width))
                else:
                    parts.append("%d:--" % row)
        return "行宽 " + " ".join(parts)

    def mousePressEvent(self, event):
        if self._display_rect is None:
            return
        x0, y0, disp_w, disp_h, scale = self._display_rect
        if not (x0 <= event.x() < x0 + disp_w and y0 <= event.y() < y0 + disp_h):
            return
        img_x = int((event.x() - x0) / scale)
        img_y = int((event.y() - y0) / scale)
        img_x = max(0, min(IMAGE_W - 1, img_x))
        img_y = max(0, min(IMAGE_H - 1, img_y))
        self._last_click_img_pos = (img_x, img_y)
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.setRenderHint(QPainter.SmoothPixmapTransform, True)
        w = self.width()
        h = self.height()

        # 背景
        painter.fillRect(self.rect(), QColor(20, 20, 20))

        if self._image_data is None:
            painter.setPen(QColor(150, 150, 150))
            painter.setFont(QFont("Microsoft YaHei", 12))
            painter.drawText(self.rect(), Qt.AlignCenter, "等待摄像头图像...\n\n请确认单片机已连接 WiFi 并建立 TCP")
            return

        # 计算缩放，保持宽高比
        img_w = IMAGE_W
        img_h = IMAGE_H
        scale_w = w / img_w
        scale_h = h / img_h
        scale = min(scale_w, scale_h)
        disp_w = int(img_w * scale)
        disp_h = int(img_h * scale)
        x0 = (w - disp_w) // 2
        y0 = (h - disp_h) // 2
        self._display_rect = (x0, y0, disp_w, disp_h, scale)

        # 构造灰度 QImage
        qimg = QImage(self._image_data, img_w, img_h, img_w, QImage.Format_Grayscale8)
        pixmap = QPixmap.fromImage(qimg).scaled(disp_w, disp_h, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        painter.drawPixmap(x0, y0, pixmap)

        # 叠加边线
        if self._show_boundaries and self._boundaries:
            colors = {
                ("x", 0): QColor(255, 60, 60),     # 左边线 - 红
                ("x", 1): QColor(60, 255, 60),     # 中线   - 绿
                ("x", 2): QColor(60, 120, 255),    # 右边线 - 蓝
                ("y", 0): QColor(255, 60, 60),
                ("y", 1): QColor(60, 255, 60),
                ("y", 2): QColor(60, 120, 255),
            }
            for bd in self._boundaries:
                axis = bd["axis"]
                slot = bd["slot"]
                vals = bd["values"]
                color = colors.get((axis, slot), QColor(255, 255, 0))
                pen = QPen(color, 1.5)
                painter.setPen(pen)
                if axis == "x":
                    # vals 按 row 索引，值是 x 坐标
                    path = QPainterPath()
                    started = False
                    for row, xv in enumerate(vals):
                        if 0 <= xv < img_w:
                            px = x0 + xv * scale
                            py = y0 + row * scale
                            if not started:
                                path.moveTo(px, py)
                                started = True
                            else:
                                path.lineTo(px, py)
                    painter.drawPath(path)
                else:
                    # Y 边线: vals 按 col 索引，值是 y 坐标
                    path = QPainterPath()
                    started = False
                    for col, yv in enumerate(vals):
                        if 0 <= yv < img_h:
                            px = x0 + col * scale
                            py = y0 + yv * scale
                            if not started:
                                path.moveTo(px, py)
                                started = True
                            else:
                                path.lineTo(px, py)
                    painter.drawPath(path)

        # 叠加目标十字（如果遥测有目标坐标，由 MainWindow 调用 set_target）
        if self._target_pos is not None:
            tx, ty = self._target_pos
            px = x0 + tx * scale
            py = y0 + ty * scale
            painter.setPen(QPen(QColor(255, 255, 0), 2))
            painter.drawLine(QPointF(px - 8, py), QPointF(px + 8, py))
            painter.drawLine(QPointF(px, py - 8), QPointF(px, py + 8))
            painter.setBrush(QBrush(QColor(255, 255, 0, 80)))
            painter.drawEllipse(QPointF(px, py), 10, 10)

        # 网格
        if self._show_grid:
            painter.setPen(QPen(QColor(255, 255, 255, 40), 1, Qt.DashLine))
            for gx in range(0, img_w + 1, 20):
                painter.drawLine(x0 + gx * scale, y0, x0 + gx * scale, y0 + disp_h)
            for gy in range(0, img_h + 1, 20):
                painter.drawLine(x0, y0 + gy * scale, x0 + disp_w, y0 + gy * scale)

        # 信息叠加
        painter.setPen(QColor(255, 255, 0))
        painter.setFont(QFont("Consolas", 9))
        info = "FPS: %.1f  Frames: %d  %dx%d" % (self._fps, self._frame_count, img_w, img_h)
        painter.drawText(8, 18, info)

        # 边线诊断: 显示中间行的边线值，判断是否为默认值
        if self._show_boundaries and self._boundaries:
            painter.setFont(QFont("Consolas", 9))
            diag_parts = []
            is_default = True
            for bd in self._boundaries:
                vals = bd["values"]
                if vals and len(vals) > 0:
                    mid = vals[len(vals) // 2]
                    diag_parts.append("%s%d=%d" % (bd["axis"], bd["slot"], mid))
                    # 默认值: l_border=1, center=94, r_border=186
                    if mid not in (1, 94, 186):
                        is_default = False
            if diag_parts:
                diag_text = "边线[%s]" % " ".join(diag_parts)
                if is_default:
                    diag_text += " [默认值-未检测到赛道]"
                    painter.setPen(QColor(255, 80, 80))
                else:
                    painter.setPen(QColor(80, 255, 80))
                painter.drawText(8, 34, diag_text)

            line_diag = self._line_row_diagnostics()
            if line_diag:
                valid_rows, lost_rows = line_diag
                painter.setPen(QColor(255, 180, 80) if lost_rows else QColor(80, 255, 120))
                painter.drawText(
                    8,
                    66,
                    "有效行:%s  丢线行:%s" % (
                        self._compact_ranges(valid_rows),
                        self._compact_ranges(lost_rows),
                    ),
                )

            width_samples = self._width_samples_text()
            if width_samples:
                painter.setPen(QColor(180, 220, 255))
                painter.drawText(8, 82, width_samples)

        # 底部行(第118行)像素诊断: 分析起点搜索行的黑白分布
        if self._image_data and len(self._image_data) >= IMAGE_W * IMAGE_H:
            painter.setFont(QFont("Consolas", 9))
            row_y = IMAGE_H - 2  # 第118行 (索引从0)
            row_start = row_y * IMAGE_W
            row_bytes = self._image_data[row_start:row_start + IMAGE_W]
            # 统计白像素(>127)和黑像素(<=127)
            white_count = sum(1 for b in row_bytes if b > 127)
            black_count = IMAGE_W - white_count
            # 找白色区间
            white_ranges = []
            in_white = False
            ws = 0
            for idx, b in enumerate(row_bytes):
                if b > 127 and not in_white:
                    in_white = True
                    ws = idx
                elif b <= 127 and in_white:
                    in_white = False
                    white_ranges.append((ws, idx - 1))
            if in_white:
                white_ranges.append((ws, IMAGE_W - 1))
            ranges_str = " ".join("[%d-%d]" % (s, e) for s, e in white_ranges) if white_ranges else "无白区"
            # 判断检测可能性: 需要中间附近有白区且两侧有黑
            diag2 = "行%d: 白%d 黑%d 白区:%s" % (row_y, white_count, black_count, ranges_str)
            painter.setPen(QColor(100, 200, 255))
            painter.drawText(8, 50, diag2)

        if self._last_click_img_pos is not None:
            img_x, img_y = self._last_click_img_pos
            px = x0 + img_x * scale
            py = y0 + img_y * scale
            painter.setPen(QPen(QColor(255, 255, 0), 1.5))
            painter.drawLine(QPointF(px - 6, py), QPointF(px + 6, py))
            painter.drawLine(QPointF(px, py - 6), QPointF(px, py + 6))
            painter.setFont(QFont("Consolas", 9))
            width_info = self._row_width_info(img_y)
            if width_info:
                lx, rx, width = width_info
                painter.drawText(8, 98, "点击坐标: x=%d y=%d  本行: L=%d R=%d W=%d" % (img_x, img_y, lx, rx, width))
            else:
                painter.drawText(8, 98, "点击坐标: x=%d y=%d" % (img_x, img_y))

        # 边线图例
        if self._show_boundaries and self._boundaries:
            painter.setFont(QFont("Microsoft YaHei", 8))
            ly = h - 60
            painter.setPen(QPen(QColor(255, 60, 60), 2))
            painter.drawLine(8, ly, 28, ly)
            painter.setPen(QColor(220, 220, 220))
            painter.drawText(32, ly + 4, "左边线")
            painter.setPen(QPen(QColor(60, 255, 60), 2))
            painter.drawLine(8, ly + 16, 28, ly + 16)
            painter.setPen(QColor(220, 220, 220))
            painter.drawText(32, ly + 20, "中线")
            painter.setPen(QPen(QColor(60, 120, 255), 2))
            painter.drawLine(8, ly + 32, 28, ly + 32)
            painter.setPen(QColor(220, 220, 220))
            painter.drawText(32, ly + 36, "右边线")

    _target_pos = None

    def set_target(self, x, y):
        self._target_pos = (x, y)
        self.update()

    def clear_target(self):
        self._target_pos = None
        self.update()


# ==============================================================================
# 遥测曲线控件
# ==============================================================================
class TelemetryPlotWidget(QWidget):
    """滚动绘制选定通道的遥测曲线。"""

    MAX_SAMPLES = 200

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(180)
        self._history = [deque(maxlen=self.MAX_SAMPLES) for _ in range(8)]
        self._visible = [False] * 8   # 默认不显示
        self._latest = [0.0] * 8
        self._manual_ranges = [None] * 8   # None=自动

    def set_channel_visible(self, idx: int, on: bool):
        self._visible[idx] = on
        self.update()

    def set_channel_range(self, idx: int, vmin=None, vmax=None):
        self._manual_ranges[idx] = (vmin, vmax)
        self.update()

    def update_telemetry(self, channels: list):
        for i, val in enumerate(channels):
            if i < 8:
                self._history[i].append(val)
                self._latest[i] = val
        self.update()

    def clear(self):
        for h in self._history:
            h.clear()
        self._latest = [0.0] * 8
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        w = self.width()
        h = self.height()
        painter.fillRect(self.rect(), QColor(25, 25, 25))

        # 边框
        painter.setPen(QPen(QColor(80, 80, 80), 1))
        painter.drawRect(0, 0, w - 1, h - 1)

        # 网格
        painter.setPen(QPen(QColor(60, 60, 60), 1, Qt.DashLine))
        for i in range(1, 4):
            y = h * i // 4
            painter.drawLine(0, y, w, y)
        for i in range(1, 8):
            x = w * i // 8
            painter.drawLine(x, 0, x, h)

        # 确定可见通道的全局 Y 范围
        visible_idxs = [i for i in range(8) if self._visible[i] and len(self._history[i]) > 1]
        if not visible_idxs:
            painter.setPen(QColor(160, 160, 160))
            painter.setFont(QFont("Microsoft YaHei", 10))
            painter.drawText(self.rect(), Qt.AlignCenter, "勾选下方通道以显示曲线")
            return

        all_vals = []
        for i in visible_idxs:
            all_vals.extend(self._history[i])
        if all_vals:
            y_min = min(all_vals)
            y_max = max(all_vals)
            if y_max - y_min < 1e-6:
                y_max = y_min + 1.0
            margin = (y_max - y_min) * 0.1
            y_min -= margin
            y_max += margin
        else:
            y_min, y_max = 0, 1

        colors = [
            QColor(255, 100, 100), QColor(100, 255, 100), QColor(100, 180, 255),
            QColor(255, 200, 80), QColor(255, 120, 255), QColor(120, 255, 255),
            QColor(200, 160, 255), QColor(255, 255, 120),
        ]

        margin_left = 50
        plot_w = w - margin_left - 5
        plot_h = h - 10
        plot_x0 = margin_left
        plot_y0 = 5

        # Y 轴刻度
        painter.setPen(QColor(120, 120, 120))
        painter.setFont(QFont("Consolas", 8))
        for i in range(5):
            val = y_max - (y_max - y_min) * i / 4
            y = plot_y0 + plot_h * i / 4
            painter.drawText(2, int(y + 4), "%8.1f" % val)
            painter.setPen(QPen(QColor(50, 50, 50), 1, Qt.DotLine))
            painter.drawLine(int(plot_x0), int(y), int(plot_x0 + plot_w), int(y))
            painter.setPen(QColor(120, 120, 120))

        # 绘制曲线
        for idx in visible_idxs:
            hist = self._history[idx]
            if len(hist) < 2:
                continue
            pen = QPen(colors[idx], 1.5)
            painter.setPen(pen)
            path = QPainterPath()
            n = len(hist)
            for j, val in enumerate(hist):
                x = plot_x0 + plot_w * j / (self.MAX_SAMPLES - 1)
                yv = plot_y0 + plot_h * (1 - (val - y_min) / (y_max - y_min))
                yv = max(plot_y0, min(plot_y0 + plot_h, yv))
                if j == 0:
                    path.moveTo(x, yv)
                else:
                    path.lineTo(x, yv)
            painter.drawPath(path)

        # 图例
        painter.setFont(QFont("Microsoft YaHei", 8))
        lx = int(plot_x0 + 5)
        ly = int(plot_y0 + 14)
        for idx in visible_idxs:
            painter.setPen(QPen(colors[idx], 2))
            painter.drawLine(lx, ly, lx + 15, ly)
            painter.setPen(QColor(220, 220, 220))
            painter.drawText(lx + 20, ly + 4, TELEMETRY_CHANNELS[idx][1])
            ly += 14
            if ly > plot_y0 + plot_h - 5:
                ly = int(plot_y0 + 14)
                lx += 120


# ==============================================================================
# 遥测面板
# ==============================================================================
class TelemetryPanel(QWidget):
    """遥测数值表 + 曲线图。"""

    def __init__(self):
        super().__init__()
        self._init_ui()

    def _init_ui(self):
        layout = QVBoxLayout(self)

        # 数值表
        value_group = QGroupBox("实时遥测数值")
        vgrid = QGridLayout(value_group)
        self._value_labels = []
        for i, (key, name, vmin, vmax) in enumerate(TELEMETRY_CHANNELS):
            row = i // 2
            col = (i % 2) * 2
            name_lbl = QLabel(name)
            name_lbl.setMinimumWidth(90)
            val_lbl = QLabel("----")
            val_lbl.setStyleSheet("color: #00ff88; font-family: Consolas; font-size: 13px; font-weight: bold;")
            val_lbl.setMinimumWidth(100)
            vgrid.addWidget(name_lbl, row, col)
            vgrid.addWidget(val_lbl, row, col + 1)
            self._value_labels.append(val_lbl)
        vgrid.setColumnStretch(1, 1)
        vgrid.setColumnStretch(3, 1)
        layout.addWidget(value_group)

        # 曲线
        plot_group = QGroupBox("遥测曲线")
        plot_layout = QVBoxLayout(plot_group)
        self._plot = TelemetryPlotWidget()
        plot_layout.addWidget(self._plot)

        # 通道选择
        chk_layout = QHBoxLayout()
        self._chk_boxes = []
        for i, (key, name, vmin, vmax) in enumerate(TELEMETRY_CHANNELS):
            chk = QCheckBox(name)
            if i in (0, 1, 3, 4, 7):   # 默认显示 状态、误差、左/右编码器、PIT诊断
                chk.setChecked(True)
                self._plot.set_channel_visible(i, True)
            chk.stateChanged.connect(lambda state, idx=i: self._plot.set_channel_visible(idx, bool(state)))
            chk_layout.addWidget(chk)
            self._chk_boxes.append(chk)
        chk_layout.addStretch()
        plot_layout.addLayout(chk_layout)
        layout.addWidget(plot_group, 1)

        # 清除按钮
        btn_layout = QHBoxLayout()
        btn_clear = QPushButton("清除曲线")
        btn_clear.clicked.connect(self._plot.clear)
        btn_layout.addStretch()
        btn_layout.addWidget(btn_clear)
        layout.addLayout(btn_layout)

    def update_telemetry(self, channels: list):
        for i, val in enumerate(channels):
            if i < len(self._value_labels):
                if i == 0:
                    state_name = ROUNDABOUT_STATE_NAMES.get(int(val), str(int(val)))
                    self._value_labels[i].setText(state_name)
                else:
                    self._value_labels[i].setText("%.2f" % val)
        self._plot.update_telemetry(channels)

    def clear(self):
        for lbl in self._value_labels:
            lbl.setText("----")
        self._plot.clear()


# ==============================================================================
# 参数下发面板
# ==============================================================================
class ParameterPanel(QWidget):
    """12 通道参数下发面板。通道1=小车启停。"""

    send_requested = pyqtSignal(int, float)
    send_mode_changed = pyqtSignal(int)   # 助手发送模式变化(1/2/3/4)

    def __init__(self):
        super().__init__()
        self._init_ui()

    def _init_ui(self):
        layout = QVBoxLayout(self)

        # 说明
        hint = QLabel("通道1: 小车启停 (0=停止, 1=启动)\n通道2: 发送模式 (1=边线+遥测 2=图像+边线+遥测 3=只边线 4=全停)\n通道3/4/5: 舵机 PD 参数 (KP/KD/LIMIT)\n通道6/7/8: 左轮速度 PID (KP/KI/KD)\n通道9/10/11: 右轮速度 PID (KP/KI/KD)")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #aaaaaa; padding: 4px;")
        layout.addWidget(hint)

        # 参数表
        grid = QGridLayout()
        self._channel_widgets = []

        # 通道1: 启停（复选框）
        lbl1 = QLabel("通道1: 小车启停")
        lbl1.setMinimumWidth(140)
        chk_enable = QCheckBox("启动小车")
        chk_enable.setChecked(False)
        btn1 = QPushButton("发送")
        btn1.clicked.connect(lambda: self._send_channel(1, 1.0 if chk_enable.isChecked() else 0.0))
        row0 = QHBoxLayout()
        row0.addWidget(chk_enable)
        row0.addWidget(btn1)
        container0 = QWidget()
        container0.setLayout(row0)
        grid.addWidget(lbl1, 0, 0)
        grid.addWidget(container0, 0, 1)
        self._channel_widgets.append({"type": "enable", "chk": chk_enable, "btn": btn1})

        # 通道2: 助手发送模式 (1=图像+边线+遥测 2=边线+遥测 3=只边线 4=全停)
        lbl2 = QLabel("通道2: 发送模式")
        lbl2.setMinimumWidth(140)
        mode_box = QGroupBox()
        mode_layout = QHBoxLayout(mode_box)
        mode_layout.setContentsMargins(4, 2, 4, 2)
        self._mode_btns = []
        mode_defs = [
            (1, "模式1\n边线+遥测",   "#3388aa"),
            (2, "模式2\n图像+边线+遥测", "#33aa33"),
            (3, "模式3\n只边线",     "#aa6633"),
            (4, "模式4\n全停",       "#888888"),
        ]
        for mnum, mtext, mcolor in mode_defs:
            mb = QPushButton(mtext)
            mb.setCheckable(True)
            mb.setChecked(mnum == 1)   # 默认选中模式1
            mb.setMinimumHeight(46)
            mb.setStyleSheet(
                "QPushButton { background-color: #444; color: #ddd; font-size: 11px; padding: 2px; text-align: center; }"
                "QPushButton:checked { background-color: %s; color: white; font-weight: bold; }" % mcolor)
            mb.clicked.connect(lambda _, n=mnum: self._set_send_mode(n))
            self._mode_btns.append((mnum, mb))
            mode_layout.addWidget(mb)
        grid.addWidget(lbl2, 1, 0)
        grid.addWidget(mode_box, 1, 1)
        self._channel_widgets.append({"type": "mode", "btns": self._mode_btns})

        # 通道3-11: 调参浮点 (3/4/5舵机PD, 6/7/8左轮PID, 9/10/11右轮PID)
        ch_defs = [
            # (通道号, 标签, 默认值, 步长, 小数位)
            (3,  "通道3: 舵机 KP",        0.36,  0.01, 3),
            (4,  "通道4: 舵机 KD",        0.08,  0.01, 3),
            (5,  "通道5: 舵机 LIMIT",    15.0,   1.0, 0),
            (6,  "通道6: 左轮 KP",        2.0,   0.1, 3),
            (7,  "通道7: 左轮 KI",        0.5,   0.1, 3),
            (8,  "通道8: 左轮 KD",        0.0,  0.05, 3),
            (9,  "通道9: 右轮 KP",        2.0,   0.1, 3),
            (10, "通道10: 右轮 KI",       0.5,   0.1, 3),
            (11, "通道11: 右轮 KD",       0.0,  0.05, 3),
        ]
        for i, (ch, label, default, step, decimals) in enumerate(ch_defs, start=2):
            lbl = QLabel(label)
            lbl.setMinimumWidth(140)
            spin = QDoubleSpinBox()
            spin.setRange(-99999, 99999)
            spin.setDecimals(decimals)
            spin.setSingleStep(step)
            spin.setValue(default)
            btn = QPushButton("发送")
            btn.clicked.connect(lambda _, c=ch, s=spin: self._send_channel(c, s.value()))
            row = QHBoxLayout()
            row.addWidget(spin)
            row.addWidget(btn)
            container = QWidget()
            container.setLayout(row)
            grid.addWidget(lbl, i, 0)
            grid.addWidget(container, i, 1)
            self._channel_widgets.append({"type": "float", "spin": spin, "btn": btn})

        grid.setColumnStretch(1, 1)
        layout.addLayout(grid)

        # 全部发送 + 急停
        btn_layout = QHBoxLayout()
        btn_stop = QPushButton("紧急停车")
        btn_stop.setStyleSheet("background-color: #cc3333; color: white; font-weight: bold; padding: 6px;")
        btn_stop.clicked.connect(lambda: self._send_channel(1, 0.0))
        btn_start = QPushButton("启动小车")
        btn_start.setStyleSheet("background-color: #33aa33; color: white; font-weight: bold; padding: 6px;")
        btn_start.clicked.connect(lambda: self._send_channel(1, 1.0))
        btn_layout.addWidget(btn_stop)
        btn_layout.addWidget(btn_start)
        btn_layout.addStretch()
        layout.addLayout(btn_layout)

        layout.addStretch()

    def _send_channel(self, channel: int, value: float):
        self.send_requested.emit(channel, value)
        if channel == 2:
            try:
                mode = int(round(value))
                if 1 <= mode <= 4:
                    self._update_mode_btns(mode)
                    self.send_mode_changed.emit(mode)
            except Exception:
                pass

    def _set_send_mode(self, mode: int):
        """设置助手发送模式(连发3次确保送达)。"""
        if not (1 <= mode <= 4):
            return
        self._update_mode_btns(mode)
        # 连发3次(无线传输可能丢包)
        for _ in range(3):
            self.send_requested.emit(2, float(mode))
        self.send_mode_changed.emit(mode)

    def _update_mode_btns(self, mode: int):
        """更新模式按钮选中状态(互斥)。"""
        for mnum, mb in self._mode_btns:
            mb.setChecked(mnum == mode)


# ==============================================================================
# 日志面板
# ==============================================================================
class LogWidget(QWidget):
    """日志面板: 文本日志显示 + 日志记录启停 + 保存/读取日志文件 + 遥测CSV记录。"""

    def __init__(self):
        super().__init__()
        self._recording = False
        self._log_records = []          # 内存中的日志记录列表
        self._telemetry_records = []    # 遥测数据记录列表
        self._record_start_time = None
        self._init_ui()

    def _init_ui(self):
        from PyQt5.QtWidgets import QPlainTextEdit
        layout = QVBoxLayout(self)

        # 文本日志显示
        self._text = QPlainTextEdit()
        self._text.setReadOnly(True)
        self._text.setMaximumBlockCount(2000)
        self._text.setStyleSheet("font-family: Consolas; font-size: 12px;")
        layout.addWidget(self._text)

        # 记录控制行
        ctrl_layout = QHBoxLayout()
        self._btn_record = QPushButton("开始记录")
        self._btn_record.setStyleSheet("background-color: #33aa33; color: white; font-weight: bold; padding: 6px;")
        self._btn_record.clicked.connect(self._toggle_record)
        ctrl_layout.addWidget(self._btn_record)

        self._record_status = QLabel("未记录")
        self._record_status.setStyleSheet("color: #888; padding: 0 10px;")
        ctrl_layout.addWidget(self._record_status)

        ctrl_layout.addStretch()

        self._record_count_lbl = QLabel("记录: 0 条日志 / 0 条遥测")
        ctrl_layout.addWidget(self._record_count_lbl)
        layout.addLayout(ctrl_layout)

        # 文件操作行
        file_layout = QHBoxLayout()
        btn_save_log = QPushButton("保存日志")
        btn_save_log.clicked.connect(self._save_log)
        file_layout.addWidget(btn_save_log)

        btn_save_telemetry = QPushButton("保存遥测CSV")
        btn_save_telemetry.clicked.connect(self._save_telemetry_csv)
        file_layout.addWidget(btn_save_telemetry)

        btn_load_log = QPushButton("读取日志文件")
        btn_load_log.clicked.connect(self._load_log)
        file_layout.addWidget(btn_load_log)

        btn_clear = QPushButton("清除显示")
        btn_clear.clicked.connect(self._clear_display)
        file_layout.addStretch()
        file_layout.addWidget(btn_clear)
        layout.addLayout(file_layout)

    def _toggle_record(self):
        if self._recording:
            self._recording = False
            self._btn_record.setText("开始记录")
            self._btn_record.setStyleSheet("background-color: #33aa33; color: white; font-weight: bold; padding: 6px;")
            self._record_status.setText("已停止 (本次 %s ~ %s)" % (
                self._record_start_time.strftime("%H:%M:%S") if self._record_start_time else "-",
                datetime.now().strftime("%H:%M:%S")))
            self._record_status.setStyleSheet("color: #888; padding: 0 10px;")
            self.append("日志记录停止, 共 %d 条日志 / %d 条遥测" % (
                len(self._log_records), len(self._telemetry_records)))
        else:
            self._recording = True
            self._record_start_time = datetime.now()
            self._btn_record.setText("停止记录")
            self._btn_record.setStyleSheet("background-color: #cc3333; color: white; font-weight: bold; padding: 6px;")
            self._record_status.setText("记录中...")
            self._record_status.setStyleSheet("color: #ff4444; font-weight: bold; padding: 0 10px;")
            self.append("日志记录开始: %s" % self._record_start_time.strftime("%Y-%m-%d %H:%M:%S"))

    def append(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        display_msg = "[%s] %s" % (ts, msg)
        self._text.appendPlainText(display_msg)
        if self._recording:
            self._log_records.append({
                "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
                "type": "log",
                "message": msg
            })
            self._update_count()

    def record_telemetry(self, channels: list):
        """记录遥测数据(供 MainWindow 在收到 oscilloscope 帧时调用)。"""
        if not self._recording:
            return
        record = {"timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]}
        for i, val in enumerate(channels):
            record["ch%d" % i] = val
        self._telemetry_records.append(record)
        self._update_count()

    def _update_count(self):
        self._record_count_lbl.setText("记录: %d 条日志 / %d 条遥测" % (
            len(self._log_records), len(self._telemetry_records)))

    def _save_log(self):
        if not self._log_records:
            QMessageBox.information(self, "提示", "没有日志记录可保存, 请先点击\"开始记录\"")
            return
        default_name = "smartcar_log_%s.txt" % datetime.now().strftime("%Y%m%d_%H%M%S")
        fname, _ = QFileDialog.getSaveFileName(self, "保存日志文件", default_name,
                                              "文本文件 (*.txt);;所有文件 (*)")
        if not fname:
            return
        try:
            with open(fname, "w", encoding="utf-8") as f:
                f.write("# 智能车上位机日志\n")
                f.write("# 保存时间: %s\n" % datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
                if self._record_start_time:
                    f.write("# 记录起止: %s ~ %s\n" % (
                        self._record_start_time.strftime("%Y-%m-%d %H:%M:%S"),
                        datetime.now().strftime("%Y-%m-%d %H:%M:%S")))
                f.write("# 日志条数: %d\n" % len(self._log_records))
                f.write("# 列: timestamp, type, message\n")
                f.write("\n")
                for r in self._log_records:
                    f.write("[%s] %s: %s\n" % (r["timestamp"], r["type"], r["message"]))
            self.append("日志已保存: %s (%d 条)" % (fname, len(self._log_records)))
        except Exception as e:
            QMessageBox.critical(self, "保存失败", str(e))

    def _save_telemetry_csv(self):
        if not self._telemetry_records:
            QMessageBox.information(self, "提示", "没有遥测数据可保存, 请先点击\"开始记录\"")
            return
        default_name = "smartcar_telemetry_%s.csv" % datetime.now().strftime("%Y%m%d_%H%M%S")
        fname, _ = QFileDialog.getSaveFileName(self, "保存遥测CSV", default_name,
                                              "CSV 文件 (*.csv);;所有文件 (*)")
        if not fname:
            return
        try:
            with open(fname, "w", newline="", encoding="utf-8-sig") as f:
                writer = csv.writer(f)
                # 表头: timestamp + 各通道名称
                header = ["timestamp"] + [TELEMETRY_CHANNELS[i][1] for i in range(8)]
                writer.writerow(header)
                for r in self._telemetry_records:
                    row = [r["timestamp"]] + [r.get("ch%d" % i, "") for i in range(8)]
                    writer.writerow(row)
            self.append("遥测CSV已保存: %s (%d 条)" % (fname, len(self._telemetry_records)))
        except Exception as e:
            QMessageBox.critical(self, "保存失败", str(e))

    def _load_log(self):
        fname, _ = QFileDialog.getOpenFileName(self, "读取日志文件", "",
                                               "文本文件 (*.txt);;CSV 文件 (*.csv);;所有文件 (*)")
        if not fname:
            return
        try:
            self._text.clear()
            with open(fname, "r", encoding="utf-8") as f:
                content = f.read()
            self._text.setPlainText(content)
            self.append("已加载日志文件: %s" % fname)
        except Exception as e:
            QMessageBox.critical(self, "读取失败", str(e))

    def _clear_display(self):
        self._text.clear()

    def is_recording(self):
        return self._recording


# ==============================================================================
# 主窗口
# ==============================================================================
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("智能车上位机调试软件 - Seekfree Assistant 协议")
        self.resize(1280, 800)

        self._server_thread = None
        self._current_telemetry = None
        self._init_ui()
        self._init_menu()
        self._refresh_local_ip()

    def _init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)

        # 顶部工具栏
        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel("监听端口:"))
        self._port_spin = QSpinBox()
        self._port_spin.setRange(1, 65535)
        self._port_spin.setValue(8186)
        toolbar.addWidget(self._port_spin)

        self._btn_start = QPushButton("启动服务器")
        self._btn_start.clicked.connect(self._on_toggle_server)
        toolbar.addWidget(self._btn_start)

        self._status_lbl = QLabel("服务器未启动")
        self._status_lbl.setStyleSheet("color: #ff8844; font-weight: bold; padding: 0 10px;")
        toolbar.addWidget(self._status_lbl)

        toolbar.addStretch()

        self._ip_lbl = QLabel("本机IP: --")
        toolbar.addWidget(self._ip_lbl)

        # 图像选项
        toolbar.addWidget(QLabel("  "))
        self._chk_boundary = QCheckBox("显示边线")
        self._chk_boundary.setChecked(True)
        self._chk_boundary.stateChanged.connect(self._on_show_boundary)
        toolbar.addWidget(self._chk_boundary)

        self._chk_grid = QCheckBox("网格")
        self._chk_grid.stateChanged.connect(self._on_show_grid)
        toolbar.addWidget(self._chk_grid)

        # 发送模式状态指示灯
        toolbar.addWidget(QLabel("   "))
        self._mode_indicator = SendModeIndicator()
        toolbar.addWidget(self._mode_indicator)

        main_layout.addLayout(toolbar)

        # 主分割
        splitter = QSplitter(Qt.Horizontal)

        # 左侧: 图像
        self._image_widget = ImageDisplayWidget()
        splitter.addWidget(self._image_widget)

        # 右侧: 标签页
        self._tabs = QTabWidget()
        self._telemetry_panel = TelemetryPanel()
        self._param_panel = ParameterPanel()
        self._log_widget = LogWidget()
        self._tabs.addTab(self._telemetry_panel, "遥测数据")
        self._tabs.addTab(self._param_panel, "参数下发")
        self._tabs.addTab(self._log_widget, "日志")
        splitter.addWidget(self._tabs)

        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)
        splitter.setSizes([760, 520])
        main_layout.addWidget(splitter, 1)

        # 状态栏
        self._statusbar = self.statusBar()
        self._statusbar.showMessage("就绪")
        self._bytes_label = QLabel("接收: 0 字节 | 解析: 0 帧")
        self._statusbar.addPermanentWidget(self._bytes_label)
        # 帧速率诊断: 每秒更新图像/遥测接收速率
        self._rate_label = QLabel("速率: 图像 0帧/s | 遥测 0帧/s")
        self._rate_label.setStyleSheet("color: #0066cc; padding: 0 10px;")
        self._statusbar.addPermanentWidget(self._rate_label)
        self._last_rate_counts = {"camera_image": 0, "camera_dot": 0, "oscilloscope": 0}
        self._rate_timer = QTimer(self)
        self._rate_timer.timeout.connect(self._update_rate)
        self._rate_timer.start(1000)

    def _init_menu(self):
        menubar = self.menuBar()
        file_menu = menubar.addMenu("文件(&F)")

        act_save = file_menu.addAction("保存图像快照(&S)")
        act_save.setShortcut("Ctrl+S")
        act_save.triggered.connect(self._save_snapshot)

        file_menu.addSeparator()
        act_quit = file_menu.addAction("退出(&Q)")
        act_quit.setShortcut("Ctrl+Q")
        act_quit.triggered.connect(self.close)

        help_menu = menubar.addMenu("帮助(&H)")
        act_about = help_menu.addAction("关于(&A)")
        act_about.triggered.connect(self._show_about)

    def _refresh_local_ip(self):
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
            s.close()
        except Exception:
            ip = "127.0.0.1"
        self._ip_lbl.setText("本机IP: %s  (单片机 WIFI_SPI_TARGET_IP 需设为此地址)" % ip)

    def _on_toggle_server(self):
        if self._server_thread and self._server_thread.isRunning():
            self._server_thread.stop()
            self._server_thread.wait()
            self._server_thread = None
            self._btn_start.setText("启动服务器")
            self._image_widget.clear_display()
            self._telemetry_panel.clear()
            return

        port = self._port_spin.value()
        self._server_thread = TcpServerThread(port)
        self._server_thread.frame_received.connect(self._on_frame_received)
        self._server_thread.status_changed.connect(self._on_status_changed)
        self._server_thread.log_message.connect(self._log_widget.append)
        self._server_thread.bytes_count_changed.connect(self._on_bytes_changed)
        self._server_thread.frames_count_changed.connect(self._on_frames_changed)
        self._param_panel.send_requested.connect(self._server_thread.request_send_parameter)
        self._param_panel.send_mode_changed.connect(self._mode_indicator.set_mode)
        self._server_thread.start()
        self._btn_start.setText("停止服务器")

    def _on_bytes_changed(self, count: int):
        self._bytes_count = count
        self._bytes_label.setText("接收: %d 字节 | 解析: %d 帧" % (
            count, getattr(self, "_frames_count", 0)))

    def _on_frames_changed(self, count: int):
        self._frames_count = count
        self._bytes_label.setText("接收: %d 字节 | 解析: %d 帧" % (
            getattr(self, "_bytes_count", 0), count))

    def _update_rate(self):
        """每秒更新帧速率显示，用于诊断通信状态。"""
        if not hasattr(self, "_frame_type_counts"):
            return
        cur = self._frame_type_counts
        last = self._last_rate_counts
        img_rate = cur.get("camera_image", 0) - last.get("camera_image", 0)
        tel_rate = cur.get("oscilloscope", 0) - last.get("oscilloscope", 0)
        self._last_rate_counts = dict(cur)
        self._rate_label.setText("速率: 图像 %d帧/s | 遥测 %d帧/s" % (img_rate, tel_rate))
        # 颜色提示: 图像速率为0时用红色
        if img_rate == 0 and tel_rate == 0:
            self._rate_label.setStyleSheet("color: #ff4444; padding: 0 10px; font-weight: bold;")
        elif img_rate == 0:
            self._rate_label.setStyleSheet("color: #ff8800; padding: 0 10px; font-weight: bold;")
        else:
            self._rate_label.setStyleSheet("color: #0066cc; padding: 0 10px;")

    def _on_frame_received(self, frame: dict):
        ftype = frame.get("type")
        if not hasattr(self, "_frame_type_counts"):
            self._frame_type_counts = {"camera_image": 0, "camera_dot": 0, "oscilloscope": 0}
        self._frame_type_counts[ftype] = self._frame_type_counts.get(ftype, 0) + 1

        if ftype == "camera_image":
            self._image_widget.update_image(frame)
            self._mode_indicator.on_image_received()
            data_len = len(frame["data"]) if frame.get("data") else 0
            self._statusbar.showMessage(
                "图像帧 %dx%d 通道:%d 数据:%d字节 no_image:%d" % (
                    frame["width"], frame["height"], frame["camera_type"],
                    data_len, 1 if frame.get("data") is None else 0))
        elif ftype == "camera_dot":
            self._image_widget.update_boundaries(frame)
            self._mode_indicator.on_boundary_received()
        elif ftype == "oscilloscope":
            channels = frame["channels"]
            self._telemetry_panel.update_telemetry(channels)
            self._current_telemetry = channels
            self._mode_indicator.on_telemetry_received()
            # 若日志记录中, 同时记录遥测数据
            if self._log_widget.is_recording():
                self._log_widget.record_telemetry(channels)

        # 更新帧类型统计显示
        c = self._frame_type_counts
        self._bytes_label.setText(
            "接收: %d字节 | 解析: %d帧 | 图像:%d 边线:%d 遥测:%d" % (
                getattr(self, "_bytes_count", 0),
                getattr(self, "_frames_count", 0),
                c.get("camera_image", 0),
                c.get("camera_dot", 0),
                c.get("oscilloscope", 0)))

    def _on_status_changed(self, msg: str, connected: bool):
        self._status_lbl.setText(msg)
        if connected:
            self._status_lbl.setStyleSheet("color: #44ff44; font-weight: bold; padding: 0 10px;")
        else:
            self._status_lbl.setStyleSheet("color: #ff8844; font-weight: bold; padding: 0 10px;")

    def _on_show_boundary(self):
        self._image_widget.set_show_boundaries(self._chk_boundary.isChecked())

    def _on_show_grid(self):
        self._image_widget.set_show_grid(self._chk_grid.isChecked())

    def _save_snapshot(self):
        img_data = self._image_widget.get_current_image()
        if img_data is None:
            QMessageBox.information(self, "提示", "当前没有图像数据")
            return
        fname, _ = QFileDialog.getSaveFileName(self, "保存图像快照",
                                               "smartcar_snapshot_%s.png" % time.strftime("%Y%m%d_%H%M%S"),
                                               "PNG 文件 (*.png);;所有文件 (*)")
        if not fname:
            return
        qimg = QImage(img_data, IMAGE_W, IMAGE_H, IMAGE_W, QImage.Format_Grayscale8)
        qimg.save(fname)
        self._log_widget.append("图像快照已保存: %s" % fname)

    def _show_about(self):
        QMessageBox.about(self, "关于",
                          "<b>智能车上位机调试软件</b><br><br>"
                          "基于逐飞助手(Seekfree Assistant) TCP 协议<br>"
                          "与 STC32G144K + WiFi-SPI 模块通信<br><br>"
                          "功能: 摄像头图像显示 + 边线叠加 + 遥测曲线 + 参数下发<br><br"
                          ">Python + PyQt5")

    def closeEvent(self, event):
        if self._server_thread and self._server_thread.isRunning():
            self._server_thread.stop()
            self._server_thread.wait()
        event.accept()


# ==============================================================================
# 入口
# ==============================================================================
def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    # 深色主题样式
    app.setStyleSheet("""
        QMainWindow { background-color: #2b2b2b; }
        QWidget { color: #dddddd; background-color: #2b2b2b; }
        QGroupBox { border: 1px solid #555; border-radius: 4px; margin-top: 10px; padding-top: 10px; }
        QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }
        QPushButton { background-color: #3a3a3a; border: 1px solid #666; padding: 4px 12px; border-radius: 3px; }
        QPushButton:hover { background-color: #4a4a4a; }
        QPushButton:pressed { background-color: #2a2a2a; }
        QSpinBox, QDoubleSpinBox { background-color: #1e1e1e; border: 1px solid #555; padding: 2px; border-radius: 2px; }
        QCheckBox { spacing: 5px; }
        QTabWidget::pane { border: 1px solid #555; }
        QTabBar::tab { background: #3a3a3a; padding: 6px 14px; border: 1px solid #555; border-bottom: none; border-top-left-radius: 3px; border-top-right-radius: 3px; margin-right: 2px; }
        QTabBar::tab:selected { background: #4a6a9a; }
        QLabel { background: transparent; }
        QStatusBar { background-color: #1e1e1e; }
        QScrollArea { border: none; }
        QPlainTextEdit { background-color: #1e1e1e; border: 1px solid #555; }
        QSplitter::handle { background-color: #444; }
    """)

    window = MainWindow()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
