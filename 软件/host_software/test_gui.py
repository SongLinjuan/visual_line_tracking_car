#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""GUI 冒烟测试：验证主窗口能正常构造与显示后退出。
使用 QT_QPA_PLATFORM=offscreen 避免实际弹出窗口，适合 CI/无头环境。"""
import os
import sys

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication
from smartcar_assistant import (
    MainWindow, TcpServerThread, SeekfreeProtocolParser,
    build_parameter_frame, ImageDisplayWidget, TelemetryPanel,
    ParameterPanel, TelemetryPlotWidget, LogWidget,
)


def main():
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()

    # 1. 验证子部件存在
    assert win._image_widget is not None
    assert win._telemetry_panel is not None
    assert win._param_panel is not None
    assert win._log_widget is not None
    assert win._port_spin.value() == 8086
    print("[OK] MainWindow 构造成功，子部件齐全")

    # 2. 验证图像控件能处理空图像与带数据图像
    img_frame = {
        "type": "camera_image", "camera_type": 2,
        "width": 188, "height": 120, "boundary_num": 0,
        "data": bytes([128] * (188 * 120)),
    }
    win._image_widget.update_image(img_frame)
    assert win._image_widget.get_current_image() is not None
    print("[OK] ImageDisplayWidget 接收图像帧正常")

    # 3. 验证遥测面板
    channels = [0.0, -3.5, 75.0, 88.0, 100.0, 60.0, 1500.0, 1.0]
    win._telemetry_panel.update_telemetry(channels)
    assert win._telemetry_panel._value_labels[0].text() == "TRACK(循迹)"
    assert win._telemetry_panel._value_labels[7].text() == "是"
    print("[OK] TelemetryPanel 数值与状态枚举显示正常")

    # 4. 验证遥测曲线（step3 已通过 panel 调用过一次 update_telemetry）
    plot = win._telemetry_panel._plot
    plot.set_channel_visible(0, True)
    plot.set_channel_visible(1, True)
    plot.update_telemetry(channels)   # 第二次追加
    assert len(plot._history[0]) == 2
    assert len(plot._history[1]) == 2
    assert plot._visible[0] is True
    assert plot._visible[1] is True
    print("[OK] TelemetryPlotWidget 接收数据与可见性正常")

    # 5. 验证参数面板信号
    received = []
    win._param_panel.send_requested.connect(lambda c, v: received.append((c, v)))
    # 触发通道1 启动
    win._param_panel._channel_widgets[0]["chk"].setChecked(True)
    win._param_panel._channel_widgets[0]["btn"].click()
    assert received == [(1, 1.0)], "got %r" % received
    print("[OK] ParameterPanel 通道1 启停信号正常")

    # 6. 验证参数帧构造
    frame = build_parameter_frame(1, 1.0)
    assert frame[0] == 0x55 and frame[1] == 0x20 and frame[2] == 1
    print("[OK] 参数帧构造正常: %s" % frame.hex())

    # 7. 验证 TCP 服务器线程可启动/停止（不绑定真实端口冲突）
    srv = TcpServerThread(port=0)  # 0 让系统分配端口
    # 不真正 run，只验证对象可构造
    assert srv.port == 0
    print("[OK] TcpServerThread 构造正常")

    # 8. 验证日志面板
    win._log_widget.append("测试日志")
    assert "测试日志" in win._log_widget._text.toPlainText()
    print("[OK] LogWidget 日志追加正常")

    # 9. 验证边线显示开关
    win._chk_boundary.setChecked(False)
    assert win._image_widget._show_boundaries is False
    win._chk_boundary.setChecked(True)
    assert win._image_widget._show_boundaries is True
    print("[OK] 边线显示开关正常")

    # 10. 强制重绘（验证 paintEvent 不抛异常）
    win._image_widget.update()
    win._telemetry_panel._plot.update()
    app.processEvents()
    print("[OK] paintEvent 触发无异常")

    # 100ms 后退出
    QTimer.singleShot(100, app.quit)
    app.exec_()

    print()
    print("GUI 冒烟测试全部通过！")
    return 0


if __name__ == "__main__":
    sys.exit(main())
