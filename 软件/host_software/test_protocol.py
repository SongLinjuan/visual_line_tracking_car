#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""协议解析器单元测试（无 GUI 依赖）。"""
import sys
import os
import struct

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from smartcar_assistant import (
    SeekfreeProtocolParser, build_parameter_frame,
    IMAGE_W, IMAGE_H,
)


def test_camera_image():
    parser = SeekfreeProtocolParser()
    # 0xAA, 0x02, camera_type_byte(0x42=MT9V03X: type=2<<5), 0x08(len), w_lo, w_hi, h_lo, h_hi
    # STC32 小端: width=188(0x00BC) 翻转后 0xBC00, 小端传输 [BC, 00]
    header = bytes([0xAA, 0x02, 0x42, 0x08,
                    IMAGE_W & 0xFF, (IMAGE_W >> 8) & 0xFF,
                    IMAGE_H & 0xFF, (IMAGE_H >> 8) & 0xFF])
    img_data = bytes([128] * (IMAGE_W * IMAGE_H))
    frame_data = header + img_data
    frames = parser.feed(frame_data)
    assert len(frames) == 1, "Expected 1 frame, got %d" % len(frames)
    assert frames[0]["type"] == "camera_image"
    assert frames[0]["width"] == IMAGE_W, "width=%d expected %d" % (frames[0]["width"], IMAGE_W)
    assert frames[0]["height"] == IMAGE_H, "height=%d expected %d" % (frames[0]["height"], IMAGE_H)
    assert len(frames[0]["data"]) == IMAGE_W * IMAGE_H
    print("Test 1 (camera image) PASSED")


def test_oscilloscope():
    parser = SeekfreeProtocolParser()
    ch_count = 8
    vals = [1.0, -5.5, 75.0, 80.0, 100.0, 60.0, 1500.0, 1.0]
    data = bytearray()
    data.append(0xAA)
    data.append(0x10 | ch_count)
    data.append(0)  # checksum placeholder
    data.append(0)  # reserved
    for v in vals:
        data.extend(struct.pack(">f", v))
    data[2] = sum(data) & 0xFF
    frames = parser.feed(bytes(data))
    assert len(frames) == 1, "Expected 1 osc frame, got %d" % len(frames)
    assert frames[0]["type"] == "oscilloscope"
    assert len(frames[0]["channels"]) == 8
    for i, v in enumerate(vals):
        assert abs(frames[0]["channels"][i] - v) < 0.01, \
            "Channel %d mismatch: %f != %f" % (i, frames[0]["channels"][i], v)
    print("Test 2 (oscilloscope) PASSED")


def test_camera_dot():
    parser = SeekfreeProtocolParser()
    dot_num = IMAGE_H  # 120
    dot_type = (0 << 6) | (0 << 5) | 3  # X-axis, 8-bit, 3 boundaries
    valid_flag = 0x07  # bits 0,1,2
    # STC32 小端: dot_num 按小端传输
    header = bytes([0xAA, 0x03, dot_type, 0x00,
                    dot_num & 0xFF, (dot_num >> 8) & 0xFF, valid_flag, 0x00])
    arr1 = bytes(range(120))
    arr2 = bytes([94] * 120)
    arr3 = bytes([188 - 1 - x for x in range(120)])
    frame = header + arr1 + arr2 + arr3
    frames = parser.feed(frame)
    assert len(frames) == 1
    assert frames[0]["type"] == "camera_dot"
    assert len(frames[0]["boundaries"]) == 3
    print("Test 3 (camera dot) PASSED")


def test_parameter_frame():
    pf = build_parameter_frame(1, 1.0)
    assert pf[0] == 0x55
    assert pf[1] == 0x20
    assert pf[2] == 1
    val = struct.unpack(">f", pf[4:8])[0]
    assert abs(val - 1.0) < 0.001
    print("Test 4 (parameter frame) PASSED")


def test_split_data():
    parser = SeekfreeProtocolParser()
    header = bytes([0xAA, 0x02, 0x42, 0x08,
                    IMAGE_W & 0xFF, (IMAGE_W >> 8) & 0xFF,
                    IMAGE_H & 0xFF, (IMAGE_H >> 8) & 0xFF])
    img_data = bytes([128] * (IMAGE_W * IMAGE_H))
    frame_data = header + img_data
    frames_a = parser.feed(frame_data[:50])
    assert len(frames_a) == 0
    frames_b = parser.feed(frame_data[50:])
    assert len(frames_b) == 1
    print("Test 5 (split data) PASSED")


def test_garbage_recovery():
    """测试在帧头前有垃圾数据时的恢复。"""
    parser = SeekfreeProtocolParser()
    garbage = bytes([0x01, 0x02, 0x03, 0xFF])
    header = bytes([0xAA, 0x02, 0x42, 0x08,
                    IMAGE_W & 0xFF, (IMAGE_W >> 8) & 0xFF,
                    IMAGE_H & 0xFF, (IMAGE_H >> 8) & 0xFF])
    img_data = bytes([128] * (IMAGE_W * IMAGE_H))
    frame_data = garbage + header + img_data
    frames = parser.feed(frame_data)
    assert len(frames) == 1
    print("Test 6 (garbage recovery) PASSED")


def test_multi_frame():
    """测试一次收到多个帧。"""
    parser = SeekfreeProtocolParser()
    header = bytes([0xAA, 0x02, 0x42, 0x08,
                    IMAGE_W & 0xFF, (IMAGE_W >> 8) & 0xFF,
                    IMAGE_H & 0xFF, (IMAGE_H >> 8) & 0xFF])
    img_data = bytes([128] * (IMAGE_W * IMAGE_H))
    frame1 = header + img_data
    frame2 = header + img_data
    frames = parser.feed(frame1 + frame2)
    assert len(frames) == 2
    print("Test 7 (multi-frame) PASSED")


if __name__ == "__main__":
    test_camera_image()
    test_oscilloscope()
    test_camera_dot()
    test_parameter_frame()
    test_split_data()
    test_garbage_recovery()
    test_multi_frame()
    print()
    print("All protocol tests PASSED!")
