#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""采集逐飞助手协议中的完整图像、边线和遥测数据。

示例：
    python host_software/capture_frames.py --port 8186 --outdir host_software/runs/run01

输出：
    images/                 每幅完整灰度图（PNG）
    frames.csv              图像帧索引和主机接收时间
    telemetry.csv           每个遥测包的全部通道
    boundaries.csv          每个边线包的完整数组（JSON）
    events.csv              三类协议包的到达顺序，便于逐帧关联
    capture_summary.txt     帧率、包数量和疑似丢帧统计

脚本只运行在电脑上，不占用单片机算力。单片机逐帧发送图像本身仍会产生传输耗时。
"""

import argparse
import csv
import json
import os
import queue
import socket
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from smartcar_assistant import SeekfreeProtocolParser


LEGACY_TELEMETRY_NAMES = [
    "target_state", "visual_error", "steer_angle", "encoder_left",
    "encoder_right", "left_duty", "right_duty", "telemetry_count",
]

AI_COMMON_TELEMETRY_NAMES = [
    "frame_id", "mcu_time_ms", "image_threshold", "status_flags",
    "track_confidence", "far_error", "near_error", "visual_error",
]

AI_OUTPUT_TELEMETRY_NAMES = [
    *AI_COMMON_TELEMETRY_NAMES,
    "diag_frame_interval_ms", "diag_process_time_ms",
    "diag_send_image_time_ms", "diag_prev_send_telemetry_time_ms",
    "steer_offset", "steer_angle",
    "encoder_left", "encoder_right", "left_duty", "right_duty",
    "target_state",
]


def save_png(path, image):
    """优先用 Pillow；没有 Pillow 时退回 matplotlib。"""
    try:
        from PIL import Image
        Image.fromarray(image, mode="L").save(path, compress_level=1)
    except ImportError:
        import matplotlib.pyplot as plt
        plt.imsave(path, image, cmap="gray", vmin=0, vmax=255)


class ImageWriter(threading.Thread):
    """后台保存图像，避免磁盘压缩阻塞 TCP 接收。"""

    def __init__(self, max_pending=256):
        super().__init__(daemon=True)
        self.items = queue.Queue(maxsize=max_pending)
        self.error = None

    def submit(self, path, image):
        self.items.put((path, image))

    def finish(self):
        self.items.put(None)
        self.join()
        if self.error:
            raise self.error

    def run(self):
        try:
            while True:
                item = self.items.get()
                if item is None:
                    break
                save_png(*item)
        except Exception as exc:
            self.error = exc


def unique_outdir(path):
    if os.path.exists(path) and os.listdir(path):
        return f"{path}_{time.strftime('%Y%m%d_%H%M%S')}"
    return path


def estimate_frame_stats(timestamps):
    if len(timestamps) < 2:
        return {"frames": len(timestamps)}
    intervals = np.diff(np.asarray(timestamps, dtype=float))
    median_dt = float(np.median(intervals))
    mean_dt = float(np.mean(intervals))
    drops = 0
    if median_dt > 0:
        drops = int(sum(max(0, round(dt / median_dt) - 1) for dt in intervals))
    return {
        "frames": len(timestamps),
        "duration_s": timestamps[-1] - timestamps[0],
        "average_fps": 1.0 / mean_dt if mean_dt > 0 else 0.0,
        "mean_interval_s": mean_dt,
        "median_interval_s": median_dt,
        # TCP packets can arrive in bursts, so this is not an actual MCU frame-loss count.
        "host_timing_gap_estimate_not_frame_loss": drops,
    }


def run_server(port, outdir, duration=None, max_frames=None):
    outdir = unique_outdir(outdir)
    image_dir = os.path.join(outdir, "images")
    os.makedirs(image_dir, exist_ok=True)

    files = {
        name: open(os.path.join(outdir, name), "w", newline="", encoding="utf-8")
        for name in ("frames.csv", "telemetry.csv", "boundaries.csv", "events.csv")
    }
    frame_csv = csv.writer(files["frames.csv"])
    telemetry_csv = csv.writer(files["telemetry.csv"])
    boundary_csv = csv.writer(files["boundaries.csv"])
    event_csv = csv.writer(files["events.csv"])
    frame_csv.writerow(["image_index", "host_time_s", "width", "height",
                        "camera_type", "boundary_num", "file", "bytes"])
    telemetry_csv.writerow(["telemetry_index", "host_time_s", "channel_count",
                            "linked_image_index", "linked_boundary_index", "schema",
                            "packet_pair_valid"]
                           + AI_OUTPUT_TELEMETRY_NAMES
                           + ["track_state", "run_enable", "differential_active"])
    boundary_csv.writerow(["boundary_index", "host_time_s", "boundary_type",
                           "dot_num", "valid_flag", "is_16bit", "arrays_json"])
    event_csv.writerow(["event_index", "host_time_s", "type", "type_index"])

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", port))
    server.listen(1)
    print(f"Listening on 0.0.0.0:{port}; output: {outdir}")
    client, address = server.accept()
    print("Connected by", address)
    client.settimeout(1.0)

    parser = SeekfreeProtocolParser()
    image_writer = ImageWriter()
    image_writer.start()
    start = time.time()
    image_times = []
    counts = {"camera_image": 0, "camera_dot": 0, "oscilloscope": 0}
    event_index = 0
    latest_image_index = ""
    latest_boundary_index = ""
    pending_packet_a = None
    telemetry_sample_count = 0

    try:
        while True:
            if duration and time.time() - start >= duration:
                break
            if max_frames and counts["camera_image"] >= max_frames:
                break
            try:
                data = client.recv(65536)
            except socket.timeout:
                continue
            if not data:
                print("Connection closed by device")
                break

            for packet in parser.feed(data):
                now = time.time()
                packet_type = packet["type"]
                type_index = counts[packet_type]
                counts[packet_type] += 1
                event_csv.writerow([event_index, f"{now:.6f}", packet_type, type_index])
                event_index += 1

                if packet_type == "camera_image":
                    latest_image_index = type_index
                    payload = packet.get("data")
                    filename = ""
                    byte_count = 0
                    if payload is not None:
                        width = packet["width"]
                        height = packet["height"]
                        image = np.frombuffer(payload, dtype=np.uint8).reshape(height, width).copy()
                        filename = f"images/frame_{type_index:06d}.png"
                        image_writer.submit(os.path.join(outdir, filename), image)
                        byte_count = len(payload)
                    frame_csv.writerow([
                        type_index, f"{now:.6f}", packet.get("width"), packet.get("height"),
                        packet.get("camera_type"), packet.get("boundary_num"), filename, byte_count,
                    ])
                    image_times.append(now)
                    if type_index % 25 == 0:
                        print(f"received image {type_index}, pending saves={image_writer.items.qsize()}")

                elif packet_type == "camera_dot":
                    latest_boundary_index = type_index
                    boundary_csv.writerow([
                        type_index, f"{now:.6f}", packet["boundary_type"], packet["dot_num"],
                        packet["valid_flag"], int(packet["is_16bit"]),
                        json.dumps(packet["boundaries"], ensure_ascii=False, separators=(",", ":")),
                    ])

                elif packet_type == "oscilloscope":
                    channels = list(packet["channels"])
                    if len(channels) == 8:
                        flags = int(round(channels[3]))
                        is_ai_packet_a = (
                            (0.0 <= channels[2] <= 255.0)
                            and (0 <= flags <= 255)
                            and ((flags & 0x03) <= 3)
                        )
                        # AI dataset mode sends telemetry as an 8-channel packet A
                        # followed by a 7-channel packet B with the same frame id.
                        # Normal debug mode sends one standalone 8-channel legacy
                        # packet: target_state, visual_error, steer_angle,
                        # encoders, duties and the MCU millisecond timestamp.
                        if is_ai_packet_a:
                            pending_packet_a = {
                                "channels": channels,
                                "host_time": now,
                                "image_index": latest_image_index,
                                "boundary_index": latest_boundary_index,
                            }
                        else:
                            target_state = channels[0]
                            telemetry_csv.writerow([
                                telemetry_sample_count, f"{now:.6f}", 8,
                                latest_image_index, latest_boundary_index,
                                "legacy_8ch", 1,
                                telemetry_sample_count, channels[7], "", "",
                                "", "", "", channels[1],
                                "", "", "", "",
                                "", channels[2],
                                channels[3], channels[4],
                                channels[5], channels[6],
                                target_state,
                                "", "", "",
                            ])
                            telemetry_sample_count += 1
                    elif len(channels) == 7 and pending_packet_a is not None:
                        packet_a = pending_packet_a
                        pending_packet_a = None
                        frame_a = packet_a["channels"][0]
                        frame_b = channels[0]
                        pair_valid = int(frame_a == frame_b)
                        flags = int(round(packet_a["channels"][3]))
                        track_state = flags & 0x03
                        run_enable = 1 if flags & 0x04 else 0
                        differential_active = 1 if flags & 0x08 else 0
                        target_state = (flags >> 4) & 0x07
                        timing_diag = bool(flags & 0x80)
                        common_values = packet_a["channels"][:8]
                        if timing_diag:
                            values = (
                                common_values
                                + channels[1:5]
                                + channels[5:7]
                                + ["", "", "", ""]
                                + [float(target_state)]
                            )
                            schema = "ai_dataset_v3_timing_diag"
                        else:
                            values = (
                                common_values
                                + ["", "", "", ""]
                                + channels[1:3]
                                + channels[3:7]
                                + [float(target_state)]
                            )
                            schema = "ai_dataset_v2_split"
                        telemetry_csv.writerow([
                            telemetry_sample_count, f"{now:.6f}", 15,
                            packet_a["image_index"], packet_a["boundary_index"],
                            schema, pair_valid, *values,
                            track_state, run_enable, differential_active,
                        ])
                        telemetry_sample_count += 1
    except KeyboardInterrupt:
        print("Capture stopped by user")
    finally:
        client.close()
        server.close()
        image_writer.finish()
        for file_obj in files.values():
            file_obj.close()

    stats = estimate_frame_stats(image_times)
    summary = {"packet_counts": counts,
               "telemetry_samples": telemetry_sample_count, **stats}
    summary_path = os.path.join(outdir, "capture_summary.txt")
    with open(summary_path, "w", encoding="utf-8") as summary_file:
        summary_file.write(json.dumps(summary, ensure_ascii=False, indent=2))
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print("Saved to", outdir)


def main():
    parser = argparse.ArgumentParser(description="Capture complete smart-car image/telemetry stream")
    parser.add_argument("--port", type=int, default=8186)
    parser.add_argument("--outdir", default=os.path.join(HERE, "runs", "capture"))
    parser.add_argument("--duration", type=float, default=0.0, help="seconds; 0 means unlimited")
    parser.add_argument("--max-frames", type=int, default=0, help="0 means unlimited")
    args = parser.parse_args()
    run_server(args.port, args.outdir, args.duration or None, args.max_frames or None)


if __name__ == "__main__":
    main()
