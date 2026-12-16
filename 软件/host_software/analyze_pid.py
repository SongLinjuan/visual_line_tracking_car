# -*- coding: utf-8 -*-
"""分析 telemetry CSV 并绘制 PID 速度响应曲线。"""
import csv
import sys
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

def load_csv(path):
    rows = []
    with open(path, "r", encoding="utf-8") as f:
        reader = csv.reader(f)
        header = next(reader)
        for r in reader:
            if len(r) < 8:
                continue
            try:
                ts = r[0]
                left  = float(r[4])
                right = float(r[5])
                lduty = float(r[6])
                rduty = float(r[7])
            except ValueError:
                continue
            # 过滤明显异常值 (右轮曾出现 -129 这种接线松动点)
            if right < 0 or left < 0:
                continue
            rows.append((ts, left, right, lduty, rduty))
    return rows

def main():
    path = sys.argv[1]
    # 可选: 通过命令行传入标题中的 PID 参数
    # 用法: python analyze_pid.py <csv> "<左轮参数>" "<右轮参数>"
    # 例: python analyze_pid.py telemetry_9.csv "KP=0.6 KI=0.02" "KP=0.5 KI=0.02"
    l_param = sys.argv[2] if len(sys.argv) > 2 else "KP=0.6 KI=0.02"
    r_param = sys.argv[3] if len(sys.argv) > 3 else "KP=0.5 KI=0.01"
    rows = load_csv(path)
    if not rows:
        print("no data")
        return

    n = len(rows)
    idx = list(range(n))
    left  = [r[1] for r in rows]
    right = [r[2] for r in rows]
    lduty = [r[3] for r in rows]
    rduty = [r[4] for r in rows]

    # 目标速度 (CAR_BASE_DUTY_LOW / CAR_SPEED_TARGET_SCALE = 1600 / 3.06)
    target = 1600.0 / 3.06

    # 统计
    l_avg = sum(left)  / n
    r_avg = sum(right) / n
    l_var = sum((x - l_avg)**2 for x in left)  / n
    r_var = sum((x - r_avg)**2 for x in right) / n
    l_std = l_var ** 0.5
    r_std = r_var ** 0.5
    ld_avg = sum(lduty) / n
    rd_avg = sum(rduty) / n

    print(f"样本数: {n}")
    print(f"目标速度: {target:.1f}")
    print(f"左轮  count 均值={l_avg:.1f}  std={l_std:.1f}  err={target-l_avg:+.1f}")
    print(f"右轮  count 均值={r_avg:.1f}  std={r_std:.1f}  err={target-r_avg:+.1f}")
    print(f"左轮  duty  均值={ld_avg:.1f}  范围=[{min(lduty):.0f},{max(lduty):.0f}]")
    print(f"右轮  duty  均值={rd_avg:.1f}  范围=[{min(rduty):.0f},{max(rduty):.0f}]")

    # 画图: 上下两个子图
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 8), sharex=True)

    # 上图: 速度
    ax1.plot(idx, left,  color="#1f77b4", alpha=0.7, label="Left encoder", linewidth=1)
    ax1.plot(idx, right, color="#d62728", alpha=0.7, label="Right encoder", linewidth=1)
    ax1.axhline(target, color="green", linestyle="--", linewidth=1.5, label=f"Target = {target:.0f}")
    ax1.set_ylabel("Encoder count (per 20ms)")
    ax1.set_title(f"Speed PID response  (L: {l_param} | R: {r_param})  "
                  f"L avg={l_avg:.0f} R avg={r_avg:.0f}")
    ax1.legend(loc="upper right")
    ax1.grid(True, alpha=0.3)

    # 下图: duty
    ax2.plot(idx, lduty, color="#1f77b4", alpha=0.7, label="Left duty", linewidth=1)
    ax2.plot(idx, rduty, color="#d62728", alpha=0.7, label="Right duty", linewidth=1)
    ax2.axhline(1600, color="gray", linestyle=":", linewidth=1, label="Base duty=1600")
    ax2.set_xlabel("Sample index")
    ax2.set_ylabel("Motor duty")
    ax2.legend(loc="upper right")
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()
    # 输出文件名根据输入 CSV 自动派生 (telemetry_9.csv -> pid_response_9.png)
    base = os.path.splitext(os.path.basename(path))[0]
    m = base.split("_")[-1] if "_" in base else ""
    out_name = f"pid_response_{m}.png" if m else "pid_response.png"
    out = os.path.join(os.path.dirname(path), out_name)
    plt.savefig(out, dpi=120)
    print(f"\n图表已保存: {out}")

if __name__ == "__main__":
    main()
