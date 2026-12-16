#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""批量分析 workspace 根目录下的 smartcar_telemetry_*.csv 文件。
调用 `host_software/analyze_pid.py <csv>`，捕获其输出并汇总为 CSV 报表。
"""
import subprocess
import glob
import re
import os
import csv

ROOT = os.getcwd()
PATTERN = os.path.join(ROOT, "smartcar_telemetry*.csv")
OUT_SUMMARY = os.path.join("host_software", "telemetry_summary.csv")

def parse_output(out: str):
    # 提取主要统计行
    res = {}
    m = re.search(r"样本数:\s*(\d+)", out)
    res['samples'] = int(m.group(1)) if m else None
    m = re.search(r"目标速度:\s*([\d\.\-]+)", out)
    res['target'] = float(m.group(1)) if m else None
    m = re.search(r"左轮\s+count 均值=([\d\.\-]+)\s+std=([\d\.\-]+)\s+err=([\+\-\d\.]+)", out)
    if m:
        res['left_avg'] = float(m.group(1)); res['left_std'] = float(m.group(2)); res['left_err'] = float(m.group(3))
    m = re.search(r"右轮\s+count 均值=([\d\.\-]+)\s+std=([\d\.\-]+)\s+err=([\+\-\d\.]+)", out)
    if m:
        res['right_avg'] = float(m.group(1)); res['right_std'] = float(m.group(2)); res['right_err'] = float(m.group(3))
    m = re.search(r"左轮\s+duty\s+均值=([\d\.\-]+)\s+范围=\[([\d\.\-]+),([\d\.\-]+)\]", out)
    if m:
        res['lduty_avg'] = float(m.group(1)); res['lduty_min'] = float(m.group(2)); res['lduty_max'] = float(m.group(3))
    m = re.search(r"右轮\s+duty\s+均值=([\d\.\-]+)\s+范围=\[([\d\.\-]+),([\d\.\-]+)\]", out)
    if m:
        res['rduty_avg'] = float(m.group(1)); res['rduty_min'] = float(m.group(2)); res['rduty_max'] = float(m.group(3))
    return res

def main():
    files = sorted(glob.glob(PATTERN))
    if not files:
        print("No telemetry CSV files found matching:", PATTERN)
        return

    rows = []
    for f in files:
        print("Processing:", f)
        # 调用 analyze_pid.py
        proc = subprocess.run(["python", os.path.join("host_software","analyze_pid.py"), f], capture_output=True, text=True)
        out = proc.stdout + proc.stderr
        print(out)
        parsed = parse_output(out)
        parsed['file'] = os.path.basename(f)
        # derive png name
        base = os.path.splitext(os.path.basename(f))[0]
        m = base.split("_")[-1] if "_" in base else ""
        png = f"pid_response_{m}.png" if m else "pid_response.png"
        parsed['png'] = png
        rows.append(parsed)

    # 写汇总 CSV
    keys = ['file','samples','target','left_avg','left_std','left_err','right_avg','right_std','right_err','lduty_avg','lduty_min','lduty_max','rduty_avg','rduty_min','rduty_max','png']
    with open(OUT_SUMMARY, 'w', newline='', encoding='utf-8') as fo:
        writer = csv.DictWriter(fo, fieldnames=keys)
        writer.writeheader()
        for r in rows:
            writer.writerow({k: r.get(k, '') for k in keys})

    print('\nSummary written to', OUT_SUMMARY)

if __name__ == '__main__':
    main()
