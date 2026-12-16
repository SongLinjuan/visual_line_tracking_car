#!/usr/bin/env python3
import re
import sys
from datetime import datetime

path = sys.argv[1]

ts_image = []
ts_other = []

pat = re.compile(r"^\[(.*?)\] log: 收到 .*: (.*)$")

with open(path, encoding='utf-8', errors='ignore') as f:
    for line in f:
        m = pat.match(line.strip())
        if not m:
            continue
        tstr, hexpart = m.group(1), m.group(2)
        # normalize: remove spaces and ensure uppercase
        hexs = hexpart.replace(' ', '').upper()
        try:
            ts = datetime.strptime(tstr, '%Y-%m-%d %H:%M:%S.%f')
        except:
            continue
        if 'AA02' in hexs:
            ts_image.append(ts.timestamp())
        elif 'AA18' in hexs:
            ts_other.append(ts.timestamp())

def summarize(name, arr):
    if not arr:
        print(f'{name}: 0')
        return
    arr.sort()
    import statistics
    intervals = [b-a for a,b in zip(arr[:-1], arr[1:])]
    mean_dt = statistics.mean(intervals) if intervals else 0
    median_dt = statistics.median(intervals) if intervals else 0
    fps = 1.0/mean_dt if mean_dt>0 else 0
    duration = arr[-1]-arr[0]
    print(f'{name}: count={len(arr)}  duration={duration:.3f}s  mean_dt={mean_dt:.4f}s  median_dt={median_dt:.4f}s  fps~{fps:.2f}')

summarize('AA 02 frames', ts_image)
summarize('AA 18 frames', ts_other)
