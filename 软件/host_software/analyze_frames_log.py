#!/usr/bin/env python
import csv
import os
import statistics

path = os.path.join(os.path.dirname(__file__), 'frames', 'frames_log.csv')
if not os.path.exists(path):
    print('frames_log.csv not found at', path)
    raise SystemExit(1)

ts = []
with open(path, newline='', encoding='utf-8') as f:
    r = csv.DictReader(f)
    for row in r:
        try:
            ts.append(float(row['timestamp']))
        except:
            pass

if len(ts) < 2:
    print('Not enough timestamps')
    raise SystemExit(1)

intervals = [t2 - t1 for t1, t2 in zip(ts[:-1], ts[1:])]
mean_dt = statistics.mean(intervals)
median_dt = statistics.median(intervals)
fps = 1.0 / mean_dt if mean_dt>0 else 0
duration = ts[-1] - ts[0]
drops = 0
thresh = 2.0 * median_dt
for dt in intervals:
    if dt > thresh:
        drops += int(round(dt / median_dt)) - 1

print('frames:', len(ts))
print(f'duration: {duration:.3f}s')
print(f'mean dt: {mean_dt:.4f}s  median dt: {median_dt:.4f}s  avg fps: {fps:.2f}')
print('estimated dropped frames:', drops)
