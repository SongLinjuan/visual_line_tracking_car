#!/usr/bin/env python3
from pathlib import Path
from PIL import Image
import sys

base = Path(__file__).parent
src = base / 'reconstructed'
dst = base / 'reconstructed_png'
dst.mkdir(exist_ok=True)

pgms = sorted([p for p in src.iterdir() if p.suffix.lower()=='.pgm'])
if not pgms:
    print('no pgm files in', src)
    raise SystemExit(1)

count = int(sys.argv[1]) if len(sys.argv)>1 else 3
for i, p in enumerate(pgms[:count]):
    data = p.read_bytes()
    # skip header
    # find the third newline
    parts = data.split(b'\n',3)
    if len(parts) < 4:
        payload = parts[-1]
    else:
        payload = parts[3]
    img = Image.frombytes('L', (188,120), payload)
    out = dst / (p.stem + '.png')
    img.save(out)
    print('saved', out)
