#!/usr/bin/env python3
import re
import os
from pathlib import Path
import sys
import statistics

infile = sys.argv[1]
outdir = Path(__file__).parent / 'reconstructed'
outdir.mkdir(exist_ok=True)

# extract hex bytes from lines
hex_pair = re.compile(r"\b[0-9A-Fa-f]{2}\b")
stream = bytearray()
with open(infile, encoding='utf-8', errors='ignore') as f:
    for line in f:
        # find the part after colon if present
        if ':' in line:
            part = line.split(':',1)[1]
        else:
            part = line
        for m in hex_pair.finditer(part):
            stream.append(int(m.group(0),16))

print('total bytes parsed:', len(stream))

payload_len = 188*120
max_search = 60000
aa02 = bytes([0xAA,0x02])
indices = [i for i in range(len(stream)-1) if stream[i]==0xAA and stream[i+1]==0x02]
print('AA02 occurrences:', len(indices))

found = 0
limit = 50
for occ_idx, idx in enumerate(indices):
    if found>=limit:
        break
    # take window
    start = idx
    end = min(len(stream), start + max_search)
    window = stream[start:end]
    # try offsets within window to find candidate payload of payload_len
    for offset in range(0, max(1, len(window)-payload_len+1)):
        cand = window[offset:offset+payload_len]
        if len(cand) < payload_len:
            break
        # quick filters: not all 0x00/0xFF, variance
        cnt_non = sum(1 for b in cand if b!=0x00 and b!=0xFF)
        frac_non = cnt_non / payload_len
        if frac_non < 0.02:
            continue
        # std dev
        try:
            std = statistics.pstdev(cand)
        except Exception:
            std = 0
        if std < 5:
            continue
        # looks like image data; save as PGM
        fname = outdir / f'recon_{occ_idx:04d}_{offset:06d}.pgm'
        with open(fname, 'wb') as fo:
            fo.write(b'P5\n188 120\n255\n')
            fo.write(bytes(cand))
        found += 1
        print('saved', fname, 'frac_non', f'{frac_non:.3f}', 'std', f'{std:.2f}')
        break

print('reconstructed images saved:', found)
