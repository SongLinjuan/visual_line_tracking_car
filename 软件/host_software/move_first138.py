import os
import shutil

base = os.path.join(os.path.dirname(__file__))
# find backup directory starting with frames_backup
bk = None
for name in os.listdir(base):
    if name.startswith('frames_backup') and os.path.isdir(os.path.join(base, name)):
        bk = name
        break
if not bk:
    print('No frames_backup_* directory found in host_software')
    raise SystemExit(1)

src = os.path.join(base, bk)
dst = os.path.join(base, 'newrame')
if not os.path.isdir(dst):
    os.makedirs(dst)

files = sorted([f for f in os.listdir(src) if f.lower().endswith('.png')])
move_count = min(138, len(files))
for f in files[:move_count]:
    shutil.move(os.path.join(src, f), os.path.join(dst, f))
print(f'moved {move_count} files from {src} to {dst}')
