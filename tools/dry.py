"""A film script without the film: a picture after every stretch, put together on one sheet."""
import subprocess, sys, os, glob
from PIL import Image
src, out = sys.argv[1], sys.argv[2]
name = os.path.basename(src)[:-4]
lines, n = [], 0
for l in open(src):
    l = l.strip()
    if l.startswith(('rec ', 'cut')): continue
    lines.append(l)
    if l.startswith(('run ', 'glide ')):
        lines.append(f'shot {out}/{name}-{n:02}.png'); n += 1
open(f'{out}/{name}.txt', 'w').write('\n'.join(lines))
exe = os.path.join(os.environ.get('CARGO_TARGET_DIR', 'target'), 'release', 'keeperwright.exe')
r = subprocess.run([exe, '--script', f'{out}/{name}.txt'], capture_output=True, text=True, timeout=110)
print(name, r.stdout[-300:], r.stderr[-800:])
p = sorted(glob.glob(f'{out}/{name}-*.png'))
if p:
    im = [Image.open(f).convert('RGB') for f in p]
    w = 620 if im[0].width > im[0].height else 400
    im = [i.resize((w, w * i.height // i.width), Image.LANCZOS) for i in im]
    c = 3 if w > 500 else 5
    h = im[0].height
    sheet = Image.new('RGB', (c * w, h * -(-len(im) // c)))
    for k, i in enumerate(im): sheet.paste(i, (k % c * w, k // c * h))
    sheet.save(f'{out}/{name}-sheet.png')
