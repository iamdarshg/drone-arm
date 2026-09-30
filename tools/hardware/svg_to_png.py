import re
import sys
from PIL import Image, ImageDraw

svg = open(sys.argv[1], 'r', encoding='utf-8').read()
out = sys.argv[2]
vb = re.search(r'viewBox=\"([^\"]+)\"', svg)
if vb:
    x0, y0, w, h = [float(v) for v in vb.group(1).split()]
else:
    x0, y0, w, h = 0, 0, 300, 220
scale = 6
W = int(w * scale)
H = int(h * scale)
img = Image.new('RGB', (W, H), (10, 14, 20))
draw = ImageDraw.Draw(img)

def to_px(x, y):
    return ((x - x0) * scale, (y - y0) * scale)

paths = re.findall(r'<path[^>]*d=\"([^\"]+)\"', svg)

def parse(d):
    tokens = re.findall(r'[MmLlHhVvCcZz]|[-+]?[0-9]*\\.?[0-9]+(?:[eE][-+]?[0-9]+)?', d)
    i = 0
    cur = (0, 0)
    cmd = None
    polys = []
    poly = []
    start = (0, 0)
    while i < len(tokens):
        t = tokens[i]
        if re.match(r'[MmLlHhVvCcZz]', t):
            cmd = t
            i += 1
        if cmd is None:
            break
        if cmd in 'Mm':
            if i+1 >= len(tokens):
                break
            x = float(tokens[i]); y = float(tokens[i+1]); i += 2
            if cmd == 'm':
                x, y = cur[0]+x, cur[1]+y
            cur = (x, y); start = cur; poly = [cur]
        elif cmd in 'Ll':
            if i+1 >= len(tokens):
                break
            x = float(tokens[i]); y = float(tokens[i+1]); i += 2
            if cmd == 'l':
                x, y = cur[0]+x, cur[1]+y
            cur = (x, y); poly.append(cur)
        elif cmd in 'Hh':
            if i >= len(tokens):
                break
            x = float(tokens[i]); i += 1
            if cmd == 'h':
                x = cur[0]+x
            cur = (x, cur[1]); poly.append(cur)
        elif cmd in 'Vv':
            if i >= len(tokens):
                break
            y = float(tokens[i]); i += 1
            if cmd == 'v':
                y = cur[1]+y
            cur = (cur[0], y); poly.append(cur)
        elif cmd in 'Cc':
            if i+5 >= len(tokens):
                break
            x1 = float(tokens[i]); y1 = float(tokens[i+1])
            x2 = float(tokens[i+2]); y2 = float(tokens[i+3])
            x = float(tokens[i+4]); y = float(tokens[i+5]); i += 6
            if cmd == 'c':
                x, y = cur[0]+x, cur[1]+y
            cur = (x, y); poly.append(cur)
        elif cmd in 'Zz':
            polys.append(poly)
            cur = start; poly = [start]
    if poly and len(poly) > 1:
        polys.append(poly)
    return polys

for d in paths:
    for poly in parse(d):
        pts = [to_px(x, y) for x, y in poly]
        if len(pts) >= 3:
            draw.polygon(pts, fill=(0, 200, 120), outline=(0, 255, 170))
        elif len(pts) == 2:
            draw.line(pts, fill=(0, 255, 170), width=2)
img.save(out)
print('saved', out, img.size)
