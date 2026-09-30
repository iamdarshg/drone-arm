import re
import sys

svg = open(sys.argv[1], "r", encoding="utf-8").read()
vb = re.search(r"viewBox=" + chr(34) + r"([^" + chr(34) + r"]+)" + chr(34), svg)
print("viewBox", vb.group(1) if vb else "none")
paths = re.findall(r"<path[^>]*>", svg)
print("path count", len(paths))
for p in paths[:8]:
    d = re.search(r"d=" + chr(34) + r"([^" + chr(34) + r"]+)" + chr(34), p)
    fill = re.search(r"fill=" + chr(34) + r"([^" + chr(34) + r"]+)" + chr(34), p)
    if d:
        print("  fill", fill.group(1) if fill else "?", "d_len", len(d.group(1)))
    else:
        print("  <path no d>")

# Show transforms and the first ~60 chars of the biggest path's d
transforms = re.findall(r"transform=" + chr(34) + r"([^" + chr(34) + r"]+)" + chr(34), svg)
print("transforms:", transforms[:5])
big = max(paths, key=lambda p: len(re.search(r"d=" + chr(34) + r"([^" + chr(34) + r"]+)" + chr(34), p).group(1)) if re.search(r"d=" + chr(34) + r"([^" + chr(34) + r"]+)" + chr(34), p) else 0)
d = re.search(r"d=" + chr(34) + r"([^" + chr(34) + r"]+)" + chr(34), big).group(1)
print("big path d start:", d[:80])
