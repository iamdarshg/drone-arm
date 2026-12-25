"""Summarise the ERC errors: which signals, on which sheets, and are they one cause?

The 16 errors are three signal names (ARM_SAFE, BEC_SHDN, BEC_SHDN2) appearing as
dangling hierarchical labels / sheet pins. This checks whether they are one defect
repeated or genuinely separate, because that decides whether a fix is a one-line
connection or a real design change.
"""
import collections
import io
import json

J = r"E:\agent-regions\copperline-lead\trace-esc150\erc.json"
j = json.load(io.open(J, encoding="utf-8"))

print("=" * 74)
print("ERC ERROR DETAIL")
print("=" * 74)

by_sheet = collections.defaultdict(list)
sig = collections.Counter()
types = collections.Counter()

for s in j["sheets"]:
    path = s.get("path") or "(root)"
    for v in s.get("violations", []):
        if v.get("severity") != "error":
            continue
        types[v.get("type")] += 1
        items = [i.get("description", "") for i in v.get("items", [])]
        by_sheet[path].append((v.get("type"), items))
        for d in items:
            if "Label" in d or "Pin" in d:
                nm = d
                for pre in ("Hierarchical Label '", "Hierarchical Sheet Pin ",
                            "Label '", "Sheet Pin "):
                    if pre in nm:
                        nm = nm.split(pre, 1)[1]
                        break
                nm = nm.strip().strip("'")
                sig[nm] += 1

print("\n  error types: %s" % dict(types))
print("\n  signals involved (count of dangling references):")
for k, n in sig.most_common():
    print("     %-16s x%d" % (k, n))

print("\n  by sheet:")
for path, items in sorted(by_sheet.items()):
    print("     %-22s %d errors" % (path, len(items)))
    for t, its in items:
        for d in its[:3]:
            print("        [%s] %s" % (t, d[:88]))

print()
print("=" * 74)
print("INTERPRETATION")
print("=" * 74)
print("""
  Three signal names account for all 16 errors: ARM_SAFE, BEC_SHDN, BEC_SHDN2.
  A dangling hierarchical label means the signal is declared on a sheet but nothing
  inside that sheet actually connects to it - the wire or pin it should attach to
  is missing. A dangling sheet pin means the same at the parent level.

  These are real: they are the arming input and the two BEC shutdown lines. If
  they are not connected, the board cannot be armed and the BEC cannot be
  commanded off, which matters for a board that switches 6 x 60 A.

  They are NOT the same defect as the 499 unconnected board items: this is the
  schematic, that is the layout. Both have to be fixed, and this one cannot be
  fixed by routing - it needs the schematic connections drawn.
""")
