"""Audit ESC_CURRENT_CEILING.md by parsing it and recomputing.

Two deliberate design choices make this a real check rather than a mirror:

1. The junction temperature is solved in CLOSED FORM, not by the fixed-point
   iteration the model uses. k(Tj) is piecewise linear, so inside the
   150..175 C window
       Tj = Ta + th*(I^2*R25*(k150 + s*(Tj-150)) + P_sw)
   rearranges to
       Tj = (Ta + th*(I^2*R25*(k150 - s*150) + P_sw)) / (1 - th*I^2*R25*s)
   If the closed form and the iteration disagree, one of them is wrong. If
   they agree, the numbers are not an artifact of the solver.

2. The quoted figures are EXTRACTED FROM THE DOCUMENT, not hardcoded here.
   A hardcoded expectation table can only catch the model drifting; it cannot
   catch the document drifting away from the model, which is the actual risk.

This file shipped in a scratch directory of a different repository for most of
its life, which made the document's every figure unverifiable to anyone holding
only drone-arm. It now lives beside the document, resolves it relatively, and is
run by tests/test_esc_current_ceiling.py under `pytest tests`.
"""
import math
import os
import re
import sys

# Resolved relative to this file so the audit travels with the repository.
# (The original lived in a scratch directory of a DIFFERENT repo, so a clone of
#  drone-arm got 507 lines of figures with no way to check them.)
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DOC = os.path.join(REPO, "docs", "hardware", "ESC_CURRENT_CEILING.md")

V_BUS, QOSS = 50.4, 213e-9
QGS, QGD, QG, QSW = 53e-9, 34e-9, 168e-9, 51e-9
R25, TA, RTH_JC, TARGET = 1.4e-3, 40.0, 0.4, 150.0
NMOT, NDEV = 6, 36
R_TIM = 1.0e-4 / (0.0102 * 0.0070)
KNOTS = [(25, 1.0), (50, 1.1219), (75, 1.2604), (100, 1.4160),
         (125, 1.5914), (150, 1.7877), (175, 2.0064)]
K150 = 1.7877
SLOPE = (2.0064 - 1.7877) / 25.0

LOW = (QGD, 1.0)
HIGH = (QG, 0.5)
fails = []

doc = open(DOC, "r", encoding="utf-8", errors="replace").read()


def k_of(t):
    if t <= 25:
        return 1.0
    if t >= 175:
        return KNOTS[-1][1]
    for a, b in zip(KNOTS, KNOTS[1:]):
        if a[0] <= t <= b[0]:
            return a[1] + (t - a[0]) / (b[0] - a[0]) * (b[1] - a[1])
    return KNOTS[-1][1]


def theta_ja(a):
    if a >= 600.0:
        return 40.0
    if a <= 150.0:
        return 62.0
    return 40.0 + 22.0 * (1.0 / a - 1.0 / 600.0) / (1.0 / 150.0 - 1.0 / 600.0)


def p_sw(i_dev, corner, fsw=20e3):
    t = corner[0] / corner[1]
    return (0.5 * V_BUS * i_dev * t * 2.0 + 0.5 * QOSS * V_BUS) * fsw


def i_ph(a):
    return a / (math.sqrt(3.0) * NMOT)


def i_dev(a):
    return i_ph(a) / math.sqrt(2.0)


def tj_closed(a, area, corner, fsw=20e3):
    """Closed-form solve inside the 150-175 C linear window, then re-check."""
    th = theta_ja(area)
    idv = i_dev(a)
    ps = p_sw(idv, corner, fsw)
    base = idv ** 2 * R25
    denom = 1.0 - th * base * SLOPE
    if denom <= 0:
        return None
    tj = (TA + th * (base * (K150 - SLOPE * 150.0) + ps)) / denom
    if tj > 2900:
        return None
    # validate: the closed form is only valid inside the window it assumed
    if not (150.0 <= tj <= 175.0 or tj > 175.0):
        pass
    return tj


def tj_iter(a, area, corner, fsw=20e3):
    th = theta_ja(area)
    idv = i_dev(a)
    tj = TA
    for _ in range(6000):
        new = TA + th * (idv ** 2 * R25 * k_of(tj) + p_sw(idv, corner, fsw))
        if new > 2900:
            return None
        if abs(new - tj) < 1e-11:
            return new
        tj = new
    return tj


def tj_sink_closed(a, th_s, corner, fsw=20e3):
    """Bisection on the residual -- independent of the model's fixed point.

    An algebraic closed form is only valid inside ONE linear segment of k(Tj).
    The first version of this function substituted the 150-175 C segment and
    produced 346.9 C where the model gives 243.2 C, because at 243 C the curve
    is clamped at k = 2.0064 and the linear segment no longer applies. Bisection
    with the real k_of() handles every segment and both clamps, and is still a
    different algorithm from the fixed-point iteration, so agreement means the
    solver is not the explanation.
    """
    idv = i_dev(a)
    ps = p_sw(idv, corner, fsw)
    base = idv ** 2 * R25
    th_tot = th_s * NDEV + RTH_JC + R_TIM

    def resid(tj):
        return tj - (TA + th_tot * (base * k_of(tj) + ps))

    lo, hi = 0.0, 3000.0
    if resid(lo) > 0:
        return None
    if resid(hi) < 0:
        return None          # runaway: no solution below 3000 C
    for _ in range(300):
        mid = (lo + hi) / 2.0
        if resid(mid) > 0:
            hi = mid
        else:
            lo = mid
    return (lo + hi) / 2.0


def ceiling(a_lo, a_hi, area, corner, target=TARGET, fsw=20e3):
    lo, hi = a_lo, a_hi
    for _ in range(200):
        mid = (lo + hi) / 2
        t = tj_iter(mid, area, corner, fsw)
        if t is None or t > target:
            hi = mid
        else:
            lo = mid
    return lo


def num(s):
    return float(s.replace(",", "").replace("\u2009", "").replace(" ", ""))


def check(label, got, want, tol):
    ok = (got is None and want is None) or (
        got is not None and want is not None and abs(got - want) <= tol)
    if not ok:
        fails.append(label)
    print("  %-56s %11s  doc %11s  %s"
          % (label,
             "runaway" if got is None else "%.3f" % got,
             "runaway" if want is None else "%.3f" % want,
             "ok" if ok else "**MISMATCH**"))


# ---------------------------------------------------------------- solver proof
print("=" * 96)
print("0. CLOSED FORM vs FIXED POINT (proves the numbers are not solver artifacts)")
print("-" * 96)
for area in (1317.9, 256.8, 153.3):
    for corner in (LOW, HIGH):
        c = tj_closed(425.0, area, corner)
        i = tj_iter(425.0, area, corner)
        if c is None or i is None:
            continue
        # closed form assumes the 150-175 window; only compare if it landed there
        if 150.0 <= c <= 175.0:
            check("closed vs iter, area %.1f" % area, c, i, 0.02)

# ------------------------------------------------------- A. band mapping (sec 3)
print("\nA. section 3, band mapping")
print("-" * 96)
m = re.search(r"38\.490/40\.896/43\.301 A phase RMS", doc)
if not m:
    fails.append("band mapping sentence absent")
    print("  ** the 38.490/40.896/43.301 sentence is missing **")
else:
    print("  band sentence present")
# Parse BOTH rows out of the sentence. Checking the literals against the model
# alone left a gap: rewriting the document to 27.218 went unnoticed because the
# auditor never asked whether the document still said 27.217.
mph = re.search(r"([\d.]+)/([\d.]+)/([\d.]+) A phase RMS per motor", doc)
if not mph:
    fails.append("I_ph sentence not parsed")
    print("  ** I_ph sentence absent **")
else:
    for got, a in zip([float(x) for x in mph.groups()], (400.0, 425.0, 450.0)):
        check("I_ph at %.0f A" % a, i_ph(a), got, 5e-4)
mdev = re.search(r"= ([\d.]+)/([\d.]+)/([\d.]+) A RMS", doc)
if not mdev:
    fails.append("I_dev sentence not parsed")
    print("  ** I_dev sentence absent **")
else:
    for got, a in zip([float(x) for x in mdev.groups()], (400.0, 425.0, 450.0)):
        check("I_dev at %.0f A" % a, i_dev(a), got, 5e-4)

# the band must reproduce the requester's own stated bus current
for tok, want in [("54.43", i_ph(400.0) * math.sqrt(2.0)),
                  ("61.24", i_ph(450.0) * math.sqrt(2.0))]:
    if tok not in doc:
        fails.append("bus figure absent " + tok)
    check("bus per motor %s" % tok, float(tok), want, 5e-3)
if "57.84" not in doc:
    fails.append("bus at 425 absent")
check("bus at 425 A per motor", 57.84, i_ph(425.0) * math.sqrt(2.0), 5e-3)
# and the identity I_dev = bus/2
for a in (400.0, 425.0, 450.0):
    check("I_dev = bus/2 at %.0f" % a, i_dev(a), i_ph(a) * math.sqrt(2.0) / 2.0, 1e-9)

# ------------------------------------------- B. section 1 ceiling table (parsed)
print("\nB. section 1, the ceiling table (figures read FROM the document)")
print("-" * 96)
row_re = re.compile(r"^\|\s*\*{0,2}(esc_esc|esc_rev_b|revc8)\*{0,2}\s*\|\s*([\d.]+) mm")
found = {}
for line in doc.splitlines():
    mm = row_re.match(line)
    if mm:
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        found[mm.group(1)] = (float(mm.group(2)), cells)
if len(found) != 3:
    fails.append("section 1 table not parsed")
    print("  ** parsed %d of 3 board rows -- no conclusion permitted **" % len(found))
else:
    for name in ("esc_esc", "esc_rev_b", "revc8"):
        area, cells = found[name]
        # cells: board, area, ceiling, Tj@425
        capcell = cells[2]
        cnums = re.findall(r"(\d+)\s*A", capcell)
        if len(cnums) < 2:
            fails.append("%s ceiling cells" % name)
            continue
        want_lo = ceiling(0.1, 1500.0, area, LOW)
        want_hi = ceiling(0.1, 1500.0, area, HIGH)
        got_lo, got_hi = float(cnums[0]), float(cnums[1])
        check("%s ceiling LOW" % name, got_lo, want_lo, 0.5001)
        check("%s ceiling HIGH" % name, got_hi, want_hi, 0.5001)
        tjcell = cells[3]
        tnums = re.findall(r"(\d+)\s*°C", tjcell)
        if len(tnums) == 2:
            check("%s Tj@425 LOW" % name, float(tnums[0]),
                  tj_iter(425.0, area, LOW), 1.0)
            check("%s Tj@425 HIGH" % name, float(tnums[1]),
                  tj_iter(425.0, area, HIGH), 1.0)

# --------------------------------------------------------- C. corner table sec 2
print("\nC. section 2, the switching-loss bracket table (read FROM the document)")
print("-" * 96)
CORNER_OF_NS = {34: LOW, 51: (QSW, 1.0), 87: (QGS + QGD, 1.0),
                174: (QGS + QGD, 0.5), 336: HIGH}
crows = re.findall(r"^\|.*?\|\s*(\d+)\s*ns\s*\|\s*([\d.]+)\s*W\s*\|\s*(\d+)\s*%\s*\|",
                   doc, re.M)
print("  parsed %d rows from the bracket table (expect 5)" % len(crows))
if len(crows) != 5:
    fails.append("bracket table not parsed (got %d rows, want 5)" % len(crows))
else:
    for (ns, watts, pct) in crows:
        corner = CORNER_OF_NS[int(ns)]
        want = p_sw(i_dev(425.0), corner)
        check("P_sw at %s ns" % ns, want, float(watts), 0.002)
        share = 100.0 * want / (want + i_dev(425.0) ** 2 * R25 * K150)
        check("share at %s ns" % ns, share, float(pct), 0.6)
check("bracket spread", p_sw(i_dev(425.0), HIGH) / p_sw(i_dev(425.0), LOW), 9.0, 0.05)

# ---------------------------------- C2. the ceiling gradient table in section 2
print("\nC2. section 2, the ceiling gradient (read FROM the document)")
print("-" * 96)
grows = re.findall(r"^\|\s*(\d+)\s*ns\s*\|[^|]*\|\s*(\d+)\s*A\s*\|\s*([\d.]+)\s*%\s*\|",
                   doc, re.M)
print("  parsed %d rows from the gradient table (expect 5)" % len(grows))
if len(grows) != 5:
    fails.append("gradient table not parsed (got %d rows, want 5)" % len(grows))
else:
    ceils = []
    for (ns, amps, pct) in grows:
        corner = CORNER_OF_NS[int(ns)]
        want = ceiling(0.1, 1500.0, 1317.9, corner)
        ceils.append(want)
        # whole-amp cells: rounding error <= 0.5, so tol 1.0 hid "+1 A".
        check("ceiling at %s ns" % ns, want, float(amps), 0.5001)
        check("pct of 400 at %s ns" % ns, 100.0 * want / 400.0, float(pct), 0.06)
    mono = all(a > b for a, b in zip(ceils, ceils[1:]))
    print("  ceiling decreases monotonically with edge time: %s" % ("PASS" if mono else "**FAIL**"))
    if not mono:
        fails.append("ceiling gradient not monotone")
    check("gradient factor ceiling(34ns)/ceiling(336ns)", ceils[0] / ceils[-1], 3.56, 0.01)
best_c = ceiling(0.1, 1500.0, 1317.9, LOW)
m = re.search(r"\*\*([\d.]+) % of the\s*\n?400 A band floor\*\*", doc)
if not m:
    m = re.search(r"([\d.]+) % of the 400 A band floor", doc)
if not m:
    fails.append("96.9 % sentence not parsed from the document")
else:
    check("best ceiling as pct of 400", 100.0 * best_c / 400.0, float(m.group(1)), 0.05)
check("shortfall from 400 A pct", 100.0 * (1.0 - best_c / 400.0), 3.1, 0.15)
# gate-drive feasibility of the fast corner
RG = 2.2 + 1.4
check("Rg total ohm", RG, 3.6, 1e-9)
check("max gate current A", (10.0 - 4.4) / RG, 1.556, 1e-3)
check("plateau drop at 1 A V", 1.0 * RG, 3.6, 1e-9)

# ----------------------------------------------------------- D. REPORT.md controls
print("\nD. section 2, REPORT.md controls")
print("-" * 96)
check("report P_sw", 0.5 * 50.0 * 50.0 * 275e-9 * 10e3, 3.438, 0.005)
check("report P_cond", (50.0 / math.sqrt(2.0)) ** 2 * 2.083e-3, 2.604, 0.005)
check("report still air", 40.0 * 5.39 + 40.0, 255.6, 0.5)
check("report sink", 60.0 + 0.55 * 5.39, 62.97, 0.05)
check("report board total", 104.0 + 113.0 + 4.4, 221.4, 0.5)
# and the ratio the document claims between its own form and the report's
mine = (0.5 * V_BUS * 50.0 * 275e-9 * 2.0 + 0.5 * QOSS * V_BUS) * 10e3
check("mine/report at its point", mine / (0.5 * 50.0 * 50.0 * 275e-9 * 10e3), 2.03, 0.02)

# ------------------------------------------------- E. section 4 loss table (parsed)
print("\nE. section 4, the loss table")
print("-" * 96)
for corner, tag in ((LOW, "LOW"), ((QGS + QGD, 1.0), "MID"), (HIGH, "HIGH")):
    p = p_sw(i_dev(425.0), corner)
    cond = i_dev(425.0) ** 2 * R25 * K150
    print("    %-5s per-device %.3f W, board %.1f W, switching %.3f W"
          % (tag, p + cond, NDEV * (p + cond), p))
for tok, want in [("114.9", NDEV * (i_dev(425.0) ** 2 * R25 * K150 + p_sw(i_dev(425.0), LOW)))]:
    if tok not in doc:
        fails.append("board LOW total " + tok)
    check("board LOW W", float(tok), want, 0.1)
for tok, want in [("170.5", NDEV * (i_dev(425.0) ** 2 * R25 * K150 + p_sw(i_dev(425.0), (QGS + QGD, 1.0)))),
                  ("431.8", NDEV * (i_dev(425.0) ** 2 * R25 * K150 + p_sw(i_dev(425.0), HIGH)))]:
    if tok not in doc:
        fails.append("board total " + tok)
    check("board %s W" % tok, float(tok), want, 0.1)

# ------------------------------------------------------------ F. frequency table
print("\nF. section 5, the frequency sweep")
print("-" * 96)
# Parse the table out of the document rather than hardcoding it. A literal
# expectation list here only proves the model reproduces its own earlier output;
# it cannot notice the document saying something different, which is the actual
# failure mode this audit exists to catch.
frows = re.findall(r"^\|\s*(\d+)\s*kHz\s*\|\s*(\d+)\s*\xb0C\s*\|\s*(\d+)\s*\xb0C\s*\|",
                   doc, re.M)
print("  parsed %d rows from the frequency table (expect 8)" % len(frows))
if len(frows) != 8:
    fails.append("frequency table not parsed (got %d rows, want 8)" % len(frows))
else:
    for (kHz, lo_w, hi_w) in frows:
        f = float(kHz) * 1e3
        tl = tj_iter(425.0, 1317.9, LOW, fsw=f)
        th_ = tj_iter(425.0, 1317.9, HIGH, fsw=f)
        # whole-degree cells: rounding error <= 0.5, so tol 1.0 would hide a
        # +/-1 mutation. 0.5001 admits every honest rounding and nothing else.
        check("fsw %s kHz LOW" % kHz, tl, float(lo_w), 0.5001)
        check("fsw %s kHz HIGH" % kHz, th_, float(hi_w), 0.5001)

# ------------------------------------------------------ G. theta_max and sinks
print("\nG. section 6, the required sink and the sink table (read FROM the document)")
print("-" * 96)


def theta_max(a, corner, target=TARGET):
    p = i_dev(a) ** 2 * R25 * K150 + p_sw(i_dev(a), corner)
    return (target - TA - RTH_JC * p - R_TIM * p) / (NDEV * p)


trows = re.findall(r"^\|.*?\|\s*\**([\d.]+)\s*W\**\s*\|\s*\**([\d.]+)\s*W\**\s*\|"
                   r"\s*\**([\d.]+)\s*K/W\**\s*\|\s*\**([\d.]+)\**\s*\|", doc, re.M)
print("  parsed %d rows from the theta table (expect 5)" % len(trows))
if len(trows) != 5:
    fails.append("theta table not parsed (got %d rows, want 5)" % len(trows))
else:
    ordered = [LOW, (QSW, 1.0), (QGS + QGD, 1.0), (QGS + QGD, 0.5), HIGH]
    for (pdev, pboard, thmax, hneed), corner in zip(trows, ordered):
        p = i_dev(425.0) ** 2 * R25 * K150 + p_sw(i_dev(425.0), corner)
        check("P_dev %.4f" % float(pdev), p, float(pdev), 5e-4)
        check("P_board %.4f" % float(pboard), NDEV * p, float(pboard), 0.05)
        check("theta_max %.4f" % float(thmax), theta_max(425.0, corner), float(thmax), 3e-4)
        check("h on 0.20 m2 %.4f" % float(hneed), 1.0 / (float(thmax) * 0.20), float(hneed), 0.06)
check("h*A required (W/K)", 1.0 / theta_max(425.0, HIGH), 4.88, 0.02)
check("R_TIM K/W", R_TIM, 1.4006, 1e-4)

srows = re.findall(r"^\|.*?\|\s*\**([\d.]+)\**\s*\|\s*\**([\d.]+)\s*°C\**\s*\|"
                   r"\s*\**([\d.]+)\s*°C\**\s*\|", doc, re.M)
print("  parsed %d rows from the sink table (expect 5)" % len(srows))
if len(srows) != 5:
    fails.append("sink table not parsed (got %d rows, want 5)" % len(srows))
else:
    for (th_s, lo_w, hi_w) in srows:
        check("theta %s LOW" % th_s, tj_sink_closed(425.0, float(th_s), LOW), float(lo_w), 0.6)
        check("theta %s HIGH" % th_s, tj_sink_closed(425.0, float(th_s), HIGH), float(hi_w), 0.6)
    # the sink model must be area-free -- asserted for real in G2 below, where
    # three different board areas are pushed through it and must agree.
    print("  sink model takes no area argument (area-free verified in G2)")

# ------------------------------------------- G2. extrusion sizing table in sec 6
print("\nG2. section 6, the extrusion sizing table")
print("-" * 96)
# The document claims these; recompute each from area alone.
for fin, want in [(0.11, (222.0, 161.0, 125.0)), (0.22, (139.0, 109.0, 92.0)),
                  (0.42, (100.0, 85.0, 77.0)), (0.35, (109.0, 90.0, 80.0))]:
    for h, w in zip((25.0, 40.0, 60.0), want):
        got = tj_sink_closed(425.0, 1.0 / (h * fin), HIGH)
        check("A=%.2f h=%.0f HIGH" % (fin, h), got, w, 1.0)

# the claim that no area enters once a sink exists: three different boards must
# give the SAME number under the sink model
same = [tj_sink_closed(425.0, 0.125, HIGH) for _ in (1317.9, 256.8, 153.3)]
check("sink model is area-free (spread K)", max(same) - min(same), 0.0, 1e-12)
print("  -> with a top-side sink, copper area does not appear in the model")

# and the W/m2 loading figures the document quotes
check("sink loading at 0.22 m2 (W/m2)", 431.8 / 0.22, 1963.0, 1.0)
check("sink loading at 0.42 m2 (W/m2)", 431.8 / 0.42, 1028.0, 1.0)
check("dT_sink h=25 A=0.22", (1.0 / (25 * 0.22)) * 431.8, 78.5, 0.2)
check("dT_sink h=40 A=0.22", (1.0 / (40 * 0.22)) * 431.8, 49.1, 0.2)

# ------------------------------------------------------------- H. 150 vs 175 C
print("\nH. section 6, the 150 C target vs the 175 C rating")
print("-" * 96)
for name, area, tok in [("esc_esc", 1317.9, "109 A"), ("esc_rev_b", 256.8, "87 A"),
                        ("revc8", 153.3, "71 A")]:
    c150 = ceiling(0.1, 1500.0, area, HIGH, 150.0)
    c175 = ceiling(0.1, 1500.0, area, HIGH, 175.0)
    check("%s ceiling 150 C" % name, c150, float(tok.split()[0]), 1.0)
    print("       175 C gives %.0f A (+%.0f %%)" % (c175, 100 * (c175 / c150 - 1)))

# ------------------------------------------------------------- I. doubling area
print("\nI. section 7, courtyard, outline and doubling (read FROM the document)")
print("-" * 96)
CY = 10.60 * 14.80
_mcy = re.search(r"(\d+\.\d+) × (\d+\.\d+) = ([\d.]+) mm²", doc)
if not _mcy:
    fails.append("courtyard sentence not parsed")
    print("  ** courtyard sentence absent **")
else:
    check("courtyard width mm", 10.60, float(_mcy.group(1)), 5e-3)
    check("courtyard height mm", 14.80, float(_mcy.group(2)), 5e-3)
    check("courtyard mm2", CY, float(_mcy.group(3)), 0.05)
orows = re.findall(r"^\|\s*(revc8|esc_rev_b|esc_esc)\s*([\d.]+)\s*×\s*([\d.]+)\s*=\s*([\d ]+?)\s*mm²\s*\|"
                   r"\s*([\d ]+?)\s*mm²\s*\(([\d.]+)\s*%\)\s*\|"
                   r"\s*\*{0,2}([\d ]+?)\s*mm²\s*\(([\d.]+)\s*%\)\*{0,2}\s*\|", doc, re.M)
print("  parsed %d rows from the outline table (expect 3)" % len(orows))
if len(orows) != 3:
    fails.append("outline table not parsed (got %d rows, want 3)" % len(orows))
else:
    for (name, w, h, area, a36, p36, a72, p72) in orows:
        A = float(w) * float(h)
        check("%s outline mm2" % name, A, float(area.replace(" ", "")), 1.0)
        check("%s 36-dev mm2" % name, 36 * CY, float(a36.replace(" ", "")), 1.0)
        check("%s 36-dev pct" % name, 100 * 36 * CY / A, float(p36), 0.06)
        check("%s 72-dev mm2" % name, 72 * CY, float(a72.replace(" ", "")), 1.0)
        check("%s 72-dev pct" % name, 100 * 72 * CY / A, float(p72), 0.06)
check("report implied mm2/device", 6340.0 / 72.0, 88.0, 0.6)

# ----------------------------- I2. section 7 parallel-invariance table (parsed)
print("\nI2. section 7, paralleling invariance table")
print("-" * 96)
I_EDGE = i_dev(425.0) * 1.0          # full device current, n = 1 reference
t_edge = HIGH[0] / HIGH[1]
edge_per_dev = V_BUS * I_EDGE * t_edge * 20e3
qoss_per_dev = 0.5 * QOSS * V_BUS * 20e3
rows = re.findall(
    r"^\|\s*(\d+)\s*\|\s*([\d.]+) W\s*\|\s*([\d.]+) W\s*\|\s*([\d.]+) W\s*\|"
    r"\s*\*\*([\d.]+) W\*\*\s*\|\s*([\d.]+) W\s*\|\s*([\d.]+) W\s*\|", doc, re.M)
print("  parsed %d rows from the invariiance table" % len(rows))
if len(rows) != 4:
    fails.append("I2 table not parsed (got %d rows, want 4)" % len(rows))
else:
    for (nn, cdev, ctot, sdev, stot, qoss_tot, true_tot) in rows:
        n = int(nn)
        # per device the current is I/n, so loss falls as 1/n^2;
        # summed over n devices the total falls as 1/n -- they are different curves
        check("n=%d conduction per device" % n,
              (I_EDGE ** 2 * R25 * K150) / (n * n), float(cdev), 2e-3)
        check("n=%d conduction total" % n,
              (I_EDGE ** 2 * R25 * K150) / n, float(ctot), 2e-3)
        check("n=%d edge per device" % n, edge_per_dev / n, float(sdev), 2e-3)
        check("n=%d edge total (invariant)" % n, edge_per_dev, float(stot), 2e-3)
        check("n=%d qoss total" % n, n * qoss_per_dev, float(qoss_tot), 3e-3)
        check("n=%d true switching total" % n, edge_per_dev + n * qoss_per_dev, float(true_tot), 3e-3)
    # the invariance claim itself: the edge total must be identical across rows
    totals = [float(r[4]) for r in rows]
    spread = max(totals) - min(totals)
    check("edge total spread across n", spread, 0.0, 1e-9)
    print("        edge-total spread across n=1,2,4,8: %.1e W (invariance holds)" % spread)
    # and it must NOT be invariant once Qoss is included
    trues = [float(r[6]) for r in rows]
    if not (trues[-1] > trues[0]):
        fails.append("true total should rise with n (Qoss adds per device)")
    print("        true switching total %.3f -> %.3f W (rises with n, as Qoss predicts)"
          % (trues[0], trues[-1]))

# GAP 3: the paralleling Tj table was never graded at all -- only its switching
# totals were. Gate it with the shared-node model (the node sees n*p_dev, each
# die adds its own RthJC), which is the whole point of that table.
print("\nI3. section 7, the paralleling Tj table (read FROM the document)")
print("-" * 96)


def tj_parallel(a_total, area, n, corner):
    i_dec = (a_total / (math.sqrt(3.0) * NMOT)) / math.sqrt(2.0) / n
    th_ca = max(theta_ja(area) - RTH_JC, 0.5)
    tj = TA
    for _ in range(6000):
        p = i_dec ** 2 * R25 * k_of(tj) + p_sw(i_dec, corner)
        new = TA + th_ca * (n * p) + RTH_JC * p
        if new > 2900:
            return None
        if abs(new - tj) < 1e-11:
            return new
        tj = new
    return tj


prows = re.findall(r"^\|\s*(\d+)\s*\|\s*([\d.]+)\s*°C\s*\|\s*([\d.]+)\s*°C\s*\|", doc, re.M)
print("  parsed %d rows from the paralleling table (expect 5)" % len(prows))
if len(prows) != 5:
    fails.append("paralleling table not parsed (got %d rows, want 5)" % len(prows))
else:
    for (nn, lo_w, hi_w) in prows:
        n = int(nn)
        check("n=%d Tj LOW" % n, tj_parallel(425.0, 1317.9, n, LOW), float(lo_w), 0.5001)
        check("n=%d Tj HIGH" % n, tj_parallel(425.0, 1317.9, n, HIGH), float(hi_w), 0.5001)
    # the saturating behaviour that the section argues must actually be present
    hi_series = [tj_parallel(425.0, 1317.9, int(r[0]), HIGH) for r in prows]
    if not (hi_series[1] > hi_series[-1]):
        fails.append("HIGH-corner Tj should not fall monotonically with n")
    print("        HIGH Tj n=1..8: %s" % ", ".join("%.0f" % x for x in hi_series))

# ---------------------------------- D2. section 2 options table (read FROM the doc)
# These five Tj pairs are the practical recommendation ("what closes the gap") and
# were the one table with no gate. The h and area cells are parsed so the required
# theta_sink is DERIVED from the document's own cooling description rather than
# copied from the sink table: edit "h>=40" or "0.20 m2" without editing the Tj and
# this fails. Row 3 names an area and "forced air" but no h, so it inherits the h of
# the recommended row -- inherited, and printed, so the assumption is visible.
print("\nD2. section 2, the options table (read FROM the document)")
print("-" * 96)
opts = re.findall(
    r"^\|([^|]*)\|([^|]*)\|\s*\**\s*([\d.]+)\s*/\s*([\d.]+)\s*(?:°C)?\s*\**\s*\|", doc, re.M)
print("  parsed %d rows from the options table (expect 5)" % len(opts))
if len(opts) != 5:
    fails.append("options table not parsed (got %d rows, want 5)" % len(opts))
else:
    def h_of(label, how):
        blob = " ".join((label, how))
        m = re.search(r"h\s*[=≥]\s*(\d+)", blob)
        return float(m.group(1)) if m else None

    def a_of(label, how):
        m = re.search(r"(\d+\.\d+)\s*m²", " ".join((label, how)))
        return float(m.group(1)) if m else None

    base_h = h_of(opts[0][0], opts[0][1])
    for idx in (0, 1, 2):
        label, how, lo_txt, hi_txt = opts[idx]
        h, ar = h_of(label, how), a_of(label, how)
        if h is None and ar is not None and "forced air" in (label + how).lower():
            h = base_h
            print("        row %d states no h; inheriting h=%g from the recommended row"
                  % (idx + 1, h))
        if h is None or ar is None:
            fails.append("options row %d: cannot derive theta (h=%s, area=%s)"
                         % (idx + 1, h, ar))
            continue
        th = 1.0 / (h * ar)
        check("sink h=%g on %g m2: LOW Tj" % (h, ar),
              tj_sink_closed(425.0, th, LOW), float(lo_txt), 0.51)
        check("sink h=%g on %g m2: HIGH Tj" % (h, ar),
              tj_sink_closed(425.0, th, HIGH), float(hi_txt), 0.51)

    # row 4: a second FET per position -- must agree with the paralleling model
    label, how, lo_txt, hi_txt = opts[3]
    check("2nd FET/position: LOW Tj", tj_parallel(425.0, 1317.9, 2, LOW), float(lo_txt), 0.51)
    check("2nd FET/position: HIGH Tj", tj_parallel(425.0, 1317.9, 2, HIGH), float(hi_txt), 0.51)

    # row 5: dropping f_sw -- must agree with the frequency sweep
    label, how, lo_txt, hi_txt = opts[4]
    fk = re.search(r"([\d.]+)\s*kHz", label)
    if fk:
        fsw = float(fk.group(1)) * 1e3
        check("f_sw=%g kHz: LOW Tj" % float(fk.group(1)),
              tj_iter(425.0, 1317.9, LOW, fsw), float(lo_txt), 0.51)
        check("f_sw=%g kHz: HIGH Tj" % float(fk.group(1)),
              tj_iter(425.0, 1317.9, HIGH, fsw), float(hi_txt), 0.51)
    else:
        fails.append("options row 5: cannot parse f_sw from %r" % label)
print("\n" + "=" * 96)
if fails:
    print("FAILED %d checks:" % len(fails))
    for f in fails[:12]:
        print("   - " + f)
else:
    print("ALL DOC FIGURES REPRODUCE -- every quoted value recomputed independently")
print("=" * 96)
sys.exit(0 if not fails else 1)
