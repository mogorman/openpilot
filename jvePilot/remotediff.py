#!/usr/bin/env python3
"""Diff a `--preset remote` capture: find frames that appear only around
REMOTE marks. Usage: python3 remotediff.py LOGFILE"""
import sys
from collections import defaultdict, Counter

path = sys.argv[1]
frames = []
marks = []
for line in open(path):
    parts = line.rstrip("\n").split("\t")
    if len(parts) == 3 and parts[1] == "MARK":
        marks.append((float(parts[0]), parts[2]))
    elif len(parts) == 4:
        frames.append((float(parts[0]), int(parts[1]), int(parts[2], 16), parts[3]))

if not frames:
    print("no frames"); sys.exit(1)

glob = defaultdict(int)
for f in frames:
    glob[(f[1], f[2], f[3])] += 1

# windows: from each mark to the next (REMOTE/PHYSICAL marks get their own)
wins = []
for i, (t, l) in enumerate(marks):
    end = marks[i + 1][0] if i + 1 < len(marks) else t + 30
    wins.append((t, min(end, t + 60), l))

print(f"{len(frames)} frames, {len(marks)} marks\n")
for lo, hi, label in wins:
    if "IDLE" in label or "END" in label or "BASELINE" in label:
        continue
    inside = [f for f in frames if lo <= f[0] <= hi]
    ic = Counter((f[1], f[2], f[3]) for f in inside)
    uniq = {k: v for k, v in ic.items() if glob[k] == v}
    addr_count = defaultdict(int)
    for (b, a, p) in uniq:
        addr_count[(b, a)] += 1
    print(f"== {label}  [{lo - marks[0][0]:.0f}s..{hi - marks[0][0]:.0f}]  "
          f"{len(inside)} frames, {len(uniq)} exclusive payloads, "
          f"{len(addr_count)} exclusive addresses")
    top = sorted(addr_count.items(), key=lambda x: -x[1])[:12]
    for (b, a), n in top:
        ps = sorted(p for (bb, aa, p) in uniq if (bb, aa) == (b, a))[:6]
        print(f"   bus{b} 0x{a:03x} x{n}: {', '.join(ps)}")
    print()