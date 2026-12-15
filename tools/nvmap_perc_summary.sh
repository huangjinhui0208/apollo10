#!/usr/bin/env bash
# Summarize nvmap/iovmm allocations for perception mainboard.
# Usage: sudo bash tools/nvmap_perc_summary.sh [pid]
set -euo pipefail

PERC="${1:-}"
if [[ -z "${PERC}" ]]; then
  PERC="$(pgrep -nf 'mainboard.*camera_detection_multi_stage_front' || true)"
fi
if [[ -z "${PERC}" ]]; then
  echo "perception mainboard pid not found" >&2
  exit 1
fi

MAPS="/sys/kernel/debug/nvmap/iovmm/maps"
CLIENTS="/sys/kernel/debug/nvmap/iovmm/clients"

echo "PID=${PERC}"
echo "=== clients line ==="
grep -E " ${PERC} |^total" "${CLIENTS}" || true
echo

python3 - "${MAPS}" "${PERC}" <<'PY'
import re
import sys
from collections import Counter

maps_path, pid = sys.argv[1], sys.argv[2]
text = open(maps_path).read().splitlines()

def gb(k):
    return float(k or 0) / 1024.0 / 1024.0

# maps process header examples:
#   "user                        mainboard  3691896   31235236K"
#   "                             gnome-shell     2513       5772K"
header_re = re.compile(
    r"^(?:user\s+)?\s*(\S+)\s+" + re.escape(pid) + r"\s+(\d+)K\s*$"
)
any_header_re = re.compile(
    r"^(?:user\s+)?\s*\S+\s+(\d+)\s+(\d+)K\s*$"
)
alloc_re = re.compile(
    r"^\s+0\s+(\d+)K\s+[0-9a-fA-Fx]+\s+\d+\s+[0-9a-fA-Fx]+(?:\s+(\d+)K)?\s*$"
)

in_block = False
declared_total = None
proc_name = None
alloc_sizes_k = []
map_sizes_k = []

for line in text:
    if line.startswith("CLIENT") or ("BASE" in line and "FLAGS" in line):
        continue

    hm = header_re.match(line)
    if hm:
        in_block = True
        proc_name = hm.group(1)
        declared_total = int(hm.group(2))
        continue

    if in_block:
        am = any_header_re.match(line)
        if am and am.group(1) != pid:
            in_block = False
            continue

    if not in_block:
        continue

    m = alloc_re.match(line)
    if not m:
        continue
    sz = int(m.group(1))
    alloc_sizes_k.append(sz)
    if m.group(2):
        map_sizes_k.append(int(m.group(2)))

print(f"process name:          {proc_name}")
if declared_total is None:
    print("WARN: pid block not found in maps; check PID / maps format")
else:
    print(f"process declared SIZE: {gb(declared_total):.2f} GB  ({declared_total}K)")
print(f"parsed alloc entries:  {len(alloc_sizes_k)}")
print(f"sum of alloc SIZE:     {gb(sum(alloc_sizes_k)):.2f} GB")
if map_sizes_k:
    print(f"sum of MAPSIZE:        {gb(sum(map_sizes_k)):.2f} GB  (mapped subset)")

if not alloc_sizes_k:
    print("\nNo alloc lines parsed. Dumping nearby maps lines for debug:")
    for i, line in enumerate(text):
        if pid in line:
            for j in range(i, min(i + 15, len(text))):
                print(repr(text[j]))
            break
    sys.exit(0)

print("\nTop 20 unique alloc sizes (count x size):")
for sz, n in Counter(alloc_sizes_k).most_common(20):
    print(f"  {n:4d} x {sz/1024:8.2f} MB  = {gb(n * sz):6.2f} GB")

print("\nBuckets by alloc SIZE:")
buckets = [
    (1024 * 1024, None, ">=1GB"),
    (512 * 1024, 1024 * 1024, "512MB-1GB"),
    (256 * 1024, 512 * 1024, "256-512MB"),
    (128 * 1024, 256 * 1024, "128-256MB"),
    (64 * 1024, 128 * 1024, "64-128MB"),
    (16 * 1024, 64 * 1024, "16-64MB"),
    (4 * 1024, 16 * 1024, "4-16MB"),
    (1024, 4 * 1024, "1-4MB"),
    (0, 1024, "<1MB"),
]
for lo, hi, label in buckets:
    group = [s for s in alloc_sizes_k if s >= lo and (hi is None or s < hi)]
    if not group:
        continue
    print(f"  {label:12s} n={len(group):5d}  sum={gb(sum(group)):6.2f} GB")

print("\nNote: many ~50-150MB blocks => TRT activation/feature maps;")
print("workspace 1GB may be split across many mappings.")
PY
