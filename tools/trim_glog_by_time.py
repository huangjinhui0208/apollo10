#!/usr/bin/env python3
"""Trim Apollo glog files strictly to a wall-clock window [start_ts, end_ts].

Only lines whose timestamp falls within [start_ts, end_ts] are kept.
Lines before start or after end are dropped. File headers such as
"Log file created at: ..." are kept only when that timestamp is in-window.
Continuation lines (no glog prefix) after an in-window log line are kept.

Glog line prefix: I0703 17:12:59.123456  (MMDD HH:MM:SS)
Year is taken from start_ts (YYYYMMDDHHMMSS).

Usage:
  python3 tools/trim_glog_by_time.py START_TS END_TS file1 [file2 ...]
  python3 tools/trim_glog_by_time.py 20260703171146 20260703171259 /path/to/log/*.INFO.*
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

# I0703 17:12:59.123456 or E0703 17:12:59
GLOG_LINE_TS = re.compile(r"^[IWEF](\d{4}) (\d{2}):(\d{2}):(\d{2})(?:\.|\s)")
LOG_CREATED_AT = re.compile(
    r"^Log file created at:\s*(\d{4})/(\d{2})/(\d{2}) (\d{2}):(\d{2}):(\d{2})"
)


def line_ts_14(line: str, year: str) -> str | None:
    m = GLOG_LINE_TS.match(line)
    if not m:
        return None
    mmdd, hh, mm, ss = m.groups()
    return f"{year}{mmdd}{hh}{mm}{ss}"


def log_created_ts_14(line: str) -> str | None:
    m = LOG_CREATED_AT.match(line)
    if not m:
        return None
    y, mo, d, hh, mm, ss = m.groups()
    return f"{y}{mo}{d}{hh}{mm}{ss}"


def in_window(ts: str, start_ts: str, end_ts: str) -> bool:
    return start_ts <= ts <= end_ts


def trim_file(path: Path, start_ts: str, end_ts: str, year: str) -> tuple[int, int, int]:
    """Return (kept, dropped, total). Overwrites path in place."""
    text = path.read_text(encoding="utf-8", errors="replace")
    if not text:
        return 0, 0, 0

    kept_lines: list[str] = []
    dropped = 0
    total = 0
    in_block = False  # continuation lines after an in-window entry

    for line in text.splitlines(keepends=True):
        total += 1
        ts = line_ts_14(line, year)
        if ts is not None:
            if in_window(ts, start_ts, end_ts):
                kept_lines.append(line)
                in_block = True
            else:
                dropped += 1
                in_block = False
            continue

        header_ts = log_created_ts_14(line)
        if header_ts is not None:
            if in_window(header_ts, start_ts, end_ts):
                kept_lines.append(line)
            else:
                dropped += 1
            in_block = False
            continue

        if in_block:
            kept_lines.append(line)
        else:
            dropped += 1

    path.write_text("".join(kept_lines), encoding="utf-8")
    return len(kept_lines), dropped, total


def main() -> int:
    if len(sys.argv) < 4:
        print(__doc__, file=sys.stderr)
        return 1

    start_ts = sys.argv[1]
    end_ts = sys.argv[2]
    if len(start_ts) != 14 or len(end_ts) != 14 or not start_ts.isdigit() or not end_ts.isdigit():
        print("error: START_TS and END_TS must be 14-digit YYYYMMDDHHMMSS", file=sys.stderr)
        return 1
    if start_ts > end_ts:
        print("error: start after end", file=sys.stderr)
        return 1

    year = start_ts[:4]
    paths = [Path(p) for p in sys.argv[3:]]
    if not paths:
        print("error: no files", file=sys.stderr)
        return 1

    total_kept = total_dropped = files_ok = 0
    for path in paths:
        if not path.is_file():
            print(f"skip (not file): {path}", file=sys.stderr)
            continue
        kept, dropped, _ = trim_file(path, start_ts, end_ts, year)
        total_kept += kept
        total_dropped += dropped
        files_ok += 1
        print(f"trimmed {path.name}: kept={kept} dropped={dropped}")

    print(
        f"done: {files_ok} files, kept {total_kept} lines, "
        f"dropped {total_dropped} (window {start_ts} → {end_ts})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
