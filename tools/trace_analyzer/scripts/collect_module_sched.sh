#!/usr/bin/env bash
# Collect short-window scheduler evidence for a single PNC module.
# This is diagnostic data; do not merge it into baseline latency statistics.

set -euo pipefail

DURATION_S=20
OUTPUT_DIR=""
MODULE=""
TARGET_PID=""
TRACE_DIR=""
CAPTURE_STATUS="initializing"
METADATA_FILE=""

usage() {
  cat <<'EOF'
Usage:
  tools/trace_analyzer/scripts/collect_module_sched.sh --module planning|prediction [options]

Options:
  --module NAME       Required: planning or prediction
  --pid PID           Module mainboard PID (default: auto-detect from DAG)
  --duration SEC      Capture duration in seconds (default: 20)
  --output DIR        Output directory (default: data/<module>_sched_<timestamp>)
  --trace-dir DIR     Optional Apollo trace directory recorded concurrently
  -h, --help          Show this help

The script asks for sudo because kernel sched tracepoints require root access.
It snapshots and filters to every thread that belongs to the selected module
process. All timestamps use CLOCK_MONOTONIC_RAW, matching Apollo mono_ns.
EOF
}

fail() {
  echo "ERROR: $*" >&2
  exit 1
}

require_command() {
  command -v "$1" >/dev/null 2>&1 || fail "required command not found: $1"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --module)
      [[ $# -ge 2 ]] || fail "--module requires a value"
      MODULE="$2"
      shift 2
      ;;
    --pid)
      [[ $# -ge 2 ]] || fail "--pid requires a value"
      TARGET_PID="$2"
      shift 2
      ;;
    --duration)
      [[ $# -ge 2 ]] || fail "--duration requires a value"
      DURATION_S="$2"
      shift 2
      ;;
    --output)
      [[ $# -ge 2 ]] || fail "--output requires a value"
      OUTPUT_DIR="$2"
      shift 2
      ;;
    --trace-dir)
      [[ $# -ge 2 ]] || fail "--trace-dir requires a value"
      TRACE_DIR="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      fail "unknown option: $1"
      ;;
  esac
done

[[ "$MODULE" == "planning" || "$MODULE" == "prediction" ]] \
  || fail "--module must be planning or prediction"
[[ "$DURATION_S" =~ ^[1-9][0-9]*$ ]] || fail "duration must be a positive integer"
if [[ -n "$TARGET_PID" ]]; then
  [[ "$TARGET_PID" =~ ^[1-9][0-9]*$ ]] || fail "PID must be a positive integer"
fi

for command_name in perf python3 pgrep ps awk paste sed sudo find sort stat readlink flock; do
  require_command "$command_name"
done

if [[ "${APOLLO_PNC_SCHED_CAPTURE_LOCK_HELD:-0}" != "1" ]]; then
  exec 9>/tmp/apollo_pnc_sched_capture.lock
  flock -n 9 || fail "another PNC scheduler capture is already running"
fi

if [[ -z "$TARGET_PID" ]]; then
  TARGET_PID="$(pgrep -xo "$MODULE" || true)"
fi
if [[ -z "$TARGET_PID" ]]; then
  TARGET_PID="$(pgrep -fo "mainboard.*${MODULE}.*\.dag" || true)"
fi
[[ -n "$TARGET_PID" ]] \
  || fail "${MODULE} process not found; pass --pid from ps -ef | grep mainboard"
[[ -d "/proc/$TARGET_PID/task" ]] || fail "PID $TARGET_PID is not running"

if [[ -z "$OUTPUT_DIR" ]]; then
  OUTPUT_DIR="/media/ssd/apollo10/data/${MODULE}_sched_$(date +%Y%m%d%H%M%S)"
fi
mkdir -p "$OUTPUT_DIR"
OUTPUT_DIR="$(readlink -f "$OUTPUT_DIR")"
METADATA_FILE="$OUTPUT_DIR/metadata.txt"
if [[ -n "$TRACE_DIR" ]]; then
  TRACE_DIR="$(readlink -f "$TRACE_DIR")"
fi

thread_snapshot() {
  ps -T -p "$TARGET_PID" -o pid,tid,psr,stat,comm,wchan:32 > "$1"
}

all_thread_ids() {
  find "/proc/$TARGET_PID/task" -mindepth 1 -maxdepth 1 -type d -printf '%f\n' \
    | sort -n
}

clock_anchor() {
  local label="$1"
  python3 - "$label" "$OUTPUT_DIR/clock_anchors.csv" <<'PY'
import csv
import os
import sys
import time

label, output_path = sys.argv[1:]
mono_before = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
raw_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
mono_after = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
row = {
    "label": label,
    "mono_mid_ns": (mono_before + mono_after) // 2,
    "mono_raw_ns": raw_ns,
    "uncertainty_ns": (mono_after - mono_before + 1) // 2,
    "raw_minus_mono_ns": raw_ns - ((mono_before + mono_after) // 2),
    "realtime_ns": time.time_ns(),
}
write_header = not os.path.exists(output_path) or os.path.getsize(output_path) == 0
with open(output_path, "a", newline="") as stream:
    writer = csv.DictWriter(stream, fieldnames=row.keys())
    if write_header:
        writer.writeheader()
    writer.writerow(row)
PY
}

append_completion_metadata() {
  local exit_code=$?
  if [[ -n "$METADATA_FILE" && -e "$METADATA_FILE" ]]; then
    {
      echo "capture_status=$CAPTURE_STATUS"
      echo "script_exit_code=$exit_code"
      echo "finished_at=$(date --iso-8601=seconds)"
      if [[ -e "$OUTPUT_DIR/perf_sched.data" ]]; then
        echo "perf_data_bytes=$(stat -c %s "$OUTPUT_DIR/perf_sched.data")"
      fi
      if [[ -e "$OUTPUT_DIR/module_timehist.txt" ]]; then
        echo "timehist_bytes=$(stat -c %s "$OUTPUT_DIR/module_timehist.txt")"
      fi
    } >> "$METADATA_FILE" 2>/dev/null || true
  fi
  exit "$exit_code"
}
trap append_completion_metadata EXIT

thread_snapshot "$OUTPUT_DIR/threads_before.txt"
all_thread_ids > "$OUTPUT_DIR/tids_capture.txt"
mapfile -t CAPTURE_TID_ARRAY < "$OUTPUT_DIR/tids_capture.txt"
[[ ${#CAPTURE_TID_ARRAY[@]} -gt 0 ]] || fail "no threads found for PID $TARGET_PID"

CAPTURE_TIDS="$(paste -sd, "$OUTPUT_DIR/tids_capture.txt")"
PID_FILTER=""
SWITCH_FILTER=""
for tid in "${CAPTURE_TID_ARRAY[@]}"; do
  if [[ -n "$PID_FILTER" ]]; then
    PID_FILTER+=" || "
    SWITCH_FILTER+=" || "
  fi
  PID_FILTER+="pid == $tid"
  SWITCH_FILTER+="prev_pid == $tid || next_pid == $tid"
done

{
  echo "capture_format_version=1"
  echo "created_at=$(date --iso-8601=seconds)"
  echo "hostname=$(hostname)"
  echo "kernel=$(uname -r)"
  echo "perf_version=$(perf version)"
  echo "module=$MODULE"
  echo "duration_s=$DURATION_S"
  echo "target_pid=$TARGET_PID"
  echo "apollo_trace_dir=$TRACE_DIR"
  echo "perf_clock=CLOCK_MONOTONIC_RAW"
  echo "apollo_trace_clock=CLOCK_MONOTONIC_RAW"
  echo "record_scope=all_threads_at_capture_start"
  echo "capture_tid_count=${#CAPTURE_TID_ARRAY[@]}"
  echo "capture_tids=$CAPTURE_TIDS"
  echo "record_events=sched_switch,sched_wakeup,sched_wakeup_new,sched_migrate_task"
} > "$METADATA_FILE"

echo "${MODULE} PID: $TARGET_PID"
echo "Captured threads (${#CAPTURE_TID_ARRAY[@]}): $CAPTURE_TIDS"
echo "Checking sudo access for kernel scheduler events..."
sudo -v

clock_anchor before
CAPTURE_STATUS="recording"
echo "Recording $DURATION_S seconds to $OUTPUT_DIR/perf_sched.data"
sudo perf record \
  -a \
  --clockid CLOCK_MONOTONIC_RAW \
  --no-buildid \
  -e sched:sched_switch --filter "$SWITCH_FILTER" \
  -e sched:sched_wakeup --filter "$PID_FILTER" \
  -e sched:sched_wakeup_new --filter "$PID_FILTER" \
  -e sched:sched_migrate_task --filter "$PID_FILTER" \
  -o "$OUTPUT_DIR/perf_sched.data" \
  -- sleep "$DURATION_S"
clock_anchor after
CAPTURE_STATUS="recorded"

sudo chown "$(id -u):$(id -g)" "$OUTPUT_DIR/perf_sched.data"
if [[ -d "/proc/$TARGET_PID/task" ]]; then
  thread_snapshot "$OUTPUT_DIR/threads_after.txt"
else
  echo "PID $TARGET_PID exited during capture" > "$OUTPUT_DIR/threads_after.txt"
fi

echo "Exporting filtered scheduler timeline..."
perf sched timehist \
  -i "$OUTPUT_DIR/perf_sched.data" \
  -t "$CAPTURE_TIDS" \
  -w -V --state \
  > "$OUTPUT_DIR/module_timehist.txt"
CAPTURE_STATUS="complete"

echo "Capture complete: $OUTPUT_DIR"
echo "Use module_timehist.txt together with the concurrent trace run."
