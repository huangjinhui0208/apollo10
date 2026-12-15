#!/usr/bin/env bash
# Collect scheduler evidence for Apollo Control callback start delays.
# Diagnostic capture only: do not mix these latency samples into the baseline.

set -euo pipefail

DURATION_S=60
OUTPUT_DIR=""
CONTROL_PID=""
PROCESS_NAME="control"
TRACE_DIR=""
WORKER_TIDS_ARG=""
INCLUDE_TIMER_THREAD=1
TIMER_TID_ARG=""
CAPTURE_STATUS="initializing"
METADATA_FILE=""

usage() {
  cat <<'EOF'
Usage:
  tools/trace_analyzer/scripts/collect_control_sched.sh [options]

Options:
  --duration SEC       Capture duration in seconds (default: 60)
  --output DIR         Output directory (default: data/control_sched_<timestamp>)
  --pid PID            Control process PID (default: auto-detect)
  --process-name NAME  Exact process name for auto-detection (default: control)
  --worker-tids LIST   Override worker TIDs, comma-separated
  --include-timer-thread
                       Capture the Cyber timing-wheel thread (default)
  --workers-only       Capture only Control workers; disables timer diagnosis
  --timer-tid TID      Override timing-wheel TID; implies --include-timer-thread
  --trace-dir DIR      Optional Apollo trace directory recorded at the same time
  -h, --help           Show this help

The script asks for sudo because kernel sched tracepoints require root access.
Only sched events whose target is one of the detected Control workers or the
selected Cyber timing-wheel thread are kept.  With a newly built Control,
Cyber trace events validate that the selected timer TID is the real wheel.
perf timestamps explicitly use CLOCK_MONOTONIC_RAW, matching Apollo mono_ns.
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
    --pid)
      [[ $# -ge 2 ]] || fail "--pid requires a value"
      CONTROL_PID="$2"
      shift 2
      ;;
    --process-name)
      [[ $# -ge 2 ]] || fail "--process-name requires a value"
      PROCESS_NAME="$2"
      shift 2
      ;;
    --worker-tids)
      [[ $# -ge 2 ]] || fail "--worker-tids requires a value"
      WORKER_TIDS_ARG="$2"
      shift 2
      ;;
    --include-timer-thread)
      INCLUDE_TIMER_THREAD=1
      shift
      ;;
    --workers-only)
      INCLUDE_TIMER_THREAD=0
      TIMER_TID_ARG=""
      shift
      ;;
    --timer-tid)
      [[ $# -ge 2 ]] || fail "--timer-tid requires a value"
      TIMER_TID_ARG="$2"
      INCLUDE_TIMER_THREAD=1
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

[[ "$DURATION_S" =~ ^[1-9][0-9]*$ ]] || fail "duration must be a positive integer"
if [[ -n "$CONTROL_PID" ]]; then
  [[ "$CONTROL_PID" =~ ^[1-9][0-9]*$ ]] || fail "PID must be a positive integer"
fi
if [[ -n "$WORKER_TIDS_ARG" ]]; then
  [[ "$WORKER_TIDS_ARG" =~ ^[1-9][0-9]*(,[1-9][0-9]*)*$ ]] \
    || fail "--worker-tids must be a comma-separated integer list"
fi
if [[ -n "$TIMER_TID_ARG" ]]; then
  [[ "$TIMER_TID_ARG" =~ ^[1-9][0-9]*$ ]] \
    || fail "--timer-tid must be a positive integer"
fi

for command_name in perf python3 ps pgrep awk paste sed sudo find sort stat flock; do
  require_command "$command_name"
done

if [[ "${APOLLO_PNC_SCHED_CAPTURE_LOCK_HELD:-0}" != "1" ]]; then
  exec 9>/tmp/apollo_pnc_sched_capture.lock
  flock -n 9 || fail "another PNC scheduler capture is already running"
fi

if [[ -z "$CONTROL_PID" ]]; then
  CONTROL_PID="$(pgrep -xo "$PROCESS_NAME" || true)"
  if [[ -z "$CONTROL_PID" ]]; then
    CONTROL_PID="$(pgrep -fo 'mainboard.*control_component/dag/control.dag' || true)"
  fi
fi

[[ -n "$CONTROL_PID" ]] || fail "Control process not found; start Apollo Control or pass --pid"
[[ -d "/proc/$CONTROL_PID/task" ]] || fail "PID $CONTROL_PID is not running"

if [[ -z "$OUTPUT_DIR" ]]; then
  OUTPUT_DIR="/media/ssd/apollo10/data/control_sched_$(date +%Y%m%d%H%M%S)"
fi
mkdir -p "$OUTPUT_DIR"
OUTPUT_DIR="$(readlink -f "$OUTPUT_DIR")"
METADATA_FILE="$OUTPUT_DIR/metadata.txt"

if [[ -n "$TRACE_DIR" ]]; then
  TRACE_DIR="$(readlink -f "$TRACE_DIR")"
fi

all_thread_ids() {
  find "/proc/$CONTROL_PID/task" -mindepth 1 -maxdepth 1 -type d -printf '%f\n' \
    | sort -n
}

thread_snapshot() {
  local output_file="$1"
  ps -T -p "$CONTROL_PID" -o pid,tid,psr,stat,comm,wchan:32 > "$output_file"
}

auto_detect_worker_ids() {
  local sample
  for sample in 1 2 3 4 5; do
    ps -T -p "$CONTROL_PID" -o tid=,stat=,comm=,wchan= \
      | awk '$3 == "mainboard" && $4 ~ /futex/ {print $1}'
    sleep 0.02
  done | sort -nu
}

auto_detect_timer_id() {
  local sample_window_s="0.4"
  local target_switches=200
  local best_tid=""
  local best_diff=2147483647
  local tid before after delta diff
  local -a candidates=()
  declare -A switches_before

  mapfile -t candidates < <(
    ps -T -p "$CONTROL_PID" -o tid=,comm=,wchan= \
      | awk -v pid="$CONTROL_PID" \
          '$1 != pid && $2 == "mainboard" && $3 ~ /hrtimer_nanosleep/ {print $1}'
  )
  [[ ${#candidates[@]} -gt 0 ]] || return 1

  printf 'tid,switches_before,switches_after,switch_delta,target_delta\n' \
    > "$OUTPUT_DIR/timer_candidates.csv"
  for tid in "${candidates[@]}"; do
    [[ -r "/proc/$CONTROL_PID/task/$tid/schedstat" ]] || continue
    read -r _ _ before < "/proc/$CONTROL_PID/task/$tid/schedstat"
    switches_before["$tid"]="$before"
  done
  sleep "$sample_window_s"
  for tid in "${candidates[@]}"; do
    [[ -n "${switches_before[$tid]:-}" ]] || continue
    [[ -r "/proc/$CONTROL_PID/task/$tid/schedstat" ]] || continue
    read -r _ _ after < "/proc/$CONTROL_PID/task/$tid/schedstat"
    before="${switches_before[$tid]}"
    delta=$((after - before))
    diff=$((delta - target_switches))
    ((diff < 0)) && diff=$((-diff))
    printf '%s,%s,%s,%s,%s\n' \
      "$tid" "$before" "$after" "$delta" "$target_switches" \
      >> "$OUTPUT_DIR/timer_candidates.csv"
    if ((diff < best_diff)); then
      best_diff="$diff"
      best_tid="$tid"
    fi
  done

  [[ -n "$best_tid" ]] || return 1
  printf '%s\n' "$best_tid"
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
mono_mid_ns = (mono_before + mono_after) // 2
row = {
    "label": label,
    "mono_mid_ns": mono_mid_ns,
    "mono_raw_ns": raw_ns,
    "uncertainty_ns": (mono_after - mono_before + 1) // 2,
    "raw_minus_mono_ns": raw_ns - mono_mid_ns,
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
  local perf_data_bytes
  if [[ -n "$METADATA_FILE" && -e "$METADATA_FILE" ]]; then
    {
      echo "capture_status=$CAPTURE_STATUS"
      echo "script_exit_code=$exit_code"
      echo "finished_at=$(date --iso-8601=seconds)"
      if [[ -e "$OUTPUT_DIR/perf_sched.data" ]]; then
        perf_data_bytes="$(stat -c %s "$OUTPUT_DIR/perf_sched.data" 2>/dev/null || echo unknown)"
        echo "perf_data_bytes=$perf_data_bytes"
        if [[ "$perf_data_bytes" =~ ^[0-9]+$ ]]; then
          echo "perf_data_bytes_per_s=$((perf_data_bytes / DURATION_S))"
        fi
      fi
      if [[ -e "$OUTPUT_DIR/control_timehist.txt" ]]; then
        echo "timehist_bytes=$(stat -c %s "$OUTPUT_DIR/control_timehist.txt" 2>/dev/null || echo unknown)"
      fi
    } >> "$METADATA_FILE" 2>/dev/null || true
  fi
  exit "$exit_code"
}
trap append_completion_metadata EXIT

thread_snapshot "$OUTPUT_DIR/threads_before.txt"
all_thread_ids > "$OUTPUT_DIR/tids_all_before.txt"

if [[ -n "$WORKER_TIDS_ARG" ]]; then
  printf '%s\n' "$WORKER_TIDS_ARG" | tr ',' '\n' | sort -nu \
    > "$OUTPUT_DIR/tids_workers.txt"
  WORKER_DETECTION="explicit_override"
else
  auto_detect_worker_ids > "$OUTPUT_DIR/tids_workers.txt"
  WORKER_DETECTION="mainboard_futex_only_5_samples"
fi

mapfile -t WORKER_TID_ARRAY < "$OUTPUT_DIR/tids_workers.txt"
[[ ${#WORKER_TID_ARRAY[@]} -gt 0 ]] || fail "no Control worker TIDs detected"
for tid in "${WORKER_TID_ARRAY[@]}"; do
  [[ -d "/proc/$CONTROL_PID/task/$tid" ]] \
    || fail "worker TID $tid does not belong to running Control PID $CONTROL_PID"
done
if [[ ${#WORKER_TID_ARRAY[@]} -lt 4 || ${#WORKER_TID_ARRAY[@]} -gt 64 ]]; then
  echo "WARNING: detected ${#WORKER_TID_ARRAY[@]} worker TIDs; inspect tids_workers.txt" >&2
fi

TIMER_TID=""
TIMER_DETECTION="disabled"
if [[ "$INCLUDE_TIMER_THREAD" -eq 1 ]]; then
  if [[ -n "$TIMER_TID_ARG" ]]; then
    TIMER_TID="$TIMER_TID_ARG"
    TIMER_DETECTION="explicit_override"
  else
    TIMER_TID="$(auto_detect_timer_id)" \
      || fail "unable to identify Cyber timing-wheel thread; pass --timer-tid"
    TIMER_DETECTION="schedstat_nearest_500hz_400ms"
  fi
  [[ -d "/proc/$CONTROL_PID/task/$TIMER_TID" ]] \
    || fail "timer TID $TIMER_TID does not belong to Control PID $CONTROL_PID"
fi

CAPTURE_TID_ARRAY=("${WORKER_TID_ARRAY[@]}")
if [[ -n "$TIMER_TID" ]]; then
  CAPTURE_TID_ARRAY+=("$TIMER_TID")
fi
printf '%s\n' "${CAPTURE_TID_ARRAY[@]}" | sort -nu \
  > "$OUTPUT_DIR/tids_capture.txt"
mapfile -t CAPTURE_TID_ARRAY < "$OUTPUT_DIR/tids_capture.txt"

WORKER_TIDS="$(paste -sd, "$OUTPUT_DIR/tids_workers.txt")"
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
  echo "capture_format_version=3"
  echo "created_at=$(date --iso-8601=seconds)"
  echo "hostname=$(hostname)"
  echo "kernel=$(uname -r)"
  echo "perf_version=$(perf version)"
  echo "duration_s=$DURATION_S"
  echo "control_pid=$CONTROL_PID"
  echo "process_name=$PROCESS_NAME"
  echo "worker_detection=$WORKER_DETECTION"
  echo "worker_count=${#WORKER_TID_ARRAY[@]}"
  echo "worker_tids=$WORKER_TIDS"
  echo "apollo_trace_dir=$TRACE_DIR"
  echo "perf_clock=CLOCK_MONOTONIC_RAW"
  echo "apollo_trace_clock=CLOCK_MONOTONIC_RAW"
  if [[ -n "$TIMER_TID" ]]; then
    echo "record_scope=kernel_filtered_control_workers_and_timer"
  else
    echo "record_scope=kernel_filtered_control_workers"
  fi
  echo "timer_detection=$TIMER_DETECTION"
  echo "timer_tid=$TIMER_TID"
  if [[ -n "$TIMER_TID" ]]; then
    echo "control_timer_trace=required"
  else
    echo "control_timer_trace=disabled"
  fi
  echo "capture_tid_count=${#CAPTURE_TID_ARRAY[@]}"
  echo "capture_tids=$CAPTURE_TIDS"
  echo "record_events=sched_switch,sched_wakeup,sched_wakeup_new,sched_migrate_task"
} > "$METADATA_FILE"

echo "Control PID: $CONTROL_PID"
echo "Control workers (${#WORKER_TID_ARRAY[@]}): $WORKER_TIDS"
if [[ -n "$TIMER_TID" ]]; then
  echo "Cyber timing-wheel TID: $TIMER_TID ($TIMER_DETECTION)"
fi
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

if [[ -d "/proc/$CONTROL_PID/task" ]]; then
  all_thread_ids > "$OUTPUT_DIR/tids_all_after.txt"
  thread_snapshot "$OUTPUT_DIR/threads_after.txt"
else
  : > "$OUTPUT_DIR/tids_all_after.txt"
  echo "Control PID $CONTROL_PID exited during capture" > "$OUTPUT_DIR/threads_after.txt"
fi

echo "Exporting filtered Control scheduler timeline..."
perf sched timehist \
  -i "$OUTPUT_DIR/perf_sched.data" \
  -t "$CAPTURE_TIDS" \
  -w -V --state \
  > "$OUTPUT_DIR/control_timehist.txt"
CAPTURE_STATUS="complete"

echo "Capture complete: $OUTPUT_DIR"
echo "Key files:"
echo "  perf_sched.data       kernel-filtered scheduler events"
echo "  control_timehist.txt  Control worker wakeup/run timeline"
echo "  clock_anchors.csv     clock-domain validation anchors"
echo "  tids_workers.txt      worker TIDs included in the capture"
echo "  tids_capture.txt      all captured TIDs (plus timer when requested)"
echo "  metadata.txt          capture scope, clock and completion status"
