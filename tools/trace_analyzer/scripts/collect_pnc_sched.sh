#!/usr/bin/env bash
# Unified scheduler-capture entry point.
#
# The current diagnostic is deliberately Control-only.  A previous shared PNC
# implementation registered several sched_switch filters for thread chunks;
# switches connecting two captured chunks were recorded twice and broke
# perf sched timehist reconstruction.  Keep the convenient PNC output root,
# but delegate Control to its proven single-filter collector until Control is
# closed out.

set -euo pipefail

MODULES="control"
DURATION_S=20
OUTPUT_ROOT=""
TRACE_DIR=""
CONTROL_PID=""
PLANNING_PID=""
PREDICTION_PID=""
CONTROL_TIMER_TID=""
CAPTURE_STATUS="initializing"

usage() {
  cat <<'EOF'
Usage:
  tools/trace_analyzer/scripts/collect_pnc_sched.sh [options]

Options:
  --modules LIST          Must be control during the current Control diagnosis
                           (default: control)
  --duration SEC          Control capture duration (default: 20)
  --output-root DIR       Root directory (default: data/pnc_sched/<timestamp>)
  --trace-dir DIR         Concurrent Apollo trace directory
  --control-pid PID       Optional Control PID override
  --planning-pid PID      Optional Planning PID override
  --prediction-pid PID    Optional Prediction PID override
  --control-timer-tid TID Optional Control TimingWheel TID override
  -h, --help              Show this help

This unified entry currently delegates to collect_control_sched.sh, which
uses one non-overlapping sched_switch filter. It rejects overlapping captures.
Planning and Prediction collection is intentionally disabled until the
Control conclusion is closed out.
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
    --modules) [[ $# -ge 2 ]] || fail "--modules requires a value"; MODULES="$2"; shift 2 ;;
    --duration) [[ $# -ge 2 ]] || fail "--duration requires a value"; DURATION_S="$2"; shift 2 ;;
    --output-root) [[ $# -ge 2 ]] || fail "--output-root requires a value"; OUTPUT_ROOT="$2"; shift 2 ;;
    --trace-dir) [[ $# -ge 2 ]] || fail "--trace-dir requires a value"; TRACE_DIR="$2"; shift 2 ;;
    --control-pid) [[ $# -ge 2 ]] || fail "--control-pid requires a value"; CONTROL_PID="$2"; shift 2 ;;
    --planning-pid) [[ $# -ge 2 ]] || fail "--planning-pid requires a value"; PLANNING_PID="$2"; shift 2 ;;
    --prediction-pid) [[ $# -ge 2 ]] || fail "--prediction-pid requires a value"; PREDICTION_PID="$2"; shift 2 ;;
    --control-timer-tid) [[ $# -ge 2 ]] || fail "--control-timer-tid requires a value"; CONTROL_TIMER_TID="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) fail "unknown option: $1" ;;
  esac
done

[[ "$DURATION_S" =~ ^[1-9][0-9]*$ ]] || fail "duration must be a positive integer"
[[ "$MODULES" == "control" ]] \
  || fail "only --modules control is enabled while diagnosing Control; Planning/Prediction collection is deferred"
for pid in "$CONTROL_PID" "$PLANNING_PID" "$PREDICTION_PID" "$CONTROL_TIMER_TID"; do
  [[ -z "$pid" || "$pid" =~ ^[1-9][0-9]*$ ]] || fail "PID/TID must be a positive integer"
done
for command_name in perf python3 pgrep ps awk paste sed sudo find sort stat readlink flock ln comm; do
  require_command "$command_name"
done

IFS=',' read -r -a MODULE_ARRAY <<< "$MODULES"
declare -A SELECTED=()
for module in "${MODULE_ARRAY[@]}"; do
  [[ -z "${SELECTED[$module]:-}" ]] || fail "duplicate module: $module"
  SELECTED[$module]=1
done

exec 9>/tmp/apollo_pnc_sched_capture.lock
flock -n 9 || fail "another PNC scheduler capture is already running"

if [[ -z "$OUTPUT_ROOT" ]]; then
  OUTPUT_ROOT="/media/ssd/apollo10/data/pnc_sched/$(date +%Y%m%d%H%M%S)"
fi
mkdir -p "$OUTPUT_ROOT"
OUTPUT_ROOT="$(readlink -f "$OUTPUT_ROOT")"
if [[ -n "$TRACE_DIR" ]]; then
  TRACE_DIR="$(readlink -f "$TRACE_DIR")"
fi

# Do not rebuild the Control perf command here.  collect_control_sched.sh
# keeps all Control TIDs in one sched_switch selector, so an event has exactly
# one record and perf sched timehist can reconstruct complete worker slices.
{
  echo "created_at=$(date --iso-8601=seconds)"
  echo "modules=control"
  echo "duration_s=$DURATION_S"
  echo "trace_dir=$TRACE_DIR"
  echo "capture_mode=control_only_single_filter"
  echo "collector=collect_control_sched.sh"
} > "$OUTPUT_ROOT/capture_manifest.txt"

control_args=(--duration "$DURATION_S" --output "$OUTPUT_ROOT/control")
[[ -n "$CONTROL_PID" ]] && control_args+=(--pid "$CONTROL_PID")
[[ -n "$TRACE_DIR" ]] && control_args+=(--trace-dir "$TRACE_DIR")
[[ -n "$CONTROL_TIMER_TID" ]] && control_args+=(--timer-tid "$CONTROL_TIMER_TID")

echo "Control-only PNC capture: $DURATION_S s"
echo "Delegating to collect_control_sched.sh with one sched_switch filter..."
export APOLLO_PNC_SCHED_CAPTURE_LOCK_HELD=1
exec "$(dirname "$0")/collect_control_sched.sh" "${control_args[@]}"

pid_for_module() {
  local module="$1"
  local override="$2"
  local pid="$override"
  if [[ -z "$pid" ]]; then
    pid="$(pgrep -xo "$module" || true)"
  fi
  if [[ -z "$pid" ]]; then
    if [[ "$module" == "control" ]]; then
      pid="$(pgrep -fo 'mainboard.*control_component/dag/control.dag' || true)"
    else
      pid="$(pgrep -fo "mainboard.*${module}.*\\.dag" || true)"
    fi
  fi
  [[ -n "$pid" ]] || fail "${module} process not found; pass --${module}-pid"
  [[ -d "/proc/$pid/task" ]] || fail "${module} PID $pid is not running"
  printf '%s\n' "$pid"
}

all_thread_ids() {
  local pid="$1"
  find "/proc/$pid/task" -mindepth 1 -maxdepth 1 -type d -printf '%f\n' | sort -n
}

thread_snapshot() {
  local pid="$1"
  local output="$2"
  ps -T -p "$pid" -o pid,tid,psr,stat,comm,wchan:32 > "$output"
}

control_worker_ids() {
  local pid="$1"
  local sample
  for sample in 1 2 3 4 5; do
    ps -T -p "$pid" -o tid=,stat=,comm=,wchan= \
      | awk '$3 == "mainboard" && $4 ~ /futex/ {print $1}'
    sleep 0.02
  done | sort -nu
}

control_timer_id() {
  local pid="$1"
  local output_file="$2"
  local tid before after delta diff best_tid="" best_diff=2147483647
  declare -A switches_before=()
  mapfile -t candidates < <(
    ps -T -p "$pid" -o tid=,comm=,wchan= \
      | awk -v pid="$pid" '$1 != pid && $2 == "mainboard" && $3 ~ /hrtimer_nanosleep/ {print $1}'
  )
  [[ ${#candidates[@]} -gt 0 ]] || return 1
  printf 'tid,switches_before,switches_after,switch_delta,target_delta\n' > "$output_file"
  for tid in "${candidates[@]}"; do
    [[ -r "/proc/$pid/task/$tid/schedstat" ]] || continue
    read -r _ _ before < "/proc/$pid/task/$tid/schedstat"
    switches_before["$tid"]="$before"
  done
  sleep 0.4
  for tid in "${candidates[@]}"; do
    [[ -n "${switches_before[$tid]:-}" && -r "/proc/$pid/task/$tid/schedstat" ]] || continue
    read -r _ _ after < "/proc/$pid/task/$tid/schedstat"
    delta=$((after - switches_before[$tid]))
    diff=$((delta - 200)); ((diff < 0)) && diff=$((-diff))
    printf '%s,%s,%s,%s,%s\n' "$tid" "${switches_before[$tid]}" "$after" "$delta" 200 >> "$output_file"
    if ((diff < best_diff)); then best_diff="$diff"; best_tid="$tid"; fi
  done
  [[ -n "$best_tid" ]] || return 1
  printf '%s\n' "$best_tid"
}

clock_anchor() {
  local label="$1"
  python3 - "$label" "$OUTPUT_ROOT/clock_anchors.csv" <<'PY'
import csv
import os
import sys
import time
label, path = sys.argv[1:]
before = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
raw = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
after = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
row = {"label": label, "mono_mid_ns": (before + after) // 2,
       "mono_raw_ns": raw, "uncertainty_ns": (after - before + 1) // 2,
       "raw_minus_mono_ns": raw - ((before + after) // 2),
       "realtime_ns": time.time_ns()}
write_header = not os.path.exists(path) or os.path.getsize(path) == 0
with open(path, "a", newline="") as stream:
    writer = csv.DictWriter(stream, fieldnames=row.keys())
    if write_header:
        writer.writeheader()
    writer.writerow(row)
PY
}

append_completion_metadata() {
  local exit_code=$?
  local status="$CAPTURE_STATUS"
  [[ $exit_code -eq 0 && "$CAPTURE_STATUS" == "complete" ]] || status="failed"
  for module in "${MODULE_ARRAY[@]}"; do
    [[ -e "$OUTPUT_ROOT/$module/metadata.txt" ]] || continue
    {
      echo "capture_status=$status"
      echo "script_exit_code=$exit_code"
      echo "finished_at=$(date --iso-8601=seconds)"
    } >> "$OUTPUT_ROOT/$module/metadata.txt"
  done
  exit "$exit_code"
}
trap append_completion_metadata EXIT

declare -A MODULE_PID=()
declare -A MODULE_TIDS=()
declare -a CAPTURE_TID_ARRAY=()
for module in "${MODULE_ARRAY[@]}"; do
  case "$module" in
    control) pid="$(pid_for_module control "$CONTROL_PID")" ;;
    planning) pid="$(pid_for_module planning "$PLANNING_PID")" ;;
    prediction) pid="$(pid_for_module prediction "$PREDICTION_PID")" ;;
  esac
  MODULE_PID["$module"]="$pid"
  mkdir -p "$OUTPUT_ROOT/$module"
  thread_snapshot "$pid" "$OUTPUT_ROOT/$module/threads_before.txt"
  all_thread_ids "$pid" > "$OUTPUT_ROOT/$module/tids_before.txt"
  if [[ "$module" == "control" ]]; then
    control_worker_ids "$pid" > "$OUTPUT_ROOT/control/tids_workers.txt"
    mapfile -t worker_tids < "$OUTPUT_ROOT/control/tids_workers.txt"
    [[ ${#worker_tids[@]} -gt 0 ]] || fail "no Control workers detected"
    if [[ -n "$CONTROL_TIMER_TID" ]]; then
      timer_tid="$CONTROL_TIMER_TID"
      timer_detection="explicit_override"
    else
      timer_tid="$(control_timer_id "$pid" "$OUTPUT_ROOT/control/timer_candidates.csv")" \
        || fail "unable to identify Control TimingWheel; pass --control-timer-tid"
      timer_detection="schedstat_nearest_500hz_400ms"
    fi
    [[ -d "/proc/$pid/task/$timer_tid" ]] || fail "timer TID $timer_tid is invalid"
    printf '%s\n' "${worker_tids[@]}" "$timer_tid" | sort -nu > "$OUTPUT_ROOT/control/tids_capture.txt"
    MODULE_TIDS[control]="$(paste -sd, "$OUTPUT_ROOT/control/tids_capture.txt")"
    CONTROL_TIMER_TID="$timer_tid"
  else
    cp "$OUTPUT_ROOT/$module/tids_before.txt" "$OUTPUT_ROOT/$module/tids_capture.txt"
    MODULE_TIDS["$module"]="$(paste -sd, "$OUTPUT_ROOT/$module/tids_capture.txt")"
  fi
  # Control's exported analysis view remains worker + TimingWheel only, but
  # include every Control thread in the shared perf filter. A non-worker may
  # still hold a process-local lock or issue the wakeup that explains a tail.
  perf_filter_tids="$OUTPUT_ROOT/$module/tids_capture.txt"
  if [[ "$module" == "control" ]]; then
    perf_filter_tids="$OUTPUT_ROOT/control/tids_before.txt"
  fi
  while read -r tid; do CAPTURE_TID_ARRAY+=("$tid"); done < "$perf_filter_tids"
done

printf '%s\n' "${CAPTURE_TID_ARRAY[@]}" | sort -nu > "$OUTPUT_ROOT/tids_capture_all.txt"
mapfile -t CAPTURE_TID_ARRAY < "$OUTPUT_ROOT/tids_capture_all.txt"
CAPTURE_TIDS="$(paste -sd, "$OUTPUT_ROOT/tids_capture_all.txt")"
# Kernel tracepoint filters have a bounded expression length. A full PNC
# snapshot can exceed it, so register disjoint TID chunks as separate event
# selectors while keeping one shared perf.data and one capture window.
FILTER_CHUNK_SIZE=20
declare -a PERF_EVENT_ARGS=()
append_filtered_event() {
  local event="$1"
  local filter_kind="$2"
  local filter=""
  local chunk_count=0
  local tid term
  for tid in "${CAPTURE_TID_ARRAY[@]}"; do
    if [[ "$filter_kind" == "switch" ]]; then
      term="prev_pid == $tid || next_pid == $tid"
    else
      term="pid == $tid"
    fi
    filter+="${filter:+ || }$term"
    chunk_count=$((chunk_count + 1))
    if ((chunk_count == FILTER_CHUNK_SIZE)); then
      PERF_EVENT_ARGS+=(-e "$event" --filter "$filter")
      filter=""
      chunk_count=0
    fi
  done
  if [[ -n "$filter" ]]; then
    PERF_EVENT_ARGS+=(-e "$event" --filter "$filter")
  fi
}
append_filtered_event sched:sched_switch switch
append_filtered_event sched:sched_wakeup pid
append_filtered_event sched:sched_wakeup_new pid
append_filtered_event sched:sched_migrate_task pid

{
  echo "created_at=$(date --iso-8601=seconds)"
  echo "modules=$MODULES"
  echo "duration_s=$DURATION_S"
  echo "trace_dir=$TRACE_DIR"
  echo "capture_mode=shared_window_mutually_exclusive"
  echo "filter_chunk_size=$FILTER_CHUNK_SIZE"
  echo "capture_tid_count=${#CAPTURE_TID_ARRAY[@]}"
  echo "capture_tids=$CAPTURE_TIDS"
} > "$OUTPUT_ROOT/capture_manifest.txt"

for module in "${MODULE_ARRAY[@]}"; do
  metadata="$OUTPUT_ROOT/$module/metadata.txt"
  {
    echo "capture_format_version=$([[ "$module" == control ]] && echo 3 || echo 1)"
    echo "module=$module"
    echo "duration_s=$DURATION_S"
    echo "target_pid=${MODULE_PID[$module]}"
    echo "apollo_trace_dir=$TRACE_DIR"
    echo "perf_clock=CLOCK_MONOTONIC_RAW"
    echo "apollo_trace_clock=CLOCK_MONOTONIC_RAW"
    echo "record_scope=shared_pnc_window"
    echo "module_capture_tids=${MODULE_TIDS[$module]}"
    echo "all_capture_tids=$CAPTURE_TIDS"
    echo "record_events=sched_switch,sched_wakeup,sched_wakeup_new,sched_migrate_task"
    if [[ "$module" == control ]]; then
      echo "control_pid=${MODULE_PID[control]}"
      echo "worker_count=$(wc -l < "$OUTPUT_ROOT/control/tids_workers.txt")"
      echo "worker_tids=$(paste -sd, "$OUTPUT_ROOT/control/tids_workers.txt")"
      echo "timer_tid=$CONTROL_TIMER_TID"
      echo "control_timer_trace=required"
      echo "timer_detection=$timer_detection"
    fi
  } > "$metadata"
done

echo "Shared PNC capture: $DURATION_S s; modules=$MODULES; tids=${#CAPTURE_TID_ARRAY[@]}"
echo "Checking sudo access for kernel scheduler events..."
sudo -v
clock_anchor before
CAPTURE_STATUS="recording"
sudo perf record -a --clockid CLOCK_MONOTONIC_RAW --no-buildid \
  "${PERF_EVENT_ARGS[@]}" \
  -o "$OUTPUT_ROOT/perf_sched.data" -- sleep "$DURATION_S"
clock_anchor after
sudo chown "$(id -u):$(id -g)" "$OUTPUT_ROOT/perf_sched.data"
CAPTURE_STATUS="recorded"

for module in "${MODULE_ARRAY[@]}"; do
  pid="${MODULE_PID[$module]}"
  if [[ -d "/proc/$pid/task" ]]; then
    thread_snapshot "$pid" "$OUTPUT_ROOT/$module/threads_after.txt"
    all_thread_ids "$pid" > "$OUTPUT_ROOT/$module/tids_after.txt"
  else
    echo "PID $pid exited during capture" > "$OUTPUT_ROOT/$module/threads_after.txt"
    : > "$OUTPUT_ROOT/$module/tids_after.txt"
  fi
  if ! cmp -s "$OUTPUT_ROOT/$module/tids_before.txt" "$OUTPUT_ROOT/$module/tids_after.txt"; then
    echo "thread_set_changed=true" >> "$OUTPUT_ROOT/$module/metadata.txt"
    echo "WARNING: $module thread set changed; inspect tids_before/after.txt" >&2
  else
    echo "thread_set_changed=false" >> "$OUTPUT_ROOT/$module/metadata.txt"
  fi
  ln -sfn ../perf_sched.data "$OUTPUT_ROOT/$module/perf_sched.data"
  ln -sfn ../clock_anchors.csv "$OUTPUT_ROOT/$module/clock_anchors.csv"
  if [[ "$module" == control ]]; then
    perf sched timehist -i "$OUTPUT_ROOT/perf_sched.data" -t "${MODULE_TIDS[$module]}" -w -V --state \
      > "$OUTPUT_ROOT/control/control_timehist.txt"
  else
    perf sched timehist -i "$OUTPUT_ROOT/perf_sched.data" -t "${MODULE_TIDS[$module]}" -w -V --state \
      > "$OUTPUT_ROOT/$module/module_timehist.txt"
  fi
done
CAPTURE_STATUS="complete"
echo "Capture complete: $OUTPUT_ROOT"
