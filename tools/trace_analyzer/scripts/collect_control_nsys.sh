#!/usr/bin/env bash
# Capture a low-overhead, system-wide scheduler timeline for Control TimingWheel.

set -euo pipefail

DURATION_S=5
OUTPUT_ROOT=""
CONTROL_PID=""
TIMER_TID=""
CAPTURE_STATUS="initializing"
PROFILE_PID=""
SAMPLER_PID=""
TARGET_PERF=0
PERF_PID=""
SCHEDSTATS_PATH="/proc/sys/kernel/sched_schedstats"
SCHEDSTATS_PREVIOUS=""
SCHEDSTATS_CHANGED=0

usage() {
  cat <<'EOF'
Usage:
  tools/trace_analyzer/scripts/collect_control_nsys.sh [options]

Options:
  --duration SEC       Capture duration (default: 5)
  --output-root DIR    Output directory
  --pid PID            Control PID (default: auto-detect live Control mainboard)
  --timer-tid TID      TimingWheel TID (default: auto-detect near 500 Hz)
  --target-perf        Also record target state/wakeup/syscalls plus scheduler stats
  -h, --help            Show this help

The collector records system-wide CPU context switches with CPU sampling and
CUDA tracing disabled. A tiny helper emits one NVTX clock-sync marker every
250 ms; each marker is paired with CLOCK_MONOTONIC_RAW in
clock_sync_samples.jsonl so Apollo events can be aligned directly to the
Nsight report clock. Legacy realtime/raw anchors are retained only as fallback.
EOF
}

fail() {
  echo "ERROR: $*" >&2
  exit 1
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --duration) DURATION_S="$2"; shift 2 ;;
    --output-root) OUTPUT_ROOT="$2"; shift 2 ;;
    --pid) CONTROL_PID="$2"; shift 2 ;;
    --timer-tid) TIMER_TID="$2"; shift 2 ;;
    --target-perf) TARGET_PERF=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) fail "unknown option: $1" ;;
  esac
done

[[ "$DURATION_S" =~ ^[1-9][0-9]*$ ]] || fail "duration must be positive"
for command_name in nsys python3 pgrep ps awk sort readlink flock; do
  command -v "$command_name" >/dev/null 2>&1 \
    || fail "required command not found: $command_name"
done

exec 9>/tmp/apollo_control_nsys.lock
flock -n 9 || fail "another Control Nsight capture is running"

is_live_pid() {
  local pid="$1" state
  [[ -r "/proc/$pid/stat" ]] || return 1
  state="$(ps -o stat= -p "$pid" | awk '{print substr($1, 1, 1)}')"
  [[ -n "$state" && "$state" != "Z" ]]
}

if [[ -z "$CONTROL_PID" ]]; then
  while read -r candidate; do
    if [[ -n "$candidate" ]] && is_live_pid "$candidate"; then
      CONTROL_PID="$candidate"
      break
    fi
  done < <(
    {
      pgrep -x control || true
      pgrep -f 'mainboard.*control_component/dag/control.dag' || true
      pgrep -f 'mainboard.*control.dag' || true
    } | sort -nu
  )
fi
[[ "$CONTROL_PID" =~ ^[1-9][0-9]*$ ]] || fail "live Control process not found"
is_live_pid "$CONTROL_PID" || fail "Control PID is not running: $CONTROL_PID"

detect_timer_tid() {
  local tid before after delta diff best_tid="" best_diff=2147483647
  local -a candidates=()
  declare -A switches_before=()
  mapfile -t candidates < <(
    ps -T -p "$CONTROL_PID" -o tid=,comm=,wchan= \
      | awk -v pid="$CONTROL_PID" \
          '$1 != pid && $2 == "mainboard" && $3 ~ /hrtimer_nanosleep/ {print $1}'
  )
  [[ ${#candidates[@]} -gt 0 ]] || return 1
  for tid in "${candidates[@]}"; do
    [[ -r "/proc/$CONTROL_PID/task/$tid/schedstat" ]] || continue
    read -r _ _ before < "/proc/$CONTROL_PID/task/$tid/schedstat"
    switches_before["$tid"]="$before"
  done
  sleep 0.4
  for tid in "${candidates[@]}"; do
    [[ -n "${switches_before[$tid]:-}" ]] || continue
    [[ -r "/proc/$CONTROL_PID/task/$tid/schedstat" ]] || continue
    read -r _ _ after < "/proc/$CONTROL_PID/task/$tid/schedstat"
    delta=$((after - switches_before[$tid]))
    diff=$((delta - 200)); ((diff < 0)) && diff=$((-diff))
    if ((diff < best_diff)); then
      best_diff="$diff"
      best_tid="$tid"
    fi
  done
  [[ -n "$best_tid" ]] || return 1
  printf '%s\n' "$best_tid"
}

if [[ -z "$TIMER_TID" ]]; then
  TIMER_TID="$(detect_timer_tid)" \
    || fail "unable to identify TimingWheel; pass --timer-tid"
fi
[[ "$TIMER_TID" =~ ^[1-9][0-9]*$ ]] || fail "invalid timer TID"
[[ -d "/proc/$CONTROL_PID/task/$TIMER_TID" ]] \
  || fail "TID $TIMER_TID does not belong to PID $CONTROL_PID"

if [[ -z "$OUTPUT_ROOT" ]]; then
  OUTPUT_ROOT="/media/ssd/apollo10/data/control_timer_nsys/$(date +%Y%m%d%H%M%S)"
fi
mkdir -p "$OUTPUT_ROOT"
OUTPUT_ROOT="$(readlink -f "$OUTPUT_ROOT")"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[[ -r "$SCRIPT_DIR/control_nsys_clock_sync.py" ]] \
  || fail "clock sync helper not found: $SCRIPT_DIR/control_nsys_clock_sync.py"
[[ -r "$SCRIPT_DIR/collect_scheduler_static_snapshot.py" ]] \
  || fail "scheduler snapshot helper not found"
python3 -c 'import ctypes; ctypes.CDLL("libnvToolsExt.so.1")' \
  || fail "libnvToolsExt.so.1 is not available"
MANIFEST="$OUTPUT_ROOT/capture_manifest.txt"
PERF_BIN="$(command -v perf || true)"
if [[ "$TARGET_PERF" == "1" ]]; then
  [[ -n "$PERF_BIN" ]] || fail "perf is required for --target-perf"
  command -v sudo >/dev/null 2>&1 || fail "sudo is required for --target-perf"
  sudo -n true 2>/dev/null \
    || fail "sudo credential is not cached; run sudo -v before collection"
  [[ -r "$SCRIPT_DIR/analyze_control_timer_state.py" ]] \
    || fail "target perf analyzer not found"
  [[ -r "$SCHEDSTATS_PATH" ]] \
    || fail "kernel schedstats switch is unavailable: $SCHEDSTATS_PATH"
fi

restore_schedstats() {
  if [[ "$SCHEDSTATS_CHANGED" == "1" ]]; then
    printf '%s\n' "$SCHEDSTATS_PREVIOUS" \
      | sudo -n tee "$SCHEDSTATS_PATH" >/dev/null || true
    SCHEDSTATS_CHANGED=0
  fi
}

finish() {
  local exit_code=$?
  local status="$CAPTURE_STATUS"
  trap - EXIT INT TERM
  if [[ -n "$PROFILE_PID" ]]; then
    kill "$PROFILE_PID" 2>/dev/null || true
    wait "$PROFILE_PID" 2>/dev/null || true
  fi
  if [[ -n "$SAMPLER_PID" ]]; then
    kill "$SAMPLER_PID" 2>/dev/null || true
    wait "$SAMPLER_PID" 2>/dev/null || true
  fi
  if [[ -n "$PERF_PID" ]]; then
    sudo -n kill "$PERF_PID" 2>/dev/null || true
    wait "$PERF_PID" 2>/dev/null || true
  fi
  restore_schedstats
  [[ $exit_code -eq 0 && "$status" == "complete" ]] || status="failed"
  {
    echo "capture_status=$status"
    echo "script_exit_code=$exit_code"
    echo "finished_at=$(date --iso-8601=seconds)"
  } >> "$MANIFEST" 2>/dev/null || true
  exit "$exit_code"
}
trap finish EXIT

{
  echo "collector=control_timer_nsys_context_switch_v3_static_sched"
  echo "created_at=$(date --iso-8601=seconds)"
  echo "control_pid=$CONTROL_PID"
  echo "timer_tid=$TIMER_TID"
  echo "duration_s=$DURATION_S"
  echo "clock=CLOCK_MONOTONIC_RAW"
  echo "clock_sync=NVTX_APOLLO_CLOCK_SYNC_250ms"
  echo "target_perf=$TARGET_PERF"
  echo "scheduler_stats=$TARGET_PERF"
  echo "futex_syscalls=$([[ \"$TARGET_PERF\" == \"1\" ]] && echo system_wide_nr_98 || echo disabled)"
  echo "scheduler_static_snapshot=post_capture"
  echo "nsys_version=$(nsys --version | head -1)"
} > "$MANIFEST"

capture_clock_anchor() {
  local output_path="$1"
  python3 - "$output_path" <<'PY'
import json
import sys
import time

best = None
for _ in range(64):
    before = time.time_ns()
    monotonic = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    raw = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
    after = time.time_ns()
    sample = (after - before, (before + after) // 2, monotonic, raw)
    if best is None or sample[0] < best[0]:
        best = sample

with open(sys.argv[1], "w", encoding="utf-8") as stream:
    json.dump({
        "sample_span_ns": best[0],
        "realtime_ns": best[1],
        "monotonic_ns": best[2],
        "monotonic_raw_ns": best[3],
    }, stream, indent=2)
    stream.write("\n")
PY
}

capture_clock_series() {
  local output_path="$1" duration_s="$2"
  python3 - "$output_path" "$duration_s" <<'PY'
import json
import sys
import time

output_path = sys.argv[1]
duration_s = float(sys.argv[2])
deadline = time.monotonic() + duration_s
with open(output_path, "w", encoding="utf-8", buffering=1) as stream:
    while True:
        best = None
        for _ in range(16):
            before = time.time_ns()
            monotonic = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            raw = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
            after = time.time_ns()
            sample = (after - before, (before + after) // 2, monotonic, raw)
            if best is None or sample[0] < best[0]:
                best = sample
        stream.write(json.dumps({
            "sample_span_ns": best[0],
            "realtime_ns": best[1],
            "monotonic_ns": best[2],
            "monotonic_raw_ns": best[3],
        }) + "\n")
        if time.monotonic() >= deadline:
            break
        time.sleep(0.25)
PY
}

ps -T -p "$CONTROL_PID" -o pid,tid,psr,stat,comm,wchan:32 \
  > "$OUTPUT_ROOT/threads_before.txt"
cp "/proc/$CONTROL_PID/task/$TIMER_TID/status" \
  "$OUTPUT_ROOT/timer_status_before.txt"
cp "/proc/$CONTROL_PID/task/$TIMER_TID/sched" \
  "$OUTPUT_ROOT/timer_sched_before.txt"
capture_clock_anchor "$OUTPUT_ROOT/clock_before.json"

echo "Control PID: $CONTROL_PID"
echo "TimingWheel TID: $TIMER_TID"
echo "Duration: $DURATION_S s"
echo "Output: $OUTPUT_ROOT"

CAPTURE_STATUS="recording"
capture_clock_series "$OUTPUT_ROOT/clock_samples.jsonl" "$((DURATION_S + 4))" &
SAMPLER_PID=$!
if [[ "$TARGET_PERF" == "1" ]]; then
  SCHEDSTATS_PREVIOUS="$(cat "$SCHEDSTATS_PATH")"
  [[ "$SCHEDSTATS_PREVIOUS" =~ ^[01]$ ]] \
    || fail "unexpected schedstats value: $SCHEDSTATS_PREVIOUS"
  if [[ "$SCHEDSTATS_PREVIOUS" != "1" ]]; then
    printf '1\n' | sudo -n tee "$SCHEDSTATS_PATH" >/dev/null
    SCHEDSTATS_CHANGED=1
  fi
  [[ "$(cat "$SCHEDSTATS_PATH")" == "1" ]] \
    || fail "failed to enable kernel schedstats"
  {
    echo "schedstats_previous=$SCHEDSTATS_PREVIOUS"
    echo "schedstats_enabled=1"
  } >> "$MANIFEST"
  sudo -n "$PERF_BIN" record \
    --clockid monotonic_raw \
    -a \
    -o "$OUTPUT_ROOT/timer_state.data" \
    -e sched:sched_switch \
      --filter "prev_pid == $TIMER_TID || next_pid == $TIMER_TID" \
    -e sched:sched_waking --filter "pid == $TIMER_TID" \
    -e sched:sched_wakeup --filter "pid == $TIMER_TID" \
    -e sched:sched_migrate_task --filter "pid == $TIMER_TID" \
    -e sched:sched_stat_wait --filter "pid == $TIMER_TID" \
    -e sched:sched_stat_runtime \
    -e raw_syscalls:sys_enter \
      --filter "common_pid == $TIMER_TID || id == 98" \
    -e raw_syscalls:sys_exit \
      --filter "common_pid == $TIMER_TID || id == 98" \
    -- sleep "$DURATION_S" \
    >"$OUTPUT_ROOT/timer_state_perf.log" 2>&1 &
  PERF_PID=$!
fi
(
  set -o pipefail
  nsys profile \
    --duration="$DURATION_S" \
    --sample=none \
    --cpuctxsw=system-wide \
    --trace=nvtx \
    --stats=false \
    --force-overwrite=true \
    --output="$OUTPUT_ROOT/context_switch_only" \
    python3 "$SCRIPT_DIR/control_nsys_clock_sync.py" \
      --output "$OUTPUT_ROOT/clock_sync_samples.jsonl" \
      --duration "$((DURATION_S + 1))" \
      --interval-ms 250 \
    2>&1 | tee "$OUTPUT_ROOT/nsys_profile.log"
) &
PROFILE_PID=$!

# nsys may spend minutes finalizing the report after the requested capture
# duration. Stop the linked application trace near the actual capture window,
# not when nsys finally returns. Two seconds cover profiler startup/stop jitter.
window_wait_s=$((DURATION_S + 2))
for ((tenths = 0; tenths < window_wait_s * 10; ++tenths)); do
  if ! kill -0 "$PROFILE_PID" 2>/dev/null; then
    break
  fi
  sleep 0.1
done
capture_clock_anchor "$OUTPUT_ROOT/clock_capture_end.json"
touch "$OUTPUT_ROOT/capture_complete"

# The linked wrapper stops the Apollo trace as soon as capture_complete
# appears.  Keep the one-time /proc scan outside both measured windows so the
# snapshot cannot manufacture a Control tail inside the evidence interval.
sleep 0.5
python3 "$SCRIPT_DIR/collect_scheduler_static_snapshot.py" \
  --control-pid "$CONTROL_PID" \
  --timer-tid "$TIMER_TID" \
  --capture-phase post_capture \
  --output "$OUTPUT_ROOT/scheduler_static_snapshot.json" \
  > "$OUTPUT_ROOT/scheduler_static_snapshot.log"

wait "$PROFILE_PID"
PROFILE_PID=""
wait "$SAMPLER_PID"
SAMPLER_PID=""
if [[ -n "$PERF_PID" ]]; then
  wait "$PERF_PID"
  PERF_PID=""
  restore_schedstats
  sudo -n chown "$(id -u):$(id -g)" "$OUTPUT_ROOT/timer_state.data"
  python3 "$SCRIPT_DIR/analyze_control_timer_state.py" \
    --perf-data "$OUTPUT_ROOT/timer_state.data" \
    --timer-tid "$TIMER_TID" \
    --perf "$PERF_BIN" \
    --output-dir "$OUTPUT_ROOT"
fi
capture_clock_anchor "$OUTPUT_ROOT/clock_after.json"
if [[ -d "/proc/$CONTROL_PID/task/$TIMER_TID" ]]; then
  cp "/proc/$CONTROL_PID/task/$TIMER_TID/sched" \
    "$OUTPUT_ROOT/timer_sched_after.txt"
fi

CAPTURE_STATUS="exporting"
nsys export \
  --type sqlite \
  --force-overwrite=true \
  --output="$OUTPUT_ROOT/context_switch_only.sqlite" \
  "$OUTPUT_ROOT/context_switch_only.nsys-rep"

CAPTURE_STATUS="validating"
python3 "$SCRIPT_DIR/analyze_control_nsys.py" \
  --sqlite "$OUTPUT_ROOT/context_switch_only.sqlite" \
  --control-pid "$CONTROL_PID" \
  --timer-tid "$TIMER_TID" \
  --clock-before "$OUTPUT_ROOT/clock_before.json" \
  --clock-after "$OUTPUT_ROOT/clock_after.json" \
  --clock-samples "$OUTPUT_ROOT/clock_samples.jsonl" \
  --clock-sync-samples "$OUTPUT_ROOT/clock_sync_samples.jsonl" \
  --sched-snapshot "$OUTPUT_ROOT/scheduler_static_snapshot.json" \
  --expected-duration "$DURATION_S" \
  --output "$OUTPUT_ROOT/nsys_quality.json"

CAPTURE_STATUS="complete"
echo "Nsight quality capture complete: $OUTPUT_ROOT"
echo "Quality summary: $OUTPUT_ROOT/nsys_quality.json"
