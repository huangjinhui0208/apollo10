#!/usr/bin/env bash
# Collect a bounded Apollo application trace and an overlapping Nsight
# TimingWheel scheduler trace without including SQLite export in the app run.

set -euo pipefail

DURATION_S=15
PRE_ROLL_S=5
RUN_ID=""
SCB_ROOT="/media/ssd/apollo10/data/scb_data"
NSYS_ROOT="/media/ssd/apollo10/data/control_timer_nsys"
COLLECTOR_PID=""
TRACE_STARTED=0
TARGET_PERF=1

usage() {
  cat <<'EOF'
Usage:
  tools/trace_analyzer/scripts/collect_control_linked.sh [options]

Options:
  --duration SEC       Nsight capture duration (default: 15)
  --pre-roll SEC       Apollo trace lead-in before Nsight (default: 5)
  --run-id ID          Shared run id (default: YYYYMMDDHHMMSS)
  --scb-root DIR       Host SCB root
  --nsys-root DIR      Host Nsight root
  --no-target-perf     Disable TimingWheel state/wakeup/syscall/schedstats data
  -h, --help           Show this help

Run this script on the host, not inside the Apollo container. The host SCB
root is the bind source for /apollo/data/scb_data inside the container.
EOF
}

fail() {
  echo "ERROR: $*" >&2
  exit 1
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --duration) DURATION_S="$2"; shift 2 ;;
    --pre-roll) PRE_ROLL_S="$2"; shift 2 ;;
    --run-id) RUN_ID="$2"; shift 2 ;;
    --scb-root) SCB_ROOT="$2"; shift 2 ;;
    --nsys-root) NSYS_ROOT="$2"; shift 2 ;;
    --no-target-perf) TARGET_PERF=0; shift ;;
    -h|--help) usage; exit 0 ;;
    *) fail "unknown option: $1" ;;
  esac
done

[[ "$DURATION_S" =~ ^[1-9][0-9]*$ ]] || fail "duration must be positive"
[[ "$PRE_ROLL_S" =~ ^[0-9]+$ ]] || fail "pre-roll must be non-negative"
[[ -n "$RUN_ID" ]] || RUN_ID="$(date +%Y%m%d%H%M%S)"
[[ "$RUN_ID" =~ ^[0-9]{14}$ ]] || fail "run id must be 14 digits"

for command_name in flock readlink sleep; do
  command -v "$command_name" >/dev/null 2>&1 \
    || fail "required command not found: $command_name"
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
NSYS_COLLECTOR="$SCRIPT_DIR/collect_control_nsys.sh"
[[ -x "$NSYS_COLLECTOR" ]] || fail "collector is not executable: $NSYS_COLLECTOR"
[[ -d "$SCB_ROOT" ]] || fail "SCB root not found: $SCB_ROOT"
if [[ "$TARGET_PERF" == "1" ]]; then
  command -v sudo >/dev/null 2>&1 || fail "sudo is required for target perf"
  # Authenticate before the application trace starts.  The collector itself
  # runs in the background and must never block on a password prompt.
  sudo -v || fail "sudo authentication failed"
fi

exec 9>/tmp/apollo_control_linked_capture.lock
flock -n 9 || fail "another linked Control capture is running"

TRIGGER_FILE="$SCB_ROOT/.collect_active"
SCB_RUN_DIR="$SCB_ROOT/$RUN_ID"
TRACE_DIR="$SCB_RUN_DIR/trace"
NSYS_DIR="$NSYS_ROOT/$RUN_ID"

if [[ -s "$TRIGGER_FILE" ]]; then
  active_run="$(head -n 1 "$TRIGGER_FILE" || true)"
  fail "Apollo trace is already active: ${active_run:-unknown}"
fi
[[ ! -e "$SCB_RUN_DIR" ]] || fail "SCB run already exists: $SCB_RUN_DIR"
[[ ! -e "$NSYS_DIR" ]] || fail "Nsight run already exists: $NSYS_DIR"

stop_application_trace() {
  if [[ "$TRACE_STARTED" == "1" && -f "$TRIGGER_FILE" ]]; then
    current_run="$(head -n 1 "$TRIGGER_FILE" 2>/dev/null || true)"
    if [[ "$current_run" == "$RUN_ID" ]]; then
      : > "$TRIGGER_FILE"
    fi
    TRACE_STARTED=0
  fi
}

cleanup() {
  local exit_code=$?
  trap - EXIT INT TERM
  stop_application_trace
  if [[ -n "$COLLECTOR_PID" ]]; then
    wait "$COLLECTOR_PID" 2>/dev/null || true
  fi
  exit "$exit_code"
}
trap cleanup EXIT INT TERM

printf '%s\n' "$RUN_ID" > "$TRIGGER_FILE"
TRACE_STARTED=1

control_event_ready=0
for ((attempt = 0; attempt < 100; ++attempt)); do
  shopt -s nullglob
  control_files=("$TRACE_DIR"/events/control.*.csv)
  shopt -u nullglob
  if [[ ${#control_files[@]} -eq 1 ]]; then
    control_event_ready=1
    break
  fi
  [[ ${#control_files[@]} -le 1 ]] \
    || fail "expected one Control event file under $TRACE_DIR/events"
  sleep 0.1
done
[[ "$control_event_ready" == "1" ]] \
  || fail "Control trace did not become active: $TRACE_DIR"

echo "Run ID: $RUN_ID"
echo "Apollo trace: $TRACE_DIR"
echo "Nsight output: $NSYS_DIR"
echo "Pre-roll: $PRE_ROLL_S s; scheduler capture: $DURATION_S s"
echo "Target TimingWheel state/wakeup/syscalls + scheduler stats: $TARGET_PERF"

sleep "$PRE_ROLL_S"
collector_args=(
  --duration "$DURATION_S"
  --output-root "$NSYS_DIR"
)
if [[ "$TARGET_PERF" == "1" ]]; then
  collector_args+=(--target-perf)
fi
"$NSYS_COLLECTOR" "${collector_args[@]}" &
COLLECTOR_PID=$!

while kill -0 "$COLLECTOR_PID" 2>/dev/null; do
  [[ -f "$NSYS_DIR/capture_complete" ]] && break
  sleep 0.1
done

if [[ ! -f "$NSYS_DIR/capture_complete" ]]; then
  stop_application_trace
  wait "$COLLECTOR_PID"
  fail "Nsight collector exited before capture_complete"
fi

# Stop the application trace before Nsight expands the report into SQLite.
stop_application_trace
sleep 2

wait "$COLLECTOR_PID"
COLLECTOR_PID=""

health_count=0
if [[ -d "$TRACE_DIR/trace_health" ]]; then
  shopt -s nullglob
  health_files=("$TRACE_DIR"/trace_health/*.csv)
  shopt -u nullglob
  health_count=${#health_files[@]}
fi
[[ "$health_count" -gt 0 ]] \
  || fail "Apollo trace health summaries were not written: $TRACE_DIR"

TRACE_STARTED=0
trap - EXIT INT TERM

echo "Linked capture complete"
echo "RUN_ID=$RUN_ID"
echo "SCB_TRACE_DIR=$TRACE_DIR"
echo "NSYS_DIR=$NSYS_DIR"
echo "Next (on the host, whose Python environment contains pandas):"
echo "  python3 tools/trace_analyzer/main.py $TRACE_DIR --debug --plot-modules control --period-ms control=10"
echo "  python3 tools/trace_analyzer/scripts/analyze_control_linked_run.py --trace-dir $TRACE_DIR --nsys-dir $NSYS_DIR"
echo "  python3 tools/trace_analyzer/scripts/analyze_control_futex_waker.py --trace-dir $TRACE_DIR --nsys-dir $NSYS_DIR"
echo "  python3 tools/trace_analyzer/scripts/analyze_control_runnable_delay.py --trace-dir $TRACE_DIR --nsys-dir $NSYS_DIR"
