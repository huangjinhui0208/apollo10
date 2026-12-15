#!/usr/bin/env bash
# Unified Orin/Apollo performance collection entry point.
#
# Typical workflow:
#   sudo bash tools/perf/orin_monitor.sh start run_001 --frequency 1
#   sudo bash tools/perf/orin_monitor.sh stop
#   bash tools/perf/orin_monitor.sh analyze run_001

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SAMPLER="${SCRIPT_DIR}/orin_resource_sampler.py"
ANALYZER="${SCRIPT_DIR}/analyze_orin_monitor.py"
DEFAULT_OUTPUT_ROOT="${ORIN_PERF_ROOT:-/apollo/data/orin_perf}"

log() {
  echo "[orin_monitor] $*"
}

die() {
  echo "[orin_monitor] ERROR: $*" >&2
  exit 1
}

usage() {
  cat <<'EOF'
Usage:
  orin_monitor.sh start <run_id> [options]
  orin_monitor.sh stop [run_id] [--output-root PATH]
  orin_monitor.sh status [--output-root PATH]
  orin_monitor.sh analyze <run_id> [analyzer options]

Start options:
  --frequency HZ          Sampling frequency, default: 1 Hz
  --interval-ms MS        Sampling interval; overrides --frequency
  --perf-mode MODE        off | stat | record, default: stat
  --perf-events LIST      Comma-separated perf stat events
  --record-frequency HZ   perf record frequency, default: 49 Hz
  --call-graph MODE       fp | dwarf | lbr, default: fp
  --pss-interval SEC      PSS/nvmap sampling interval, default: 10 s
  --flush-interval SEC    Buffered output flush interval, default: 5 s
  --cyber-dump-dir PATH   Cyber bvar dump directory, default: /apollo/dumps
  --process-scope MODE    auto | cgroup | regex, default: auto
  --process-regex REGEX   Process filter used outside an Apollo container
  --output-root PATH      Run root, default: /apollo/data/orin_perf

Analyze options are forwarded to analyze_orin_monitor.py:
  --start-s SEC --end-s SEC --saturation-pct PCT --no-plots

Examples:
  sudo bash tools/perf/orin_monitor.sh start urban_01 --frequency 1
  sudo bash tools/perf/orin_monitor.sh stop
  bash tools/perf/orin_monitor.sh analyze urban_01

  # Explicit high-overhead diagnostic mode:
  sudo bash tools/perf/orin_monitor.sh start hotspot_01 \
    --perf-mode record --record-frequency 49 --call-graph fp
EOF
}

validate_run_id() {
  local run_id="$1"
  [[ "$run_id" =~ ^[A-Za-z0-9._-]+$ ]] ||
    die "run_id may contain only letters, numbers, dot, underscore and dash"
}

active_pid_file() {
  local output_root="$1"
  echo "${output_root}/.active_pid"
}

active_run_file() {
  local output_root="$1"
  echo "${output_root}/.active_run"
}

pid_is_running() {
  local pid="$1"
  [[ "$pid" =~ ^[0-9]+$ ]] && kill -0 "$pid" 2>/dev/null
}

pid_is_sampler() {
  local pid="$1"
  local expected_run_dir="$2"
  local cmdline
  [[ -r "/proc/${pid}/cmdline" ]] || return 1
  cmdline="$(tr '\0' ' ' < "/proc/${pid}/cmdline")"
  [[ "$cmdline" == *"orin_resource_sampler.py"* ]] || return 1
  [[ "$cmdline" == *"$expected_run_dir"* ]] || return 1
}

frequency_to_interval_ms() {
  local frequency="$1"
  awk -v hz="$frequency" '
    BEGIN {
      if (hz <= 0) {
        exit 1
      }
      value = 1000.0 / hz
      if (value < 100) {
        value = 100
      }
      printf "%.0f", value
    }
  ' || die "invalid sampling frequency: ${frequency}"
}

wait_until_ready() {
  local pid="$1"
  local run_dir="$2"
  local i
  for i in $(seq 1 100); do
    if [[ -f "${run_dir}/ready" ]]; then
      return 0
    fi
    if ! pid_is_running "$pid"; then
      return 1
    fi
    sleep 0.1
  done
  return 1
}

cmd_start() {
  [[ $# -ge 1 ]] || die "start requires a run_id"
  local run_id="$1"
  shift
  validate_run_id "$run_id"

  local output_root="$DEFAULT_OUTPUT_ROOT"
  local frequency="1"
  local interval_ms=""
  local perf_mode="stat"
  local perf_events=""
  local record_frequency="49"
  local call_graph="fp"
  local pss_interval="10"
  local flush_interval="5"
  local cyber_dump_dir="${APOLLO_ENV_WORKROOT:-/apollo}/dumps"
  local process_scope="auto"
  local process_regex=""

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --frequency)
        [[ $# -ge 2 ]] || die "--frequency requires a value"
        frequency="$2"
        shift 2
        ;;
      --interval-ms)
        [[ $# -ge 2 ]] || die "--interval-ms requires a value"
        interval_ms="$2"
        shift 2
        ;;
      --perf-mode)
        [[ $# -ge 2 ]] || die "--perf-mode requires a value"
        perf_mode="$2"
        shift 2
        ;;
      --perf-events)
        [[ $# -ge 2 ]] || die "--perf-events requires a value"
        perf_events="$2"
        shift 2
        ;;
      --record-frequency)
        [[ $# -ge 2 ]] || die "--record-frequency requires a value"
        record_frequency="$2"
        shift 2
        ;;
      --call-graph)
        [[ $# -ge 2 ]] || die "--call-graph requires a value"
        call_graph="$2"
        shift 2
        ;;
      --pss-interval)
        [[ $# -ge 2 ]] || die "--pss-interval requires a value"
        pss_interval="$2"
        shift 2
        ;;
      --flush-interval)
        [[ $# -ge 2 ]] || die "--flush-interval requires a value"
        flush_interval="$2"
        shift 2
        ;;
      --cyber-dump-dir)
        [[ $# -ge 2 ]] || die "--cyber-dump-dir requires a value"
        cyber_dump_dir="$2"
        shift 2
        ;;
      --process-scope)
        [[ $# -ge 2 ]] || die "--process-scope requires a value"
        process_scope="$2"
        shift 2
        ;;
      --process-regex)
        [[ $# -ge 2 ]] || die "--process-regex requires a value"
        process_regex="$2"
        shift 2
        ;;
      --output-root)
        [[ $# -ge 2 ]] || die "--output-root requires a value"
        output_root="$2"
        shift 2
        ;;
      -h|--help)
        usage
        exit 0
        ;;
      *)
        die "unknown start option: $1"
        ;;
    esac
  done

  case "$perf_mode" in
    off|stat|record) ;;
    *) die "--perf-mode must be off, stat or record" ;;
  esac
  case "$call_graph" in
    fp|dwarf|lbr) ;;
    *) die "--call-graph must be fp, dwarf or lbr" ;;
  esac
  case "$process_scope" in
    auto|cgroup|regex) ;;
    *) die "--process-scope must be auto, cgroup or regex" ;;
  esac

  if [[ -z "$interval_ms" ]]; then
    interval_ms="$(frequency_to_interval_ms "$frequency")"
  fi
  [[ "$interval_ms" =~ ^[0-9]+$ ]] || die "--interval-ms must be an integer"
  (( interval_ms >= 100 )) || die "--interval-ms must be at least 100"

  mkdir -p "$output_root"
  local active_pid_path
  local active_run_path
  active_pid_path="$(active_pid_file "$output_root")"
  active_run_path="$(active_run_file "$output_root")"
  if [[ -f "$active_pid_path" ]]; then
    local old_pid
    old_pid="$(tr -d '[:space:]' < "$active_pid_path")"
    if pid_is_running "$old_pid"; then
      local old_run="unknown"
      [[ -f "$active_run_path" ]] && old_run="$(tr -d '\r\n' < "$active_run_path")"
      die "collector already running: pid=${old_pid}, run=${old_run}"
    fi
    rm -f "$active_pid_path" "$active_run_path"
  fi

  local run_dir="${output_root}/${run_id}"
  if [[ -d "$run_dir" ]] && find "$run_dir" -mindepth 1 -maxdepth 1 -print -quit | grep -q .; then
    die "run directory is not empty: ${run_dir}"
  fi
  mkdir -p "$run_dir"
  if [[ -n "${SUDO_UID:-}" && -n "${SUDO_GID:-}" ]]; then
    chown "${SUDO_UID}:${SUDO_GID}" "$run_dir"
  fi

  local command=(
    python3 "$SAMPLER"
    --run-id "$run_id"
    --run-dir "$run_dir"
    --interval-ms "$interval_ms"
    --pss-interval-s "$pss_interval"
    --flush-interval-s "$flush_interval"
    --perf-mode "$perf_mode"
    --record-frequency "$record_frequency"
    --record-call-graph "$call_graph"
    --cyber-dump-dir "$cyber_dump_dir"
    --process-scope "$process_scope"
  )
  if [[ -n "$perf_events" ]]; then
    command+=(--perf-events "$perf_events")
  fi
  if [[ -n "$process_regex" ]]; then
    command+=(--process-regex "$process_regex")
  fi

  printf '%q ' "${command[@]}" > "${run_dir}/start_command.txt"
  echo >> "${run_dir}/start_command.txt"
  nohup "${command[@]}" > "${run_dir}/supervisor.log" 2>&1 &
  local pid=$!
  echo "$pid" > "$active_pid_path"
  echo "$run_id" > "$active_run_path"

  if ! wait_until_ready "$pid" "$run_dir"; then
    rm -f "$active_pid_path" "$active_run_path"
    echo "[orin_monitor] supervisor output:" >&2
    tail -n 40 "${run_dir}/supervisor.log" >&2 || true
    die "collector failed to become ready"
  fi

  log "started run=${run_id}"
  log "pid=${pid}"
  log "interval=${interval_ms} ms"
  log "perf_mode=${perf_mode}"
  log "output=${run_dir}"
}

parse_output_root_only() {
  local output_root="$DEFAULT_OUTPUT_ROOT"
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --output-root)
        [[ $# -ge 2 ]] || die "--output-root requires a value"
        output_root="$2"
        shift 2
        ;;
      *)
        die "unknown option: $1"
        ;;
    esac
  done
  echo "$output_root"
}

cmd_stop() {
  local requested_run=""
  if [[ $# -gt 0 && "$1" != --* ]]; then
    requested_run="$1"
    validate_run_id "$requested_run"
    shift
  fi
  local output_root
  output_root="$(parse_output_root_only "$@")"
  local active_pid_path
  local active_run_path
  active_pid_path="$(active_pid_file "$output_root")"
  active_run_path="$(active_run_file "$output_root")"
  [[ -f "$active_pid_path" ]] || die "no active collector under ${output_root}"

  local pid
  local run_id
  pid="$(tr -d '[:space:]' < "$active_pid_path")"
  run_id="$(tr -d '\r\n' < "$active_run_path" 2>/dev/null || true)"
  [[ -n "$run_id" ]] || die "active run metadata is missing"
  if [[ -n "$requested_run" && "$requested_run" != "$run_id" ]]; then
    die "active run is ${run_id}, not ${requested_run}"
  fi
  local run_dir="${output_root}/${run_id}"

  if ! pid_is_running "$pid"; then
    rm -f "$active_pid_path" "$active_run_path"
    die "collector pid ${pid} is no longer running; stale state removed"
  fi
  pid_is_sampler "$pid" "$run_dir" ||
    die "pid ${pid} does not match the expected collector; refusing to signal it"

  kill -TERM "$pid" ||
    die "failed to stop pid ${pid}; run stop with the same privileges as start"
  local i
  for i in $(seq 1 150); do
    if ! pid_is_running "$pid"; then
      break
    fi
    sleep 0.1
  done
  if pid_is_running "$pid"; then
    pid_is_sampler "$pid" "$run_dir" ||
      die "collector identity changed while stopping; refusing SIGKILL"
    kill -KILL "$pid" ||
      die "failed to force-stop pid ${pid}"
    log "collector required SIGKILL; the final buffered samples may be incomplete"
  fi
  rm -f "$active_pid_path" "$active_run_path"
  log "stopped run=${run_id}"
  log "output=${run_dir}"
  log "analyze with: bash tools/perf/orin_monitor.sh analyze ${run_id}"
}

cmd_status() {
  local output_root
  output_root="$(parse_output_root_only "$@")"
  local active_pid_path
  local active_run_path
  active_pid_path="$(active_pid_file "$output_root")"
  active_run_path="$(active_run_file "$output_root")"
  if [[ ! -f "$active_pid_path" ]]; then
    log "not running"
    return 1
  fi
  local pid
  local run_id
  pid="$(tr -d '[:space:]' < "$active_pid_path")"
  run_id="$(tr -d '\r\n' < "$active_run_path" 2>/dev/null || true)"
  if pid_is_running "$pid"; then
    log "running pid=${pid} run=${run_id} output=${output_root}/${run_id}"
    return 0
  fi
  log "stale state: pid=${pid} run=${run_id}"
  return 1
}

cmd_analyze() {
  [[ $# -ge 1 ]] || die "analyze requires a run_id"
  local run_id="$1"
  shift
  validate_run_id "$run_id"
  local output_root="$DEFAULT_OUTPUT_ROOT"
  local forwarded=()
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --output-root)
        [[ $# -ge 2 ]] || die "--output-root requires a value"
        output_root="$2"
        shift 2
        ;;
      *)
        forwarded+=("$1")
        shift
        ;;
    esac
  done
  local run_dir="${output_root}/${run_id}"
  [[ -d "$run_dir" ]] || die "run directory does not exist: ${run_dir}"
  python3 "$ANALYZER" "$run_dir" "${forwarded[@]}"
}

main() {
  local command="${1:-help}"
  if [[ $# -gt 0 ]]; then
    shift
  fi
  case "$command" in
    start) cmd_start "$@" ;;
    stop) cmd_stop "$@" ;;
    status) cmd_status "$@" ;;
    analyze) cmd_analyze "$@" ;;
    help|-h|--help) usage ;;
    *)
      usage
      die "unknown command: ${command}"
      ;;
  esac
}

main "$@"
