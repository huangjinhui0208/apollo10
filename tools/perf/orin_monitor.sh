#!/usr/bin/env bash
# Unified Orin/Apollo performance collection entry point.
#
# Typical workflow:
#   sudo bash tools/perf/orin_monitor.sh start run_001 --frequency 1 --perf-mode off
#   sudo bash tools/perf/orin_monitor.sh stop
#   bash tools/perf/orin_monitor.sh analyze run_001

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SAMPLER="${SCRIPT_DIR}/orin_resource_sampler.py"
ANALYZER="${SCRIPT_DIR}/analyze_orin_monitor.py"
NSYS_CONTAINER_RUNNER="${SCRIPT_DIR}/nsys_container_runner.sh"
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
  orin_monitor.sh nsys-start <run_id> [options]
  orin_monitor.sh nsys-stop <run_id> [--output-root PATH]
  orin_monitor.sh nsys-status <run_id> [--output-root PATH]
  orin_monitor.sh analyze <run_id> [analyzer options]

Start options:
  --frequency HZ          Sampling frequency, default: 1 Hz
  --interval-ms MS        Sampling interval; overrides --frequency
  --perf-mode MODE        off | stat | record, default: off
  --perf-events LIST      Comma-separated perf stat events
  --record-frequency HZ   perf record frequency, default: 49 Hz
  --call-graph MODE       fp | dwarf | lbr, default: fp
  --pss-interval SEC      PSS/nvmap sampling interval, default: 10 s
  --flush-interval SEC    Buffered output flush interval, default: 5 s
  --cyber-dump-dir PATH   Cyber bvar dump directory, default: /apollo/dumps
  --process-scope MODE    auto | cgroup | regex, default: auto
  --process-regex REGEX   Process filter used outside an Apollo container
  --container NAME_OR_ID  Docker container to isolate and collect cgroup totals
  --process-network MODE  off | auto; per-process rates via nethogs, default: off
  --output-root PATH      Run root, default: /apollo/data/orin_perf

Analyze options are forwarded to analyze_orin_monitor.py:
  --start-s SEC --end-s SEC --saturation-pct PCT --no-plots

Nsight options (disabled unless nsys-start is called):
  --mode MODE             cuda-lite | cuda-deep, default: cuda-lite
  --duration SEC          Fixed capture duration, default: 15; 0 means manual stop
  --label NAME            Output label, default: cuda_YYYYmmdd_HHMMSS
  --container NAME_OR_ID  Run matching nsys target inside this container
  --target-command CMD    Required target launch command to run under Nsight
  --output-root PATH      Run root

Examples:
  sudo bash tools/perf/orin_monitor.sh start urban_01 --frequency 1
  sudo bash tools/perf/orin_monitor.sh stop
  bash tools/perf/orin_monitor.sh analyze urban_01

  # Launch one Apollo GPU module under a short CUDA trace.
  sudo bash tools/perf/orin_monitor.sh nsys-start urban_01 \
    --mode cuda-lite --duration 15 \
    --container apollo_neo_dev_apollo10_dev \
    --target-command 'source /apollo_workspace/cyber/setup.bash && <foreground launch command>'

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
  local perf_mode="off"
  local perf_events=""
  local record_frequency="49"
  local call_graph="fp"
  local pss_interval="10"
  local flush_interval="5"
  local cyber_dump_dir="${APOLLO_ENV_WORKROOT:-/apollo}/dumps"
  local process_scope="auto"
  local process_regex=""
  local container=""
  local process_network="off"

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
      --container)
        [[ $# -ge 2 ]] || die "--container requires a value"
        container="$2"
        shift 2
        ;;
      --process-network)
        [[ $# -ge 2 ]] || die "--process-network requires a value"
        process_network="$2"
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
  case "$process_network" in
    auto|off) ;;
    *) die "--process-network must be auto or off" ;;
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
    --process-network-mode "$process_network"
  )
  if [[ -n "$perf_events" ]]; then
    command+=(--perf-events "$perf_events")
  fi
  if [[ -n "$process_regex" ]]; then
    command+=(--process-regex "$process_regex")
  fi
  if [[ -n "$container" ]]; then
    command+=(--container "$container")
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

nsys_pid_is_valid() {
  local pid="$1"
  local output_prefix="$2"
  local cmdline
  [[ -r "/proc/${pid}/cmdline" ]] || return 1
  cmdline="$(tr '\0' ' ' < "/proc/${pid}/cmdline")"
  if [[ "$cmdline" != *"nsys"*"profile"* &&
        "$cmdline" != *"nsys_container_runner.sh"* ]]; then
    return 1
  fi
  [[ "$cmdline" == *"$output_prefix"* ]] || return 1
}

cmd_nsys_start() {
  [[ $# -ge 1 ]] || die "nsys-start requires a run_id"
  local run_id="$1"
  shift
  validate_run_id "$run_id"

  local output_root="$DEFAULT_OUTPUT_ROOT"
  local mode="cuda-lite"
  local duration="15"
  local label="cuda_$(date +%Y%m%d_%H%M%S)"
  local container=""
  local target_command=""
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --mode)
        [[ $# -ge 2 ]] || die "--mode requires a value"
        mode="$2"
        shift 2
        ;;
      --duration)
        [[ $# -ge 2 ]] || die "--duration requires a value"
        duration="$2"
        shift 2
        ;;
      --label)
        [[ $# -ge 2 ]] || die "--label requires a value"
        label="$2"
        shift 2
        ;;
      --container)
        [[ $# -ge 2 ]] || die "--container requires a value"
        container="$2"
        shift 2
        ;;
      --target-command)
        [[ $# -ge 2 ]] || die "--target-command requires a value"
        target_command="$2"
        shift 2
        ;;
      --output-root)
        [[ $# -ge 2 ]] || die "--output-root requires a value"
        output_root="$2"
        shift 2
        ;;
      *)
        die "unknown nsys-start option: $1"
        ;;
    esac
  done
  case "$mode" in
    cuda-lite|cuda-deep) ;;
    *) die "--mode must be cuda-lite or cuda-deep" ;;
  esac
  [[ "$duration" =~ ^[0-9]+$ ]] || die "--duration must be a non-negative integer"
  [[ "$label" =~ ^[A-Za-z0-9._-]+$ ]] ||
    die "--label may contain only letters, numbers, dot, underscore and dash"
  [[ -n "$target_command" ]] ||
    die "--target-command is required; Nsight CUDA tracing must launch the target application"
  command -v nsys >/dev/null 2>&1 ||
    die "nsys is not installed on this host"

  local run_dir="${output_root}/${run_id}"
  [[ -d "$run_dir" ]] || die "run directory does not exist: ${run_dir}"
  local nsys_dir="${run_dir}/nsys"
  mkdir -p "$nsys_dir"
  local pid_file="${nsys_dir}/.active_pid"
  local prefix_file="${nsys_dir}/.active_prefix"
  if [[ -f "$pid_file" ]]; then
    local old_pid
    old_pid="$(tr -d '[:space:]' < "$pid_file")"
    if pid_is_running "$old_pid"; then
      die "an Nsight capture is already running for ${run_id}: pid=${old_pid}"
    fi
    rm -f "$pid_file" "$prefix_file"
  fi

  local output_prefix="${nsys_dir}/${label}"
  [[ ! -e "${output_prefix}.nsys-rep" && ! -e "${output_prefix}.qdrep" ]] ||
    die "Nsight output already exists for label ${label}"
  local trace="cuda,nvtx"
  local command=()
  if [[ -n "$container" ]]; then
    command -v docker >/dev/null 2>&1 ||
      die "docker is required when --container is used"
    docker inspect "$container" >/dev/null 2>&1 ||
      die "container not found: ${container}"
    [[ -f "$NSYS_CONTAINER_RUNNER" ]] ||
      die "missing Nsight container helper: ${NSYS_CONTAINER_RUNNER}"

    # Nsight's host CLI cannot CUDA-trace an application that lives in another
    # mount namespace. Copy the matching ARM target runtime into the container
    # only when this optional feature is explicitly requested.
    local nsys_bin
    local nsys_bin_dir
    local nsys_target_dir
    local nsys_version_dir
    local nsys_target_tag
    local nsys_importer=""
    local importer_candidate
    nsys_bin="$(readlink -f "$(command -v nsys)")"
    nsys_bin_dir="$(dirname "$nsys_bin")"
    if [[ "$(basename "$nsys_bin_dir")" == target-linux-* ]]; then
      nsys_target_dir="$nsys_bin_dir"
      nsys_version_dir="$(dirname "$nsys_target_dir")"
    else
      nsys_version_dir="$(dirname "$nsys_bin_dir")"
      nsys_target_dir="${nsys_version_dir}/target-linux-tegra-armv8"
    fi
    [[ -x "${nsys_target_dir}/nsys" ]] ||
      die "matching Nsight ARM target runtime not found: ${nsys_target_dir}/nsys"
    for importer_candidate in "${nsys_version_dir}"/host-linux-*/QdstrmImporter; do
      if [[ -x "$importer_candidate" ]]; then
        nsys_importer="$importer_candidate"
        break
      fi
    done
    [[ -n "$nsys_importer" ]] ||
      die "Nsight QdstrmImporter not found below ${nsys_version_dir}"
    nsys_target_tag="$(basename "$nsys_version_dir")"
    [[ "$nsys_target_tag" =~ ^[A-Za-z0-9._-]+$ ]] ||
      nsys_target_tag="runtime"

    local container_install_dir="/tmp/orin_nsys_install_${nsys_target_tag}"
    local container_target_dir="${container_install_dir}/target-linux-tegra-armv8"
    local container_target_nsys="${container_target_dir}/nsys"
    local container_nsys="${container_install_dir}/nsys"
    if ! docker exec "$container" test -x "$container_target_nsys" >/dev/null 2>&1; then
      log "installing matching Nsight target runtime in ${container}:${container_target_dir}"
      docker exec "$container" mkdir -p "$container_target_dir"
      docker cp "${nsys_target_dir}/." "${container}:${container_target_dir}/" >/dev/null
      docker exec "$container" test -x "$container_target_nsys" ||
        die "failed to stage Nsight target runtime in the container"
    fi
    # Preserve the installation directory name and external launcher symlink
    # expected by the ARM target CLI.
    docker exec "$container" ln -sfn "target-linux-tegra-armv8/nsys" "$container_nsys"

    local container_report_dir="/tmp/orin_nsys_reports/${run_id}"
    local container_prefix="${container_report_dir}/${label}"
    docker exec "$container" mkdir -p "$container_report_dir"
    command=(
      bash "$NSYS_CONTAINER_RUNNER"
      "$container"
      "$container_nsys"
      "$container_prefix"
      "$output_prefix"
      "$mode"
      "$duration"
      "$target_command"
      "$nsys_importer"
    )
  else
    if [[ "$mode" == "cuda-deep" ]]; then
      trace="cuda,nvtx,cublas,cudnn,osrt"
    fi
    command=(
      nsys profile
      "--trace=${trace}"
      "--sample=none"
      "--cpuctxsw=none"
      "--process-scope=process-tree"
      "--force-overwrite=true"
      "--kill=none"
      "--output=${output_prefix}"
    )
    if [[ "$mode" == "cuda-deep" ]]; then
      command+=("--cuda-memory-usage=true")
    fi
    if (( duration > 0 )); then
      command+=("--duration=${duration}")
    fi
    command+=(bash -lc "$target_command")
  fi

  printf '%q ' "${command[@]}" > "${output_prefix}.command.txt"
  echo >> "${output_prefix}.command.txt"
  nohup "${command[@]}" > "${output_prefix}.log" 2>&1 &
  local pid=$!
  echo "$pid" > "$pid_file"
  echo "$output_prefix" > "$prefix_file"
  sleep 1
  if ! pid_is_running "$pid"; then
    rm -f "$pid_file" "$prefix_file"
    tail -n 40 "${output_prefix}.log" >&2 || true
    die "Nsight Systems failed to start"
  fi
  nsys_pid_is_valid "$pid" "$output_prefix" ||
    die "started pid does not match the expected Nsight capture"

  log "Nsight target launched: run=${run_id} mode=${mode} pid=${pid}"
  log "output=${output_prefix}.nsys-rep"
  if (( duration > 0 )); then
    log "duration=${duration}s; report finalization may take additional time"
  else
    log "manual stop required: orin_monitor.sh nsys-stop ${run_id}"
  fi
}

cmd_nsys_stop() {
  [[ $# -ge 1 ]] || die "nsys-stop requires a run_id"
  local run_id="$1"
  shift
  validate_run_id "$run_id"
  local output_root
  output_root="$(parse_output_root_only "$@")"
  local nsys_dir="${output_root}/${run_id}/nsys"
  local pid_file="${nsys_dir}/.active_pid"
  local prefix_file="${nsys_dir}/.active_prefix"
  [[ -f "$pid_file" && -f "$prefix_file" ]] ||
    die "no active Nsight capture for ${run_id}"
  local pid
  local output_prefix
  pid="$(tr -d '[:space:]' < "$pid_file")"
  output_prefix="$(tr -d '\r\n' < "$prefix_file")"
  if ! pid_is_running "$pid"; then
    rm -f "$pid_file" "$prefix_file"
    if [[ -f "${output_prefix}.nsys-rep" ]]; then
      log "Nsight capture already finished: ${output_prefix}.nsys-rep"
      return 0
    fi
    die "Nsight process is no longer running and no report was found"
  fi
  nsys_pid_is_valid "$pid" "$output_prefix" ||
    die "pid ${pid} does not match the expected Nsight capture; refusing to signal it"
  kill -INT "$pid" || die "failed to stop Nsight pid ${pid}"
  local i
  for i in $(seq 1 300); do
    if ! pid_is_running "$pid"; then
      break
    fi
    sleep 0.1
  done
  if pid_is_running "$pid"; then
    die "Nsight is still finalizing; check again with nsys-status"
  fi
  rm -f "$pid_file" "$prefix_file"
  log "Nsight capture stopped"
  log "report=${output_prefix}.nsys-rep"
}

cmd_nsys_status() {
  [[ $# -ge 1 ]] || die "nsys-status requires a run_id"
  local run_id="$1"
  shift
  validate_run_id "$run_id"
  local output_root
  output_root="$(parse_output_root_only "$@")"
  local nsys_dir="${output_root}/${run_id}/nsys"
  local pid_file="${nsys_dir}/.active_pid"
  local prefix_file="${nsys_dir}/.active_prefix"
  if [[ ! -f "$pid_file" || ! -f "$prefix_file" ]]; then
    log "no active Nsight capture for ${run_id}"
    return 1
  fi
  local pid
  local output_prefix
  pid="$(tr -d '[:space:]' < "$pid_file")"
  output_prefix="$(tr -d '\r\n' < "$prefix_file")"
  if pid_is_running "$pid"; then
    log "Nsight running pid=${pid} output=${output_prefix}.nsys-rep"
    return 0
  fi
  rm -f "$pid_file" "$prefix_file"
  if [[ -f "${output_prefix}.nsys-rep" ]]; then
    log "Nsight finished report=${output_prefix}.nsys-rep"
    return 0
  fi
  log "stale Nsight state for ${run_id}; report not found"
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
    nsys-start) cmd_nsys_start "$@" ;;
    nsys-stop) cmd_nsys_stop "$@" ;;
    nsys-status) cmd_nsys_status "$@" ;;
    analyze) cmd_analyze "$@" ;;
    help|-h|--help) usage ;;
    *)
      usage
      die "unknown command: ${command}"
      ;;
  esac
}

main "$@"
