#!/usr/bin/env bash
# Debug-only LidarDetection delay injection control for CARLA co-simulation.
#
# Control file is written to a workspace-visible path (host + container share it)
# and mirrored to /tmp inside the Apollo docker container when available.
#
# Modes:
#   start  — inject immediately (manual / timed stop)
#   arm    — wait until ego_x/speed gate, then inject for duration_s (formal runs)
#   stop   — cancel arm wait and/or disable injection
#   status — show arm/inject state
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

DATA_DEBUG_DIR="${REPO_ROOT}/data/debug"
CTL_FILE="${DATA_DEBUG_DIR}/lidar_det_delay_ms"
PID_FILE="${DATA_DEBUG_DIR}/lidar_det_delay_stop.pid"
ARM_PID_FILE="${DATA_DEBUG_DIR}/lidar_det_delay_arm.pid"
ARM_LOG="${DATA_DEBUG_DIR}/lidar_det_delay_arm.log"
CMD_LOG="${DATA_DEBUG_DIR}/lidar_det_delay_cmd.log"
CTL_FILE_TMP="/tmp/lidar_det_delay_ms"

POSE_WAIT_PY="${SCRIPT_DIR}/lidar_det_delay_pose_wait.py"
DOCKER_CONTAINER="${APOLLO_DOCKER_CONTAINER:-apollo_neo_dev_apollo10_dev}"
MAX_DELAY_MS=1000

# Formal Phase B defaults (override via arm flags).
DEFAULT_EGO_X="255.0"
DEFAULT_EGO_X_TOL="0.5"
DEFAULT_SPEED_MIN="9.5"
DEFAULT_SPEED_MAX="10.5"
DEFAULT_ARM_TIMEOUT_S="600"
DEFAULT_CROSSING="+x"
DEFAULT_CHANNEL="/apollo/localization/pose"

usage() {
  cat <<EOF
Usage:
  bash tools/debug_lidar_det_delay.sh start <delay_ms> [duration_s|manual]
  bash tools/debug_lidar_det_delay.sh arm <delay_ms> <duration_s> [options]
  bash tools/debug_lidar_det_delay.sh stop
  bash tools/debug_lidar_det_delay.sh status

Formal re-test (position + speed gate, then timed inject):
  bash tools/debug_lidar_det_delay.sh arm 200 5
  bash tools/debug_lidar_det_delay.sh arm 300 5 \\
      --ego-x 255.0 --ego-x-tol 0.5 \\
      --speed-min 9.5 --speed-max 10.5 \\
      --timeout 600 --crossing +x

arm options (defaults match Phase B formal protocol):
  --ego-x <m>           trigger X center          (default ${DEFAULT_EGO_X})
  --ego-x-tol <m>       |ego_x - center| <= tol   (default ${DEFAULT_EGO_X_TOL})
  --speed-min <m/s>     min ego speed at trigger  (default ${DEFAULT_SPEED_MIN})
  --speed-max <m/s>     max ego speed at trigger  (default ${DEFAULT_SPEED_MAX})
  --timeout <s>         give up waiting (0=forever) (default ${DEFAULT_ARM_TIMEOUT_S})
  --crossing +x|-x|any  enter window direction    (default ${DEFAULT_CROSSING})
  --channel <topic>     localization channel      (default ${DEFAULT_CHANNEL})
  --fg                  run arm wait in foreground (default: background)

Immediate / legacy:
  bash tools/debug_lidar_det_delay.sh start 150
  bash tools/debug_lidar_det_delay.sh start 200 5
  bash tools/debug_lidar_det_delay.sh stop

Control file:
  ${CTL_FILE}
  (container: /apollo_workspace/data/debug/lidar_det_delay_ms)

Logs:
  ${CMD_LOG}
  ${ARM_LOG}
EOF
}

log_cmd() {
  local msg="$1"
  mkdir -p "${DATA_DEBUG_DIR}"
  local ts
  if ts=$(date '+%Y-%m-%dT%H:%M:%S.%3N%:z' 2>/dev/null); then
    :
  else
    ts=$(date '+%Y-%m-%dT%H:%M:%S%:z')
  fi
  echo "${ts} ${msg}" >> "${CMD_LOG}"
}

docker_container_running() {
  command -v docker >/dev/null 2>&1 || return 1
  docker ps --format '{{.Names}}' 2>/dev/null | grep -qx "${DOCKER_CONTAINER}"
}

sync_ctl_to_runtime() {
  local delay_ms="$1"
  mkdir -p "${DATA_DEBUG_DIR}"
  echo "${delay_ms}" > "${CTL_FILE}"
  echo "${delay_ms}" > "${CTL_FILE_TMP}"

  if docker_container_running; then
    docker exec "${DOCKER_CONTAINER}" bash -c "
      mkdir -p /apollo_workspace/data/debug /tmp
      echo '${delay_ms}' > /apollo_workspace/data/debug/lidar_det_delay_ms
      echo '${delay_ms}' > /tmp/lidar_det_delay_ms
    "
  fi
}

remove_all_ctl() {
  rm -f "${CTL_FILE}" "${CTL_FILE_TMP}" "${PID_FILE}"
  if docker_container_running; then
    docker exec "${DOCKER_CONTAINER}" bash -c "
      rm -f /apollo_workspace/data/debug/lidar_det_delay_ms /tmp/lidar_det_delay_ms
    " 2>/dev/null || true
  fi
}

validate_delay_ms() {
  local delay_ms="$1"
  if ! [[ "${delay_ms}" =~ ^[0-9]+$ ]]; then
    echo "error: delay_ms must be a positive integer" >&2
    exit 1
  fi
  if [ "${delay_ms}" -le 0 ] || [ "${delay_ms}" -gt "${MAX_DELAY_MS}" ]; then
    echo "error: delay_ms must be in (0, ${MAX_DELAY_MS}]" >&2
    exit 1
  fi
}

validate_positive_number() {
  local name="$1"
  local value="$2"
  if ! [[ "${value}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
    echo "error: ${name} must be a non-negative number, got '${value}'" >&2
    exit 1
  fi
}

stop_auto_timer() {
  if [ -f "${PID_FILE}" ]; then
    local pid
    pid=$(tr -d ' \t\r\n' < "${PID_FILE}")
    if [ -n "${pid}" ]; then
      kill "${pid}" 2>/dev/null || true
    fi
    rm -f "${PID_FILE}"
  fi
}

stop_arm_waiter() {
  if [ -f "${ARM_PID_FILE}" ]; then
    local pid
    pid=$(tr -d ' \t\r\n' < "${ARM_PID_FILE}")
    if [ -n "${pid}" ]; then
      # Kill process group if possible (covers docker exec child).
      kill -- "-${pid}" 2>/dev/null || kill "${pid}" 2>/dev/null || true
    fi
    rm -f "${ARM_PID_FILE}"
  fi
}

schedule_auto_stop() {
  local duration_s="$1"
  stop_auto_timer
  nohup bash -c "
    sleep '${duration_s}'
    rm -f '${CTL_FILE}' '${CTL_FILE_TMP}' '${PID_FILE}'
    if command -v docker >/dev/null 2>&1; then
      docker exec '${DOCKER_CONTAINER}' rm -f \
        /apollo_workspace/data/debug/lidar_det_delay_ms /tmp/lidar_det_delay_ms \
        2>/dev/null || true
    fi
    ts=\$(date '+%Y-%m-%dT%H:%M:%S.%3N%:z' 2>/dev/null || date '+%Y-%m-%dT%H:%M:%S%:z')
    echo \"\${ts} STOP reason=auto_duration\" >> '${CMD_LOG}'
  " >/dev/null 2>&1 &
  echo $! > "${PID_FILE}"
}

read_ctl_value() {
  if [ -f "${CTL_FILE}" ]; then
    tr -d ' \t\r\n' < "${CTL_FILE}"
    return 0
  fi
  if [ -f "${CTL_FILE_TMP}" ]; then
    tr -d ' \t\r\n' < "${CTL_FILE_TMP}"
    return 0
  fi
  if docker_container_running; then
    docker exec "${DOCKER_CONTAINER}" bash -c "
      if [ -f /apollo_workspace/data/debug/lidar_det_delay_ms ]; then
        tr -d ' \t\r\n' < /apollo_workspace/data/debug/lidar_det_delay_ms
      elif [ -f /tmp/lidar_det_delay_ms ]; then
        tr -d ' \t\r\n' < /tmp/lidar_det_delay_ms
      fi
    " 2>/dev/null || true
    return 0
  fi
  return 1
}

begin_inject() {
  local delay_ms="$1"
  local duration_s="$2"
  local reason="$3"

  stop_auto_timer
  sync_ctl_to_runtime "${delay_ms}"
  log_cmd "START delay_ms=${delay_ms} duration_s=${duration_s} reason=${reason}"

  if [ "${duration_s}" != "manual" ]; then
    schedule_auto_stop "${duration_s}"
  fi
}

run_pose_wait() {
  local ego_x="$1"
  local ego_x_tol="$2"
  local speed_min="$3"
  local speed_max="$4"
  local timeout_s="$5"
  local crossing="$6"
  local channel="$7"

  local py_args=(
    "${POSE_WAIT_PY}"
    --ego-x "${ego_x}"
    --ego-x-tol "${ego_x_tol}"
    --speed-min "${speed_min}"
    --speed-max "${speed_max}"
    --timeout "${timeout_s}"
    --crossing "${crossing}"
    --channel "${channel}"
  )

  if docker_container_running; then
    # Workspace is mounted at /apollo_workspace inside the Apollo container.
    docker exec "${DOCKER_CONTAINER}" bash -lc "
      source /opt/apollo/neo/setup.sh
      export CYBER_PATH=\${CYBER_PATH:-/apollo/cyber}
      python3 /apollo_workspace/tools/lidar_det_delay_pose_wait.py \
        --ego-x '${ego_x}' \
        --ego-x-tol '${ego_x_tol}' \
        --speed-min '${speed_min}' \
        --speed-max '${speed_max}' \
        --timeout '${timeout_s}' \
        --crossing '${crossing}' \
        --channel '${channel}'
    "
  else
    if [ ! -f "${POSE_WAIT_PY}" ]; then
      echo "error: pose wait script not found: ${POSE_WAIT_PY}" >&2
      return 1
    fi
    python3 "${py_args[@]}"
  fi
}

arm_and_inject() {
  local delay_ms="$1"
  local duration_s="$2"
  local ego_x="$3"
  local ego_x_tol="$4"
  local speed_min="$5"
  local speed_max="$6"
  local timeout_s="$7"
  local crossing="$8"
  local channel="$9"

  mkdir -p "${DATA_DEBUG_DIR}"
  : > "${ARM_LOG}"

  log_cmd "ARM delay_ms=${delay_ms} duration_s=${duration_s} ego_x=${ego_x}±${ego_x_tol} speed=[${speed_min},${speed_max}] crossing=${crossing} timeout=${timeout_s} channel=${channel}"

  local line rc=0
  set +e
  while IFS= read -r line; do
    echo "${line}" | tee -a "${ARM_LOG}"
    case "${line}" in
      TRIGGERED*)
        begin_inject "${delay_ms}" "${duration_s}" "arm_trigger"
        log_cmd "ARM_TRIGGERED ${line}"
        echo "inject started: delay_ms=${delay_ms} duration_s=${duration_s}"
        echo "control file: ${CTL_FILE}"
        rc=0
        # Keep draining stdout until waiter exits.
        ;;
      TIMEOUT*)
        log_cmd "ARM_TIMEOUT ${line}"
        rc=2
        ;;
      ABORT*)
        log_cmd "ARM_ABORT ${line}"
        rc=1
        ;;
      WARN*|ARMED*)
        log_cmd "ARM_INFO ${line}"
        ;;
    esac
  done < <(run_pose_wait "${ego_x}" "${ego_x_tol}" "${speed_min}" "${speed_max}" \
                          "${timeout_s}" "${crossing}" "${channel}")
  local wait_rc=${PIPESTATUS[0]:-0}
  set -e

  rm -f "${ARM_PID_FILE}"

  if [ "${wait_rc}" -ne 0 ]; then
    return "${wait_rc}"
  fi
  return "${rc}"
}

cmd_start() {
  local delay_ms="${1:-}"
  local duration_s="${2:-manual}"

  if [ -z "${delay_ms}" ]; then
    usage
    exit 1
  fi
  validate_delay_ms "${delay_ms}"

  if [ "${duration_s}" != "manual" ]; then
    validate_positive_number "duration_s" "${duration_s}"
    if ! awk -v d="${duration_s}" 'BEGIN { exit !(d > 0) }'; then
      echo "error: duration_s must be > 0" >&2
      exit 1
    fi
  fi

  stop_arm_waiter
  begin_inject "${delay_ms}" "${duration_s}" "manual_start"

  echo "control file: ${CTL_FILE}"
  if docker_container_running; then
    echo "synced to container: /apollo_workspace/data/debug/lidar_det_delay_ms and /tmp/lidar_det_delay_ms"
  else
    echo "docker container '${DOCKER_CONTAINER}' not running; wrote local paths only"
  fi

  if [ "${duration_s}" != "manual" ]; then
    echo "started delay_ms=${delay_ms} duration_s=${duration_s} (auto stop)"
  else
    echo "started delay_ms=${delay_ms} duration_s=manual"
  fi
}

cmd_arm() {
  local delay_ms="${1:-}"
  local duration_s="${2:-}"
  shift 2 2>/dev/null || true

  if [ -z "${delay_ms}" ] || [ -z "${duration_s}" ]; then
    echo "error: arm requires <delay_ms> <duration_s>" >&2
    usage
    exit 1
  fi
  validate_delay_ms "${delay_ms}"
  validate_positive_number "duration_s" "${duration_s}"
  if ! awk -v d="${duration_s}" 'BEGIN { exit !(d > 0) }'; then
    echo "error: duration_s must be > 0" >&2
    exit 1
  fi

  local ego_x="${DEFAULT_EGO_X}"
  local ego_x_tol="${DEFAULT_EGO_X_TOL}"
  local speed_min="${DEFAULT_SPEED_MIN}"
  local speed_max="${DEFAULT_SPEED_MAX}"
  local timeout_s="${DEFAULT_ARM_TIMEOUT_S}"
  local crossing="${DEFAULT_CROSSING}"
  local channel="${DEFAULT_CHANNEL}"
  local foreground=0

  while [ $# -gt 0 ]; do
    case "$1" in
      --ego-x) ego_x="${2:-}"; shift 2 ;;
      --ego-x-tol) ego_x_tol="${2:-}"; shift 2 ;;
      --speed-min) speed_min="${2:-}"; shift 2 ;;
      --speed-max) speed_max="${2:-}"; shift 2 ;;
      --timeout) timeout_s="${2:-}"; shift 2 ;;
      --crossing) crossing="${2:-}"; shift 2 ;;
      --channel) channel="${2:-}"; shift 2 ;;
      --fg) foreground=1; shift ;;
      -h|--help)
        usage
        exit 0
        ;;
      *)
        echo "error: unknown arm option '$1'" >&2
        usage
        exit 1
        ;;
    esac
  done

  case "${crossing}" in
    +x|-x|any) ;;
    *)
      echo "error: --crossing must be +x, -x, or any" >&2
      exit 1
      ;;
  esac

  validate_positive_number "ego-x-tol" "${ego_x_tol}"
  validate_positive_number "timeout" "${timeout_s}"
  if ! awk -v a="${speed_min}" -v b="${speed_max}" 'BEGIN { exit !(a <= b) }'; then
    echo "error: speed-min must be <= speed-max" >&2
    exit 1
  fi

  if ! docker_container_running; then
    echo "error: docker container '${DOCKER_CONTAINER}' is not running;" >&2
    echo "       arm needs Cyber localization inside the Apollo container" >&2
    exit 1
  fi
  if [ ! -f "${POSE_WAIT_PY}" ]; then
    echo "error: missing ${POSE_WAIT_PY}" >&2
    exit 1
  fi

  # Cancel any previous arm / inject before re-arming.
  stop_arm_waiter
  stop_auto_timer
  remove_all_ctl

  echo "arming: delay_ms=${delay_ms} duration_s=${duration_s}"
  echo "  trigger: ego_x=${ego_x} ± ${ego_x_tol} m, speed ∈ [${speed_min}, ${speed_max}] m/s"
  echo "  crossing=${crossing} timeout=${timeout_s}s channel=${channel}"
  echo "  arm log: ${ARM_LOG}"
  echo "  stop with: bash tools/debug_lidar_det_delay.sh stop"

  if [ "${foreground}" -eq 1 ]; then
    arm_and_inject "${delay_ms}" "${duration_s}" "${ego_x}" "${ego_x_tol}" \
      "${speed_min}" "${speed_max}" "${timeout_s}" "${crossing}" "${channel}"
    return $?
  fi

  mkdir -p "${DATA_DEBUG_DIR}"
  (
    arm_and_inject "${delay_ms}" "${duration_s}" "${ego_x}" "${ego_x_tol}" \
      "${speed_min}" "${speed_max}" "${timeout_s}" "${crossing}" "${channel}"
  ) >> "${ARM_LOG}" 2>&1 &
  local arm_pid=$!
  echo "${arm_pid}" > "${ARM_PID_FILE}"
  echo "armed in background pid=${arm_pid}"
  echo "tail -f ${ARM_LOG}"
}

cmd_stop() {
  local had_arm=0
  local had_inject=0
  if [ -f "${ARM_PID_FILE}" ]; then
    had_arm=1
  fi
  if [ -f "${CTL_FILE}" ] || [ -f "${CTL_FILE_TMP}" ]; then
    had_inject=1
  fi

  stop_arm_waiter
  stop_auto_timer
  remove_all_ctl

  if [ "${had_arm}" -eq 1 ] || [ "${had_inject}" -eq 1 ]; then
    log_cmd "STOP reason=manual had_arm=${had_arm} had_inject=${had_inject}"
    echo "stopped (arm=${had_arm} inject=${had_inject})"
  else
    log_cmd "STOP reason=manual had_arm=0 had_inject=0"
    echo "already disabled"
  fi
}

cmd_status() {
  if [ -f "${ARM_PID_FILE}" ]; then
    local apid
    apid=$(tr -d ' \t\r\n' < "${ARM_PID_FILE}")
    if [ -n "${apid}" ] && kill -0 "${apid}" 2>/dev/null; then
      echo "armed waiting pid=${apid}"
      if [ -f "${ARM_LOG}" ]; then
        echo "arm log (last 5 lines):"
        tail -n 5 "${ARM_LOG}" | sed 's/^/  /'
      fi
    else
      echo "arm pid file stale (${apid:-empty}); clearing"
      rm -f "${ARM_PID_FILE}"
    fi
  else
    echo "not armed"
  fi

  local delay_ms=""
  if delay_ms=$(read_ctl_value 2>/dev/null) && [ -n "${delay_ms}" ]; then
    echo "inject enabled delay_ms=${delay_ms}"
    echo "control file: ${CTL_FILE}"
    [ -f "${CTL_FILE}" ] && echo "  host: present" || echo "  host: missing (see container mirror)"
    if [ -f "${PID_FILE}" ]; then
      echo "  auto-stop timer pid=$(tr -d ' \t\r\n' < "${PID_FILE}")"
    fi
    if docker_container_running; then
      docker exec "${DOCKER_CONTAINER}" bash -c "
        for f in /apollo_workspace/data/debug/lidar_det_delay_ms /tmp/lidar_det_delay_ms; do
          if [ -f \"\$f\" ]; then echo \"  container: \$f present\"; fi
        done
      " 2>/dev/null || true
    fi
  else
    echo "inject disabled"
    echo "control file: ${CTL_FILE} (not present)"
  fi
}

main() {
  local cmd="${1:-}"
  shift || true

  case "${cmd}" in
    start) cmd_start "$@" ;;
    arm) cmd_arm "$@" ;;
    stop) cmd_stop ;;
    status) cmd_status ;;
    -h|--help|help|"") usage ;;
    *)
      echo "error: unknown command '${cmd}'" >&2
      usage
      exit 1
      ;;
  esac
}

main "$@"
