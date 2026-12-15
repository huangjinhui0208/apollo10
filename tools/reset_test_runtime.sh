、#!/usr/bin/env bash

# Reset Apollo module processes between repeatable performance tests.
# Dreamview and external bridges are intentionally preserved.

set -uo pipefail

APOLLO_ROOT="${APOLLO_ROOT:-/apollo}"
TRACE_MARKER="${APOLLO_ROOT}/data/scb_data/.collect_active"
DRY_RUN=0

usage() {
  cat <<'EOF'
Usage: bash tools/reset_test_runtime.sh [--dry-run]

Stops non-Dreamview cyber_launch instances and all Apollo mainboard modules.
The script escalates from SIGINT to SIGTERM and finally SIGKILL, asks parents
to reap target zombies, then verifies that no target process remains. Persistent
zombies or uninterruptible processes are reported as failures. Logs and data stay.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      DRY_RUN=1
      ;;
    -h | --help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
  shift
done

process_state() {
  local pid="$1"
  awk '$1 == "State:" { print $2; exit }' "/proc/${pid}/status" 2>/dev/null || true
}

process_ppid() {
  local pid="$1"
  awk '$1 == "PPid:" { print $2; exit }' "/proc/${pid}/status" 2>/dev/null || true
}

apollo_mainboard_pids() {
  local pid state exe cwd
  while read -r pid; do
    [[ -n "${pid}" && -r "/proc/${pid}/status" ]] || continue
    state="$(process_state "${pid}")"
    if [[ "${state}" == "Z" ]]; then
      # A zombie has no usable exe/cwd links, but pgrep already matched its name.
      echo "${pid}"
      continue
    fi
    exe="$(readlink -f "/proc/${pid}/exe" 2>/dev/null || true)"
    cwd="$(readlink -f "/proc/${pid}/cwd" 2>/dev/null || true)"
    if [[ "${exe}" == /opt/apollo/*/mainboard ||
          ("${exe##*/}" == "mainboard" && "${cwd}" == /apollo*) ]]; then
      echo "${pid}"
    fi
  done < <(pgrep -x mainboard 2>/dev/null || true)
}

module_launcher_pids() {
  local proc pid exe cmdline
  for proc in /proc/[0-9]*; do
    pid="${proc##*/}"
    [[ "${pid}" != "$$" && -r "${proc}/cmdline" ]] || continue
    exe="$(readlink -f "${proc}/exe" 2>/dev/null || true)"
    cmdline="$(tr '\0' ' ' < "${proc}/cmdline" 2>/dev/null || true)"
    if [[ "${exe##*/}" == python3* &&
          "${cmdline}" == *"/opt/apollo/neo/bin/cyber_launch start"* &&
          "${cmdline}" != *"dreamview_plus/launch/dreamview_plus.launch"* ]]; then
      echo "${pid}"
    fi
  done
}

unique_pids() {
  printf '%s\n' "$@" | awk 'NF && !seen[$1]++'
}

zombie_pids_from() {
  local pid
  for pid in "$@"; do
    [[ "$(process_state "${pid}")" == "Z" ]] && echo "${pid}"
  done
}

nudge_zombie_parents() {
  local pid ppid
  local -A parents=()

  for pid in "$@"; do
    [[ "$(process_state "${pid}")" == "Z" ]] || continue
    ppid="$(process_ppid "${pid}")"
    [[ "${ppid}" =~ ^[1-9][0-9]*$ ]] || continue
    parents["${ppid}"]=1
  done

  for ppid in "${!parents[@]}"; do
    echo "Requesting zombie reap from parent PID ${ppid} with SIGCHLD."
    kill -CHLD "${ppid}" 2>/dev/null || true
  done
}

wait_for_zombie_reap() {
  local timeout_s="$1"
  shift
  local i
  for ((i = 0; i < timeout_s * 10; ++i)); do
    [[ -z "$(zombie_pids_from "$@")" ]] && return 0
    sleep 0.1
  done
  return 1
}

show_remaining_diagnostics() {
  local pid state ppid comm
  for pid in "$@"; do
    [[ -r "/proc/${pid}/status" ]] || continue
    state="$(process_state "${pid}")"
    ppid="$(process_ppid "${pid}")"
    comm="$(awk '$1 == "Name:" { print $2; exit }' "/proc/${pid}/status" 2>/dev/null || true)"
    case "${state}" in
      Z)
        echo "PID ${pid} (${comm}) is a zombie; parent PID ${ppid} did not reap it."
        ;;
      D)
        echo "PID ${pid} (${comm}) is in uninterruptible sleep; SIGKILL is pending on kernel/I/O wakeup."
        ;;
      *)
        echo "PID ${pid} (${comm}) remains in state ${state:-unknown} after SIGKILL."
        ;;
    esac
  done
}

show_processes() {
  local label="$1"
  shift
  echo "${label}: ${*:-none}"
  if [[ $# -gt 0 ]]; then
    ps -o pid=,ppid=,stat=,etime=,rss=,args= -p "$(IFS=,; echo "$*")" \
      2>/dev/null || true
  fi
}

signal_pids() {
  local signal="$1"
  shift
  [[ $# -gt 0 ]] || return 0
  echo "Sending SIG${signal} to: $*"
  kill "-${signal}" "$@" 2>/dev/null || true
}

wait_for_mainboards() {
  local timeout_s="$1"
  local i
  for ((i = 0; i < timeout_s * 10; ++i)); do
    [[ -z "$(apollo_mainboard_pids)" ]] && return 0
    sleep 0.1
  done
  return 1
}

wait_for_launchers() {
  local timeout_s="$1"
  local i
  for ((i = 0; i < timeout_s * 10; ++i)); do
    [[ -z "$(module_launcher_pids)" ]] && return 0
    sleep 0.1
  done
  return 1
}

mapfile -t launchers < <(module_launcher_pids)
mapfile -t mainboards < <(apollo_mainboard_pids)
tracked_targets=("${launchers[@]}" "${mainboards[@]}")

show_processes "Non-Dreamview launchers" "${launchers[@]}"
show_processes "Apollo mainboards" "${mainboards[@]}"

if [[ "${DRY_RUN}" -eq 1 ]]; then
  [[ -e "${TRACE_MARKER}" ]] && echo "Active trace marker: ${TRACE_MARKER}"
  echo "Dry run only; no signal was sent."
  exit 0
fi

# An interrupted collection should not remain active during the next test.
rm -f -- "${TRACE_MARKER}"

signal_pids INT "${launchers[@]}"
signal_pids INT "${mainboards[@]}"
wait_for_mainboards 5 || true
wait_for_launchers 5 || true

mapfile -t mainboards < <(apollo_mainboard_pids)
tracked_targets+=("${mainboards[@]}")
signal_pids TERM "${mainboards[@]}"
wait_for_mainboards 3 || true

mapfile -t mainboards < <(apollo_mainboard_pids)
tracked_targets+=("${mainboards[@]}")
signal_pids KILL "${mainboards[@]}"
wait_for_mainboards 2 || true

mapfile -t launchers < <(module_launcher_pids)
tracked_targets+=("${launchers[@]}")
signal_pids TERM "${launchers[@]}"
wait_for_launchers 2 || true

mapfile -t launchers < <(module_launcher_pids)
tracked_targets+=("${launchers[@]}")
signal_pids KILL "${launchers[@]}"
wait_for_launchers 1 || true

mapfile -t mainboards < <(apollo_mainboard_pids)
mapfile -t launchers < <(module_launcher_pids)
tracked_targets+=("${mainboards[@]}" "${launchers[@]}")
mapfile -t tracked_targets < <(unique_pids "${tracked_targets[@]}")
mapfile -t zombie_targets < <(zombie_pids_from "${tracked_targets[@]}")

if [[ ${#zombie_targets[@]} -ne 0 ]]; then
  nudge_zombie_parents "${zombie_targets[@]}"
  wait_for_zombie_reap 2 "${zombie_targets[@]}" || true
fi

mapfile -t mainboards < <(apollo_mainboard_pids)
mapfile -t launchers < <(module_launcher_pids)
mapfile -t zombie_targets < <(zombie_pids_from "${tracked_targets[@]}")
mapfile -t remaining < <(unique_pids \
  "${mainboards[@]}" "${launchers[@]}" "${zombie_targets[@]}")

if [[ ${#remaining[@]} -ne 0 ]]; then
  show_processes "Remaining non-Dreamview launchers" "${launchers[@]}"
  show_processes "Remaining Apollo mainboards" "${mainboards[@]}"
  show_remaining_diagnostics "${remaining[@]}"
  echo "Runtime reset failed: Apollo module processes remain." >&2
  if [[ ${#zombie_targets[@]} -ne 0 ]]; then
    echo "Zombie processes cannot be killed; their parent must reap them. Restart the Apollo container if they persist." >&2
  fi
  exit 1
fi

echo "Runtime reset complete: no Apollo mainboard or non-Dreamview launcher remains."
echo "Dreamview, external bridges, logs, and collected run data were preserved."
