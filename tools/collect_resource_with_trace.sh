#!/usr/bin/env bash
# ══════════════════════════════════════════════════════════════
#  Apollo 10 — 轻量级资源采集（与 perf_trace .collect_active 联动）
#
#  等待 MARKER 出现 → 开始 pidstat / tegrastats（可选 top -H）
#  MARKER 删除     → 停止采集，等待下一次 marker
#
#  用法（Apollo 容器内）：
#    MARKER=/apollo/data/perf_trace/.collect_active \
#    OUT_ROOT=/apollo/data/perf_trace/resource \
#    TARGET_PATTERN=lidar_detection \
#    INTERVAL=1 \
#    ENABLE_TOP=0 \
#    bash tools/perf/collect_resource_with_trace.sh
# ══════════════════════════════════════════════════════════════

set -uo pipefail

MARKER="${MARKER:-/apollo/data/perf_trace/.collect_active}"
OUT_ROOT="${OUT_ROOT:-/apollo/data/perf_trace/resource}"
TARGET_PATTERN="${TARGET_PATTERN:-lidar_detection}"
INTERVAL="${INTERVAL:-1}"
ENABLE_TOP="${ENABLE_TOP:-0}"
TOP_INTERVAL="${TOP_INTERVAL:-2}"

POLL_SEC="${POLL_SEC:-0.5}"

log() { echo "[resource_collect] $(date '+%Y-%m-%d %H:%M:%S') $*"; }
warn() { echo "[resource_collect] $(date '+%Y-%m-%d %H:%M:%S') WARN: $*" >&2; }

mkdir -p "$OUT_ROOT"

PIDSTAT_PID=""
PIDSTAT_T_PID=""
TEGRA_PID=""
TOP_PID=""
CURRENT_RUN=""
WARNINGS=()

append_warning() {
    WARNINGS+=("$1")
    warn "$1"
}

find_target_pid() {
    local pid
    pid=$(pgrep -f "$TARGET_PATTERN" 2>/dev/null | head -n 1 || true)
    if [[ -z "$pid" ]]; then
        append_warning "target process not found for pattern: ${TARGET_PATTERN}"
        echo "NA"
        return 1
    fi
    echo "$pid"
}

stop_children() {
    local sig="${1:-TERM}"
    for name in PIDSTAT_PID PIDSTAT_T_PID TEGRA_PID TOP_PID; do
        local p="${!name:-}"
        if [[ -n "$p" ]] && kill -0 "$p" 2>/dev/null; then
            kill "-$sig" "$p" 2>/dev/null || true
        fi
    done
    wait 2>/dev/null || true
    PIDSTAT_PID=""
    PIDSTAT_T_PID=""
    TEGRA_PID=""
    TOP_PID=""
    tegrastats --stop >/dev/null 2>&1 || true
}

write_warnings() {
    local run_dir="$1"
    if [[ ${#WARNINGS[@]} -eq 0 ]]; then
        return
    fi
    {
        echo "# resource collection warnings"
        echo "# run_dir=${run_dir}"
        echo "# generated=$(date -Iseconds 2>/dev/null || date)"
        for w in "${WARNINGS[@]}"; do
            echo "$w"
        done
    } > "${run_dir}/warning.txt"
}

read_meta_field() {
    local run_dir="$1"
    local key="$2"
    local line
    if [[ ! -f "${run_dir}/meta.txt" ]]; then
        return 1
    fi
    while IFS= read -r line; do
        if [[ "$line" == "${key}="* ]]; then
            echo "${line#${key}=}"
            return 0
        fi
    done < "${run_dir}/meta.txt"
    return 1
}

update_run_index() {
    local run_dir="$1"
    local resource_run_id trace_run_id start_t end_t
    resource_run_id=$(basename "$run_dir")
    trace_run_id=$(read_meta_field "$run_dir" "marker_run_id" 2>/dev/null || echo "")
    start_t=$(read_meta_field "$run_dir" "start_wall_time" 2>/dev/null || echo "")
    end_t=$(read_meta_field "$run_dir" "end_wall_time" 2>/dev/null || echo "")

    local index="${OUT_ROOT}/run_index.csv"
    if [[ ! -f "$index" ]]; then
        echo "resource_run_id,trace_run_id,start_wall_time,end_wall_time,resource_dir" > "$index"
    fi
    echo "${resource_run_id},${trace_run_id},${start_t},${end_t},${run_dir}" >> "$index"

    if [[ -n "$trace_run_id" ]]; then
        mkdir -p "${OUT_ROOT}/by_trace"
        ln -sfn "../${resource_run_id}" "${OUT_ROOT}/by_trace/${trace_run_id}"
        echo "$trace_run_id" > "${run_dir}/trace_run_id.txt"
    fi
}

start_collection() {
    local run_id
    run_id=$(date +%Y%m%d_%H%M%S)
    CURRENT_RUN="${OUT_ROOT}/${run_id}"
    mkdir -p "$CURRENT_RUN"
    WARNINGS=()

    local marker_run_id=""
    if [[ -f "$MARKER" ]]; then
        marker_run_id=$(tr -d '\r\n' < "$MARKER" 2>/dev/null || true)
    fi

    local pid
    pid=$(find_target_pid || true)

    {
        echo "run_id=${run_id}"
        echo "start_wall_time=$(date -Iseconds 2>/dev/null || date)"
        echo "marker_path=${MARKER}"
        echo "marker_run_id=${marker_run_id}"
        echo "out_dir=${CURRENT_RUN}"
        echo "target_pattern=${TARGET_PATTERN}"
        echo "interval_s=${INTERVAL}"
        echo "enable_top=${ENABLE_TOP}"
        echo "top_interval_s=${TOP_INTERVAL}"
        echo "hostname=$(hostname 2>/dev/null || echo unknown)"
        echo "kernel=$(uname -r 2>/dev/null || echo unknown)"
        echo "pid=${pid}"
    } > "${CURRENT_RUN}/meta.txt"

    echo "$pid" > "${CURRENT_RUN}/target_pid.txt"
    if [[ -n "$marker_run_id" ]]; then
        echo "$marker_run_id" > "${CURRENT_RUN}/trace_run_id.txt"
    fi

    # tegrastats (always)
    tegrastats --stop >/dev/null 2>&1 || true
    tegrastats --interval "$((INTERVAL * 1000))" --logfile "${CURRENT_RUN}/tegrastats.log" &
    TEGRA_PID=$!

    if [[ "$pid" != "NA" && -n "$pid" ]]; then
        pidstat -p "$pid" -u -r -d -h "$INTERVAL" \
            > "${CURRENT_RUN}/pidstat_process.txt" 2>&1 &
        PIDSTAT_PID=$!

        pidstat -t -p "$pid" -u -w -h "$INTERVAL" \
            > "${CURRENT_RUN}/pidstat_threads_ctxsw.txt" 2>&1 &
        PIDSTAT_T_PID=$!

        if [[ "$ENABLE_TOP" == "1" ]]; then
            top -H -b -d "$TOP_INTERVAL" -p "$pid" \
                > "${CURRENT_RUN}/top_threads.txt" 2>&1 &
            TOP_PID=$!
        fi
    fi

    write_warnings "$CURRENT_RUN"
    log "started run=${run_id} trace_run_id=${marker_run_id:-NA} pid=${pid} dir=${CURRENT_RUN}"
}

stop_collection() {
    if [[ -z "$CURRENT_RUN" ]]; then
        return
    fi
    stop_children TERM
    sleep 0.2
    stop_children KILL

    {
        echo "end_wall_time=$(date -Iseconds 2>/dev/null || date)"
    } >> "${CURRENT_RUN}/meta.txt"

    update_run_index "$CURRENT_RUN"
    log "stopped run dir=${CURRENT_RUN} trace_run_id=$(read_meta_field "$CURRENT_RUN" marker_run_id 2>/dev/null || echo NA)"
    CURRENT_RUN=""
}

cleanup_on_exit() {
    log "exit signal — stopping active collection"
    stop_collection
    exit 0
}

trap cleanup_on_exit INT TERM

log "listening marker=${MARKER} out=${OUT_ROOT} pattern=${TARGET_PATTERN} interval=${INTERVAL}s top=${ENABLE_TOP}"

while true; do
    if [[ -f "$MARKER" ]]; then
        if [[ -z "$CURRENT_RUN" ]]; then
            start_collection
        fi
        sleep "$POLL_SEC"
        if [[ ! -f "$MARKER" ]]; then
            stop_collection
        fi
    else
        if [[ -n "$CURRENT_RUN" ]]; then
            stop_collection
        fi
        sleep "$POLL_SEC"
    fi
done
