#!/bin/bash
# ══════════════════════════════════════════════════════════════
#  Apollo 10.0 perf_trace 采集（e2e_trace_v3，配套OS rootcause v5.4）
#
#  触发：/apollo/data/scb_data/.collect_active（内容为 SESSION_ID）
#  落盘：
#    data/scb_data/<SESSION_ID>/trace/{events,message_context,fusion_inputs,trace_anchor}
#    data/scb_data/<SESSION_ID>/log/         （Apollo glog + Carla 碰撞日志）
#  （不再创建 write/：SHM write 观测默认关闭且分析未使用）
#
#  用法：
#    bash tools/start_collect.sh              # SESSION_ID = YYYYMMDDHHMMSS_PID
#    SCB_SESSION_ID=unique_id bash tools/start_collect.sh my_run_01
#    bash tools/start_collect.sh my_run_01    # 同上，并写入 run_label.txt
#
#  停止：Ctrl+C 或 rm /apollo/data/scb_data/.collect_active
#        停止时会自动记录开始/结束时间并拷贝对应时间段的日志
#        （停止后等待 glog 刷盘，裁剪结束时间默认 +2s，宁可多留也不要少）。
#  分析：python3 tools/trace_analyzer/main.py <SCB_DATA_BASE>/<SESSION_ID>/trace --plots
# ══════════════════════════════════════════════════════════════

SCB_DATA_BASE="${SCB_DATA_BASE:-/apollo/data/scb_data}"
SCB_COLLECT_ACTIVE="${SCB_COLLECT_ACTIVE:-${SCB_DATA_BASE}/.collect_active}"

SESSION_ID=""
OWNED_TRIGGER=""
STOPPED=0
RUN_LABEL=""
TRACE_DIR=""
COLLECT_START_TS=""          # 14 位 YYYYMMDDHHMMSS
COLLECT_END_TS=""            # 14 位 YYYYMMDDHHMMSS
COLLECT_TIME_FILE=""         # 持久化记录开始/结束时间，防止异常退出丢失
LOG_END_PADDING_SEC="${LOG_END_PADDING_SEC:-2}"  # 日志裁剪结束时间向后延长秒数
TRACEFS="${TRACEFS:-}"
if [[ -z "$TRACEFS" ]]; then
    for tracefs_candidate in /sys/kernel/tracing /sys/kernel/debug/tracing; do
        if [[ -e "${tracefs_candidate}/trace_marker" ]] || \
           sudo -n test -e "${tracefs_candidate}/trace_marker" 2>/dev/null; then
            TRACEFS="$tracefs_candidate"
            break
        fi
    done
fi
# Keep a deterministic path for the warning emitted later.  Mounting tracefs
# belongs to the host preflight/formal collector, not to this container-side
# application collector.
TRACEFS="${TRACEFS:-/sys/kernel/tracing}"
KERNEL_MARKER_AVAILABLE=1
SCB_ROOTCAUSE_TMPFS="${SCB_ROOTCAUSE_TMPFS:-0}"
SCB_ROOTCAUSE_TMPFS_DIR="${SCB_ROOTCAUSE_TMPFS_DIR:-/dev/shm}"
APP_LIVE_DIR=""

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

log_info() { echo -e "${GREEN}[INFO]${NC}  $(date +%H:%M:%S)  $1"; }
log_warn() { echo -e "${YELLOW}[WARN]${NC}  $(date +%H:%M:%S)  $1"; }
log_step() { echo -e "\n${CYAN}══ $1 ══${NC}"; }

# Write application-collector boundaries into the same native ftrace marker
# buffer as the OS root-cause collector.  sudo -n deliberately never prompts in a timing
# sensitive path; run `sudo -v` once before the experiment.
emit_kernel_marker() {
    local marker="$1"
    local detail="${2:-}"
    [[ "$KERNEL_MARKER_AVAILABLE" -eq 1 ]] || return 0
    if ! sudo -n test -e "${TRACEFS}/trace_marker" 2>/dev/null; then
        KERNEL_MARKER_AVAILABLE=0
        log_warn "trace_marker 不存在；应用/内核公共时间锚点不可用"
        return 0
    fi
    local payload
    local mono_ns
    mono_ns="$(python3 -c 'import time; print(time.monotonic_ns())' 2>/dev/null || printf 'unavailable')"
    payload="APOLLO_APP session=${SESSION_ID} marker=${marker} shell_pid=$$ mono_ns=${mono_ns} realtime_ns=$(date +%s%N) detail=${detail}"
    if ! printf '%s\n' "$payload" | sudo -n tee "${TRACEFS}/trace_marker" >/dev/null 2>&1; then
        KERNEL_MARKER_AVAILABLE=0
        log_warn "写 trace_marker 失败；请在采集前运行 sudo -v"
    fi
}

finalize_tmpfs_session() {
    local session="$1"
    if [[ ! "$session" =~ ^[A-Za-z0-9_-]+$ ]]; then
        log_warn "非法 SESSION_ID: $session"
        return 1
    fi
    local session_path="${SCB_DATA_BASE}/${session}"
    if [[ ! -L "$session_path" ]]; then
        log_warn "不是待落盘的rootcause会话符号链接: $session_path"
        return 1
    fi
    local live
    live="$(readlink -f -- "$session_path")"
    case "$live" in
        "${SCB_ROOTCAUSE_TMPFS_DIR}"/apollo_app_"${session}"_*) ;;
        *)
            log_warn "拒绝处理非预期tmpfs路径: $live"
            return 1
            ;;
    esac
    [[ -d "$live" ]] || { log_warn "tmpfs会话不存在: $live"; return 1; }

    local final_tmp="${SCB_DATA_BASE}/.${session}.finalizing.$$"
    [[ ! -e "$final_tmp" ]] || { log_warn "临时落盘目录已存在: $final_tmp"; return 1; }
    mkdir "$final_tmp" || return 1
    log_info "OS perf停止后开始落盘应用数据：$live → $session_path"
    if ! cp -a -- "$live/." "$final_tmp/"; then
        log_warn "复制失败；tmpfs原始数据和会话符号链接均保留"
        find "$final_tmp" -depth -delete 2>/dev/null || true
        return 1
    fi
    local src_stats dst_stats
    src_stats="$(find "$live" -type f -printf '%s\n' | awk '{n+=1; b+=$1} END {print n+0 ":" b+0}')"
    dst_stats="$(find "$final_tmp" -type f -printf '%s\n' | awk '{n+=1; b+=$1} END {print n+0 ":" b+0}')"
    [[ -f "$final_tmp/collect_time.txt" && "$src_stats" == "$dst_stats" ]] || {
        log_warn "复制校验失败：source=${src_stats} destination=${dst_stats}；保留tmpfs原始数据"
        find "$final_tmp" -depth -delete 2>/dev/null || true
        return 1
    }
    rm -f -- "$session_path" || return 1
    mv -- "$final_tmp" "$session_path" || return 1

    # live has already been strictly checked against the dedicated prefix.
    # `find -delete` avoids a broad recursive rm target.
    find "$live" -depth -delete 2>/dev/null || \
        log_warn "最终目录已落盘，但tmpfs清理不完整，请手工检查: $live"
    log_info "应用rootcause数据已落盘：$session_path"
}

# 统计某目录下 *.csv shard 数量与总行数（不含表头时仍用 wc -l 近似）
summarize_csv_dir() {
    local label="$1"
    local dir="$2"
    if [[ ! -d "$dir" ]]; then
        log_warn "${label}：目录不存在（模块可能未启动或无打点）"
        return
    fi
    local shards files lines
    shards=$(find "$dir" -maxdepth 1 -name '*.csv' 2>/dev/null | wc -l)
    shards=${shards// /}
    if [[ "$shards" -eq 0 ]]; then
        log_warn "${label}：0 个 CSV shard"
        return
    fi
    files=$(find "$dir" -maxdepth 1 -name '*.csv' -print0 | xargs -0 wc -l 2>/dev/null | tail -n 1)
    lines=$(echo "$files" | awk '{print $1}')
    log_info "${label}：${shards} 个 shard，合计约 ${lines} 行"
}

add_seconds_to_ts() {
    local ts="$1"
    local secs="$2"
    local epoch
    epoch=$(date -d "${ts:0:4}-${ts:4:2}-${ts:6:2} ${ts:8:2}:${ts:10:2}:${ts:12:2}" +%s)
    date -d "@$((epoch + secs))" +%Y%m%d%H%M%S
}

stop_collect() {
    [[ "$STOPPED" -eq 1 ]] && return
    STOPPED=1
    emit_kernel_marker "APPLICATION_STOP_REQUESTED" "run_label=${RUN_LABEL}"
    if [[ -n "$OWNED_TRIGGER" && "$SCB_COLLECT_ACTIVE" -ef "$OWNED_TRIGGER" ]] &&
       [[ "$(cat "$SCB_COLLECT_ACTIVE" 2>/dev/null)" == "$SESSION_ID" ]]; then
        rm -f "$SCB_COLLECT_ACTIVE"
    fi
    [[ -n "$OWNED_TRIGGER" ]] && rm -f "$OWNED_TRIGGER"

    # 记录结束时间（精确到秒），用于日志拷贝与时间一致性核对
    COLLECT_END_TS="$(date +%Y%m%d%H%M%S)"
    COLLECT_END_LOG_TS="$COLLECT_END_TS"
    if [[ "$LOG_END_PADDING_SEC" =~ ^[0-9]+$ && "$LOG_END_PADDING_SEC" -gt 0 ]]; then
        COLLECT_END_LOG_TS="$(add_seconds_to_ts "$COLLECT_END_TS" "$LOG_END_PADDING_SEC")"
    fi
    if [[ -n "$COLLECT_TIME_FILE" ]]; then
        echo "end=${COLLECT_END_TS}" >> "$COLLECT_TIME_FILE"
        echo "end_log=${COLLECT_END_LOG_TS}" >> "$COLLECT_TIME_FILE"
    fi
    emit_kernel_marker "APPLICATION_DATA_WINDOW_END" "end=${COLLECT_END_TS}"

    if [[ "$LOG_END_PADDING_SEC" =~ ^[0-9]+$ && "$LOG_END_PADDING_SEC" -gt 0 ]]; then
        log_info "等待 ${LOG_END_PADDING_SEC}s，让 Apollo glog 刷盘..."
        sleep "$LOG_END_PADDING_SEC"
    fi

    log_info "触发文件已删除，落盘停止"
    if [[ "$COLLECT_END_LOG_TS" != "$COLLECT_END_TS" ]]; then
        log_info "采集时间段：${COLLECT_START_TS:0:8}-${COLLECT_START_TS:8:6} → ${COLLECT_END_TS:0:8}-${COLLECT_END_TS:8:6}（日志裁剪至 ${COLLECT_END_LOG_TS:0:8}-${COLLECT_END_LOG_TS:8:6}）"
    else
        log_info "采集时间段：${COLLECT_START_TS:0:8}-${COLLECT_START_TS:8:6} → ${COLLECT_END_TS:0:8}-${COLLECT_END_TS:8:6}"
    fi
    log_info "会话目录：${SCB_DATA_BASE}/${SESSION_ID}/"
    log_info "Trace 目录：${TRACE_DIR}/"
    log_info "Log  目录：${SCB_DATA_BASE}/${SESSION_ID}/log/"
    echo ""

    if [[ ! -d "$TRACE_DIR" ]]; then
        log_warn "Trace 目录不存在，请确认各模块已编译打点且进程曾运行"
        print_next_analysis_hint
        return
    fi

    log_step "落盘摘要（e2e_trace_v3）"
    summarize_csv_dir "events/" "${TRACE_DIR}/events"
    summarize_csv_dir "message_context/" "${TRACE_DIR}/message_context"
    summarize_csv_dir "fusion_inputs/" "${TRACE_DIR}/fusion_inputs"
    summarize_csv_dir "trace_anchor/" "${TRACE_DIR}/trace_anchor"

    # 旧版根目录宽表仅提示，不再作为验收依据
    local legacy=0
    for f in "${TRACE_DIR}"/*.csv; do
        [[ -f "$f" ]] || continue
        legacy=1
        log_warn "发现 legacy 宽表 $(basename "$f")，分析请用 events/ 或 trace_analyzer"
        break
    done

    # 按采集时间段拷贝 Apollo 日志到 scb_data/<SESSION_ID>/log
    copy_logs_by_time_window

    print_next_analysis_hint
}

# 调用 copy_apollo_logs_by_time.sh 拷贝采集时间段内的日志
copy_logs_by_time_window() {
    if [[ -z "$COLLECT_START_TS" || -z "$COLLECT_END_TS" ]]; then
        log_warn "开始/结束时间为空，跳过日志拷贝"
        return
    fi
    
    # 复制 Apollo 日志
    local script
    script="$(dirname "${BASH_SOURCE[0]}")/copy_apollo_logs_by_time.sh"
    if [[ ! -f "$script" ]]; then
        log_warn "未找到日志拷贝脚本：$script，跳过"
        return
    fi
    log_step "拷贝采集时间段内的 Apollo 日志"
    # 输出目录传 scb_data 根目录，脚本内部会加上 <SESSION_ID>/log
    # copy 脚本内部会对 END 再延长 LOG_END_PADDING_SEC；此处传原始 end 即可
    if ! LOG_END_PADDING_SEC="$LOG_END_PADDING_SEC" bash "$script" "$COLLECT_START_TS" "$COLLECT_END_TS" \
            "${APOLLO_LOG_SRC_DIR:-/apollo/data/log}" \
            "${SCB_DATA_BASE}/${SESSION_ID}"; then
        log_warn "日志拷贝过程中出现错误（详见上方输出）"
    fi
    
    # 复制 Carla 碰撞日志（完全不影响主流程）
    local carla_script
    carla_script="$(dirname "${BASH_SOURCE[0]}")/copy_carla_log.sh"
    if [[ -f "$carla_script" ]]; then
        log_step "Carla 碰撞日志收集"
        # 使用 set +e 确保即使这个脚本有问题也不会终止主程序
        (
            set +e
            bash "$carla_script" --session "$SESSION_ID" \
                --start "$COLLECT_START_TS" --end "$COLLECT_END_LOG_TS"
            # 忽略退出码
            true
        )
    else
        log_warn "未找到 Carla 日志拷贝脚本：$carla_script，跳过碰撞日志收集"
    fi
}

print_next_analysis_hint() {
    echo ""
    log_step "采集完成"
    echo -e "${CYAN}  SESSION_ID :${NC} ${SESSION_ID}"
    if [[ -n "$RUN_LABEL" ]]; then
        echo -e "${CYAN}  Run Label  :${NC} ${RUN_LABEL}"
    fi
    echo -e "${CYAN}  Trace 目录 :${NC} ${TRACE_DIR}"
    echo ""
    echo -e "${GREEN}  # trace 分析${NC}"
    echo "  python3 tools/trace_analyzer/main.py \"${TRACE_DIR}\" --plots"
    if [[ "$SCB_ROOTCAUSE_TMPFS" == "1" ]]; then
        echo ""
        echo -e "${YELLOW}  应用数据仍在tmpfs；先等待OS rootcause采集器完全停止，再执行：${NC}"
        echo "  SCB_DATA_BASE=\"${SCB_DATA_BASE}\" bash \"${BASH_SOURCE[0]}\" --finalize-only \"${SESSION_ID}\""
    fi
    echo ""
}

cleanup() {
    echo ""
    log_warn "检测到手动停止，结束采集"
    if [[ -n "$SESSION_ID" ]]; then
        stop_collect
    else
        log_warn "采集尚未初始化；未删除外部触发文件"
    fi
    exit 0
}

# ════════════════════════════════════════════════════════════
#  开始采集
# ════════════════════════════════════════════════════════════
if [[ "${1:-}" == "--finalize-only" ]]; then
    [[ -n "${2:-}" ]] || { log_warn "用法: $0 --finalize-only SESSION_ID"; exit 1; }
    finalize_tmpfs_session "$2"
    exit $?
fi

log_step "开始 perf_trace 采集"

mkdir -p "$SCB_DATA_BASE" || exit 1
SESSION_ID="${SCB_SESSION_ID:-$(date +%Y%m%d%H%M%S)_$$}"
if [[ ! "$SESSION_ID" =~ ^[A-Za-z0-9_-]+$ ]]; then
    log_warn "非法 SESSION_ID"; exit 1
fi
RUN_LABEL="${1:-}"
# Atomic session creation refuses old sessions and concurrent starters.  In
# rootcause mode the visible session path is a symlink into tmpfs so Apollo's
# CSV shards cannot generate NVMe interrupts during the measurement window.
if [[ "$SCB_ROOTCAUSE_TMPFS" == "1" ]]; then
    [[ -d "$SCB_ROOTCAUSE_TMPFS_DIR" ]] || { log_warn "tmpfs目录不存在"; exit 1; }
    [[ ! -e "${SCB_DATA_BASE}/${SESSION_ID}" && ! -L "${SCB_DATA_BASE}/${SESSION_ID}" ]] || {
        log_warn "会话路径已存在，拒绝复用"; exit 1;
    }
    APP_LIVE_DIR="$(mktemp -d "${SCB_ROOTCAUSE_TMPFS_DIR}/apollo_app_${SESSION_ID}_XXXXXX")" || exit 1
    chmod 700 "$APP_LIVE_DIR"
    ln -s "$APP_LIVE_DIR" "${SCB_DATA_BASE}/${SESSION_ID}" || exit 1
    # Keep the hard-link ownership token on the same filesystem as
    # .collect_active; the session itself intentionally lives on tmpfs.
    OWNED_TRIGGER="${SCB_DATA_BASE}/.${SESSION_ID}.trigger_owner"
else
    if ! mkdir "${SCB_DATA_BASE}/${SESSION_ID}"; then
        log_warn "会话目录已存在，拒绝复用"; exit 1
    fi
    OWNED_TRIGGER="${SCB_DATA_BASE}/${SESSION_ID}/.trigger_owner"
fi
printf '%s\n' "$SESSION_ID" > "$OWNED_TRIGGER" || exit 1
TRACE_DIR="${SCB_DATA_BASE}/${SESSION_ID}/trace"
mkdir -p "${TRACE_DIR}"/{events,message_context,fusion_inputs,trace_anchor,prediction_worker_events} || { rm -f "$OWNED_TRIGGER"; exit 1; }

if [[ -n "$RUN_LABEL" ]]; then
    echo "$RUN_LABEL" > "${SCB_DATA_BASE}/${SESSION_ID}/run_label.txt" || { rm -f "$OWNED_TRIGGER"; exit 1; }
fi

# 记录开始时间（精确到秒），作为日志拷贝的时间段起点
COLLECT_START_TS="$(date +%Y%m%d%H%M%S)"
COLLECT_TIME_FILE="${SCB_DATA_BASE}/${SESSION_ID}/collect_time.txt"
echo "start=${COLLECT_START_TS}" > "$COLLECT_TIME_FILE" || { rm -f "$OWNED_TRIGGER"; exit 1; }

# On unexpected shell exit, release only this session's inode/content.
exit_cleanup() {
    if [[ -n "$OWNED_TRIGGER" && "$SCB_COLLECT_ACTIVE" -ef "$OWNED_TRIGGER" ]] &&
       [[ "$(cat "$SCB_COLLECT_ACTIVE" 2>/dev/null)" == "$SESSION_ID" ]]; then
        rm -f "$SCB_COLLECT_ACTIVE"
    fi
    [[ -n "$OWNED_TRIGGER" ]] && rm -f "$OWNED_TRIGGER"
}
trap exit_cleanup EXIT
trap cleanup SIGINT SIGTERM
if ! ln "$OWNED_TRIGGER" "$SCB_COLLECT_ACTIVE"; then
    rm -f "$OWNED_TRIGGER"
    echo "failed=trigger_conflict" >> "$COLLECT_TIME_FILE"
    log_warn "触发文件已存在，拒绝覆盖；会话目录保留失败记录"; exit 1
fi
echo "APPLICATION_READY SESSION_ID=$SESSION_ID"
emit_kernel_marker "APPLICATION_READY" "run_label=${RUN_LABEL} trace_dir=${TRACE_DIR}"
echo "kernel_marker_ready=${KERNEL_MARKER_AVAILABLE}" >> "$COLLECT_TIME_FILE"

trap cleanup SIGINT SIGTERM

log_info "SESSION_ID：${SESSION_ID}"
log_info "采集开始时间：${COLLECT_START_TS:0:8}-${COLLECT_START_TS:8:6}"
if [[ -n "$RUN_LABEL" ]]; then
    log_info "Run Label：${RUN_LABEL}"
fi
log_info "触发文件：${SCB_COLLECT_ACTIVE}"
log_info "Trace 目录：${TRACE_DIR}/"
log_info "Schema：events/ + message_context/ + fusion_inputs/ + trace_anchor/"
log_info "内核公共标记：${TRACEFS}/trace_marker（session=${SESSION_ID}）"
if [[ "$SCB_ROOTCAUSE_TMPFS" == "1" ]]; then
    log_info "应用实时写入位于tmpfs：${APP_LIVE_DIR}"
    log_warn "停止应用采集后不要立刻落盘；等待OS perf停止，再执行提示的 --finalize-only 命令"
fi
log_warn "不检查 channel、不自动停止；可先启模块再开采集"
log_warn "按 Ctrl+C 停止，或另开终端：rm ${SCB_COLLECT_ACTIVE}"
echo ""

SECONDS_ELAPSED=0
while true; do
    if [[ ! "$SCB_COLLECT_ACTIVE" -ef "$OWNED_TRIGGER" ]] || [[ "$(cat "$SCB_COLLECT_ACTIVE" 2>/dev/null)" != "$SESSION_ID" ]]; then
        log_warn "检测到触发文件已删除，结束采集"
        break
    fi
    echo -ne "\r  采集中... 已运行 ${SECONDS_ELAPSED}s   按 Ctrl+C 停止   "
    sleep 1
    SECONDS_ELAPSED=$((SECONDS_ELAPSED + 1))
done
stop_collect
