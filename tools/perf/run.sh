#!/usr/bin/env bash
# ══════════════════════════════════════════════════════════════
#  Apollo 10 检测性能分析 — 简化入口（3 条命令搞定）
#
#  终端 1 — 启动资源监听（开一次，一直挂着）：
#    bash tools/perf/run.sh watch
#
#  终端 2 — 采 trace（与原来一样，Ctrl+C 停）：
#    bash tools/perf/run.sh trace sim_60ms_01
#
#  采完后 — 一键分析（trace + 案例对比 + 资源汇总）：
#    bash tools/perf/run.sh analyze sim_60ms_01 60
#    bash tools/perf/run.sh analyze sim_70ms_01 70
# ══════════════════════════════════════════════════════════════

set -euo pipefail

PERF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TOOLS_DIR="$(cd "${PERF_DIR}/.." && pwd)"
WS_DIR="$(cd "${TOOLS_DIR}/.." && pwd)"

DATA_BASE="${DATA_BASE:-/apollo/data/perf_trace}"
RESOURCE_ROOT="${RESOURCE_ROOT:-${DATA_BASE}/resource}"
MARKER="${MARKER:-${DATA_BASE}/.collect_active}"

GREEN='\033[0;32m'
CYAN='\033[0;36m'
YELLOW='\033[1;33m'
NC='\033[0m'

usage() {
    cat <<EOF
用法（在 apollo 工作区根目录执行）：

  bash tools/perf/run.sh watch
      后台监听 .collect_active，自动采 pidstat + tegrastats
      （与 trace 采集联动，开一次即可）

  bash tools/perf/run.sh trace [run_id]
      开始 perf_trace 采集（等同 tools/start_collect.sh）
      例：bash tools/perf/run.sh trace sim_60ms_01

  bash tools/perf/run.sh analyze <run_id> <period_ms>
      一键分析：trace_analyzer + 成功/失败对比 + 资源汇总
      例：bash tools/perf/run.sh analyze sim_60ms_01 60

  bash tools/perf/run.sh resource <run_id>
      查某个 trace run 对应的 resource 目录
      例：bash tools/perf/run.sh resource sim_60ms_01

  bash tools/perf/run.sh analyze-all <period_ms> [glob]
      批量分析多个 run（默认 glob: ${DATA_BASE}/sim_*）
      例：bash tools/perf/run.sh analyze-all 60 'sim_60ms_*'

环境变量（一般不用改）：
  DATA_BASE=${DATA_BASE}
  RESOURCE_ROOT=${RESOURCE_ROOT}
EOF
}

log()  { echo -e "${GREEN}[perf]${NC} $*"; }
step() { echo -e "\n${CYAN}── $* ──${NC}"; }

find_resource_dir() {
    local trace_run_id="$1"
    local link="${RESOURCE_ROOT}/by_trace/${trace_run_id}"
    local index="${RESOURCE_ROOT}/run_index.csv"
    local run_dir meta

    if [[ -L "$link" || -d "$link" ]]; then
        readlink -f "$link" 2>/dev/null || realpath "$link" 2>/dev/null || echo "$link"
        return 0
    fi

    if [[ -f "$index" ]]; then
        run_dir=$(awk -F, -v id="$trace_run_id" '
            NR > 1 && $2 == id { print $5; exit }
        ' "$index")
        if [[ -n "$run_dir" && -d "$run_dir" ]]; then
            echo "$run_dir"
            return 0
        fi
    fi

    for meta in "${RESOURCE_ROOT}"/*/meta.txt; do
        [[ -f "$meta" ]] || continue
        if grep -q "^marker_run_id=${trace_run_id}$" "$meta" 2>/dev/null; then
            dirname "$meta"
            return 0
        fi
    done
    return 1
}

link_resource_to_trace() {
    local trace_run_id="$1"
    local trace_analysis_dir="$2"
    local resource_dir

    if ! resource_dir=$(find_resource_dir "$trace_run_id"); then
        log "未找到 ${trace_run_id} 对应的 resource（需先跑 watch 再采 trace）"
        return 1
    fi

    mkdir -p "${trace_analysis_dir}"
    {
        echo "trace_run_id=${trace_run_id}"
        echo "resource_dir=${resource_dir}"
        echo "resource_run_id=$(basename "${resource_dir}")"
        echo "linked_at=$(date -Iseconds 2>/dev/null || date)"
    } > "${trace_analysis_dir}/resource_link.txt"

    ln -sfn "${resource_dir}" "${trace_analysis_dir}/resource"
    log "resource 已关联 -> ${trace_analysis_dir}/resource"
    log "  原始目录: ${resource_dir}"
    return 0
}

cmd_resource() {
    local trace_run_id="${1:-}"
    if [[ -z "$trace_run_id" ]]; then
        echo "error: 需要 trace run_id" >&2
        echo "  例: bash tools/perf/run.sh resource sim_60ms_01" >&2
        exit 1
    fi

    local resource_dir
    if resource_dir=$(find_resource_dir "$trace_run_id"); then
        step "trace run: ${trace_run_id}"
        echo "  resource 目录: ${resource_dir}"
        echo "  快捷路径:    ${RESOURCE_ROOT}/by_trace/${trace_run_id}"
        if [[ -f "${resource_dir}/meta.txt" ]]; then
            echo ""
            echo "  meta.txt:"
            sed 's/^/    /' "${resource_dir}/meta.txt"
        fi
    else
        echo "未找到 trace run「${trace_run_id}」对应的 resource。" >&2
        echo "" >&2
        echo "请确认：" >&2
        echo "  1. 采 trace 前已启动: bash tools/perf/run.sh watch" >&2
        echo "  2. trace 是用 run.sh trace ${trace_run_id} 启动的（marker 里写了 run_id）" >&2
        echo "  3. 查看全部映射: cat ${RESOURCE_ROOT}/run_index.csv" >&2
        exit 1
    fi
}

cmd_watch() {
    step "启动资源采集监听"
    log "marker=${MARKER}"
    log "输出目录=${RESOURCE_ROOT}/YYYYMMDD_HHMMSS/"
    log "按 Ctrl+C 停止监听"
    echo ""
    MARKER="$MARKER" OUT_ROOT="$RESOURCE_ROOT" \
        bash "${PERF_DIR}/collect_resource_with_trace.sh"
}

cmd_trace() {
    step "开始 perf_trace 采集"
    bash "${TOOLS_DIR}/start_collect.sh" "${1:-}"
}

cmd_analyze_one() {
    local run_id="$1"
    local period_ms="$2"
    local run_dir="${DATA_BASE}/${run_id}"

    if [[ ! -d "${run_dir}" ]]; then
        echo "error: run 目录不存在: ${run_dir}" >&2
        return 1
    fi

    step "分析 ${run_id}（sensor period=${period_ms}ms）"

    log "1/3 trace_analyzer ..."
    python3 "${TOOLS_DIR}/trace_analyzer/main.py" "${run_dir}" \
        --period-ms "sensor=${period_ms}" \
        --deadline-factor 1.0 \
        --plots --debug

    log "2/3 成功/失败案例对比 ..."
    python3 "${PERF_DIR}/compare_detection_cases.py" \
        --tables-dir "${run_dir}/analysis/tables" \
        --sensor-period-ms "${period_ms}" \
        --out-dir "${run_dir}/analysis/case_compare" \
        --debug-dir "${run_dir}/analysis/debug"

    log "3/3 资源汇总 ..."
    python3 "${PERF_DIR}/parse_resource_summary.py" \
        --resource-root "${RESOURCE_ROOT}" \
        --out-dir "${RESOURCE_ROOT}/analysis"

    link_resource_to_trace "${run_id}" "${run_dir}/analysis" || true

    echo ""
    step "完成 — 先看这些文件"
    echo "  ${run_dir}/analysis/summary.md"
    echo "  ${run_dir}/analysis/case_compare/case_compare_summary.md"
    echo "  ${run_dir}/analysis/resource_link.txt          # trace ↔ resource 对应关系"
    echo "  ${run_dir}/analysis/resource/                  # 软链到 resource 原始目录"
    echo "  ${RESOURCE_ROOT}/analysis/trace_resource_map.csv  # 全部 run 对照表"
    echo ""
}

cmd_analyze() {
    if [[ $# -lt 2 ]]; then
        echo "error: 需要 run_id 和 period_ms" >&2
        echo "  例: bash tools/perf/run.sh analyze sim_60ms_01 60" >&2
        exit 1
    fi
    cmd_analyze_one "$1" "$2"
}

cmd_analyze_all() {
    local period_ms="$1"
    local pattern="${2:-${DATA_BASE}/sim_*}"
    local dir failed=0 count=0

    shopt -s nullglob
    for dir in ${pattern}; do
        [[ -d "$dir" ]] || continue
        count=$((count + 1))
        cmd_analyze_one "$(basename "$dir")" "$period_ms" || failed=$((failed + 1))
    done
    shopt -u nullglob

    if [[ "$count" -eq 0 ]]; then
        echo "error: 未找到匹配的 run: ${pattern}" >&2
        exit 1
    fi
    log "批量完成: ${count} 个 run, 失败 ${failed} 个"
}

main() {
    local cmd="${1:-help}"
    shift || true

    case "$cmd" in
        watch)       cmd_watch "$@" ;;
        trace|collect) cmd_trace "$@" ;;
        analyze)     cmd_analyze "$@" ;;
        resource|show) cmd_resource "$@" ;;
        analyze-all|batch) cmd_analyze_all "$@" ;;
        help|-h|--help) usage ;;
        *)
            echo "unknown command: $cmd" >&2
            usage
            exit 1
            ;;
    esac
}

main "$@"
