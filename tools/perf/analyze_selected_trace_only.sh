#!/usr/bin/env bash
# 11 个选用 run — 只跑 trace 时延分析（跳过已有 summary.md）
# 用法:
#   bash tools/perf/analyze_selected_trace_only.sh        # 串行补跑全部未完成
#   bash tools/perf/analyze_selected_trace_only.sh 1      # 008 未完成（终端1）
#   bash tools/perf/analyze_selected_trace_only.sh 2      # 007 未完成（终端2）
#   SKIP_PLOTS=1 bash tools/perf/analyze_selected_trace_only.sh   # 更快，不出图

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=analyze_common.sh
source "${SCRIPT_DIR}/analyze_common.sh"

perf_resolve_paths
perf_check_python_deps

TRACE_ONLY=1
RUN_CASE_COMPARE=0

# 008 — 80ms
RUNS_008=(
  060700804test1
  060700804test4
  060800804test3
  060800804test4
  060700804test3
  060700804test8
  060700804test9
)

# 007 — 70ms
RUNS_007=(
  060700704test1
  060700704test3
  060700704test5
  060800704test1
)

run_list() {
  local period_ms="$1"
  shift
  local run
  for run in "$@"; do
    perf_trace_analyze_one "${run}" "${period_ms}"
  done
}

case "${1:-all}" in
  1|008)
    echo "=== 008 批次 trace-only (80ms) ==="
    run_list 80 "${RUNS_008[@]}"
    ;;
  2|007)
    echo "=== 007 批次 trace-only (70ms) ==="
    run_list 70 "${RUNS_007[@]}"
    ;;
  all|"")
    echo "=== 全部选用 run — trace-only ==="
    run_list 80 "${RUNS_008[@]}"
    run_list 70 "${RUNS_007[@]}"
    ;;
  *)
    if [[ "$1" == 060700704* ]]; then
      perf_trace_analyze_one "$1" 70
    else
      perf_trace_analyze_one "$1" 80
    fi
    ;;
esac

echo "trace 时延分析完成。查看: ${DATA_BASE}/<run_id>/analysis/summary.md"
echo "case_compare 稍后再跑: RUN_CASE_COMPARE=1 bash tools/perf/analyze_008_recommended.sh <run_id>"
