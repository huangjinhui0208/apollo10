#!/usr/bin/env bash
# 008 (80ms) 推荐批次
# 默认只跑 trace 时延分析；case_compare 需显式开启:
#   RUN_CASE_COMPARE=1 bash tools/perf/analyze_008_recommended.sh all
#
# 用法:
#   bash tools/perf/analyze_008_recommended.sh          # trace-only 串行 6 个
#   bash tools/perf/analyze_008_recommended.sh 1        # 终端 1
#   bash tools/perf/analyze_008_recommended.sh 060700804test9

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=analyze_common.sh
source "${SCRIPT_DIR}/analyze_common.sh"

perf_resolve_paths
perf_check_python_deps

PERIOD=80
TRACE_ONLY="${TRACE_ONLY:-1}"
RUN_CASE_COMPARE="${RUN_CASE_COMPARE:-0}"

RUNS_SUC=(060700804test1 060700804test4 060800804test3)
RUNS_FAIL=(060800804test4 060700804test3 060700804test8)

run_group() {
  local run
  for run in "$@"; do
    perf_trace_analyze_one "${run}" "${PERIOD}"
  done
}

case "${1:-all}" in
  1) run_group "${RUNS_SUC[0]}" "${RUNS_SUC[1]}" ;;
  2) run_group "${RUNS_SUC[2]}" "${RUNS_FAIL[0]}" ;;
  3) run_group "${RUNS_FAIL[1]}" "${RUNS_FAIL[2]}" ;;
  suc) run_group "${RUNS_SUC[@]}" ;;
  fail) run_group "${RUNS_FAIL[@]}" ;;
  all|"") run_group "${RUNS_SUC[@]}" "${RUNS_FAIL[@]}" ;;
  *) perf_trace_analyze_one "$1" "${PERIOD}" ;;
esac

echo "完成。结果: ${DATA_BASE}/<run_id>/analysis/summary.md"
