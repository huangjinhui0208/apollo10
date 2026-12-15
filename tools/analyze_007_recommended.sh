#!/usr/bin/env bash
# 007 (70ms) 推荐批次 — 全部 suc
# 默认只跑 trace 时延分析；case_compare 需显式开启:
#   RUN_CASE_COMPARE=1 bash tools/perf/analyze_007_recommended.sh all
#
# 用法:
#   bash tools/perf/analyze_007_recommended.sh
#   bash tools/perf/analyze_007_recommended.sh 1

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=analyze_common.sh
source "${SCRIPT_DIR}/analyze_common.sh"

perf_resolve_paths
perf_check_python_deps

PERIOD=70
TRACE_ONLY="${TRACE_ONLY:-1}"
RUN_CASE_COMPARE="${RUN_CASE_COMPARE:-0}"

RUNS=(060700704test1 060700704test3 060700704test5 060800704test1)

run_group() {
  local run
  for run in "$@"; do
    perf_trace_analyze_one "${run}" "${PERIOD}"
  done
}

case "${1:-all}" in
  1) run_group "${RUNS[0]}" "${RUNS[1]}" ;;
  2) run_group "${RUNS[2]}" "${RUNS[3]}" ;;
  all|"") run_group "${RUNS[@]}" ;;
  *) perf_trace_analyze_one "$1" "${PERIOD}" ;;
esac

echo "完成。结果: ${DATA_BASE}/<run_id>/analysis/summary.md"
