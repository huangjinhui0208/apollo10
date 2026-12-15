#!/usr/bin/env bash
# 停掉所有分析任务，只保留 060700804test9 的 case_compare
# 用法: bash tools/perf/stop_all_except_test9_case_compare.sh

set -euo pipefail

KEEP_RUN="060700804test9"
KEEP_MARKER="perf_trace/${KEEP_RUN}/analysis/tables"

echo "保留: ${KEEP_RUN} 的 compare_detection_cases.py"
echo "停止其余 trace_analyzer / case_compare / analyze_*.sh"
echo ""

stopped=0

while IFS= read -r line; do
  pid="${line%% *}"
  cmd="${line#* }"
  [[ -z "$pid" ]] && continue

  if [[ "$cmd" == *"compare_detection_cases.py"* ]]; then
    if [[ "$cmd" == *"${KEEP_MARKER}"* ]]; then
      echo "[keep]  pid=$pid  test9 case_compare"
      continue
    fi
    echo "[kill] pid=$pid  case_compare (not test9)"
    kill "$pid" 2>/dev/null || true
    stopped=$((stopped + 1))
    continue
  fi

  if [[ "$cmd" == *"trace_analyzer/main.py"* ]] \
     || [[ "$cmd" == *"analyze_008_recommended.sh"* ]] \
     || [[ "$cmd" == *"analyze_007_recommended.sh"* ]] \
     || [[ "$cmd" == *"analyze_008_test8_test9.sh"* ]] \
     || [[ "$cmd" == *"tools/perf/run.sh analyze"* ]]; then
    echo "[kill] pid=$pid  $cmd"
    kill "$pid" 2>/dev/null || true
    stopped=$((stopped + 1))
  fi
done < <(pgrep -af "trace_analyzer|compare_detection|analyze_008|analyze_007|tools/perf/run.sh analyze" 2>/dev/null | grep -v stop_all_except || true)

sleep 1

echo ""
echo "当前剩余相关进程:"
pgrep -af "trace_analyzer|compare_detection|analyze_008|analyze_007" 2>/dev/null | grep -v stop_all_except || echo "  (无)"
echo ""
echo "已发送停止信号 ${stopped} 个进程。"
echo "test9 case_compare 完成后查看:"
echo "  data/perf_trace/${KEEP_RUN}/analysis/case_compare/case_compare_summary.md"
