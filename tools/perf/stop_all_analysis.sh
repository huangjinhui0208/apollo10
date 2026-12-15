#!/usr/bin/env bash
# 停掉所有分析任务，优先让 trace 时延分析串行/少量并行跑
# 用法: bash tools/perf/stop_all_analysis.sh

set -euo pipefail

echo "停止所有 trace_analyzer / case_compare / analyze_*.sh ..."
stopped=0

while IFS= read -r line; do
  pid="${line%% *}"
  [[ -z "$pid" ]] && continue
  echo "[kill] pid=$pid"
  kill "$pid" 2>/dev/null || true
  stopped=$((stopped + 1))
done < <(pgrep -af "trace_analyzer|compare_detection|analyze_008|analyze_007|analyze_selected|tools/perf/run.sh analyze" 2>/dev/null \
  | grep -v stop_all_analysis || true)

sleep 1
echo ""
echo "已发送停止信号 ${stopped} 个进程。"
pgrep -af "trace_analyzer|compare_detection|analyze_008|analyze_007" 2>/dev/null | grep -v stop_all || echo "  (无剩余进程)"
