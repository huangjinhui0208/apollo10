#!/usr/bin/env bash
# 共享：trace 时延分析（trace_analyzer）
# 环境变量:
#   TRACE_ONLY=1     只跑 trace，跳过 case_compare（默认 1）
#   RUN_CASE_COMPARE=1  显式开启 case_compare
#   SKIP_PLOTS=1     跳过出图，加快 trace 分析

perf_resolve_paths() {
  PERF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  TOOLS_DIR="$(cd "${PERF_DIR}/.." && pwd)"
  WS_DIR="$(cd "${TOOLS_DIR}/.." && pwd)"
  if [[ -z "${DATA_BASE:-}" ]]; then
    if [[ -d "${WS_DIR}/data/perf_trace" ]]; then
      DATA_BASE="${WS_DIR}/data/perf_trace"
    else
      DATA_BASE="/media/ssd/apollonew/data/perf_trace"
    fi
  fi
}

perf_check_python_deps() {
  if python3 -c "import pandas, numpy, matplotlib" 2>/dev/null; then
    return 0
  fi
  echo "error: 缺少 trace 分析依赖 (pandas / numpy / matplotlib)" >&2
  echo "  pip3 install -r tools/perf/requirements.txt" >&2
  exit 1
}

perf_trace_analyze_one() {
  local run_id="$1"
  local period_ms="$2"
  local run_dir="${DATA_BASE}/${run_id}"

  if [[ ! -d "${run_dir}" ]]; then
    echo "error: 目录不存在: ${run_dir}" >&2
    return 1
  fi
  if [[ -f "${run_dir}/analysis/summary.md" && "${FORCE_TRACE:-0}" != "1" ]]; then
    echo "=== 跳过 ${run_id}（已有 summary.md）==="
    return 0
  fi

  echo "=== trace 分析 ${run_id} (sensor=${period_ms}ms) ==="
  local plot_args=(--debug)
  if [[ "${SKIP_PLOTS:-0}" != "1" ]]; then
    plot_args+=(--plots)
  fi

  python3 "${TOOLS_DIR}/trace_analyzer/main.py" "${run_dir}" \
    --period-ms "sensor=${period_ms}" \
    --deadline-factor 1.0 \
    "${plot_args[@]}"

  if [[ "${RUN_CASE_COMPARE:-0}" == "1" && "${TRACE_ONLY:-1}" != "1" ]]; then
    echo "=== case_compare ${run_id} ==="
    python3 "${PERF_DIR}/compare_detection_cases.py" \
      --tables-dir "${run_dir}/analysis/tables" \
      --sensor-period-ms "${period_ms}" \
      --out-dir "${run_dir}/analysis/case_compare" \
      --debug-dir "${run_dir}/analysis/debug"
  fi

  echo "完成: ${run_dir}/analysis/summary.md"
  echo ""
}
