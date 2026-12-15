#!/usr/bin/env bash
# Apollo 启动早期执行：默认先放权 tracefs，再配置 trace + sched 事件 + ring buffer。
# 供 SHM 慢写 marker（WriteSlowMarker）与 watch_trace.py 使用。
# 需要 root 或对 tracing 已具备写权限（见 setup_ftrace_perm.sh）。
#
# 环境变量：
#   SKIP_FTRACE_PERM=1  跳过 setup_ftrace_perm.sh（仅自行保证 tracefs 已挂载且可写）

set -euo pipefail

TRACE_DIR="${TRACE_DIR:-/sys/kernel/tracing}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${SKIP_FTRACE_PERM:-0}" != "1" ]]; then
  echo "[init_ftrace_sched] [0/5] setup_ftrace_perm.sh（设置 SKIP_FTRACE_PERM=1 可跳过）"
  bash "$SCRIPT_DIR/setup_ftrace_perm.sh"
elif [[ ! -d "$TRACE_DIR" ]]; then
  echo "[init_ftrace_sched] SKIP_FTRACE_PERM=1：尝试挂载 tracefs"
  mkdir -p "$TRACE_DIR" 2>/dev/null || true
  if ! mountpoint -q "$TRACE_DIR" 2>/dev/null; then
    mount -t tracefs nodev "$TRACE_DIR" || {
      echo "[init_ftrace_sched] ERROR: cannot mount tracefs at $TRACE_DIR" >&2
      exit 1
    }
  fi
fi

cd "$TRACE_DIR"

echo "[init_ftrace_sched] [1/5] tracing_off + clear"
echo 0 > tracing_on
echo > trace
echo nop > current_tracer
echo > set_event_pid
echo global > trace_clock

echo "[init_ftrace_sched] [2/5] sched events"
echo 1 > events/sched/sched_switch/enable
echo 1 > events/sched/sched_waking/enable
echo 1 > events/sched/sched_wakeup/enable

echo "[init_ftrace_sched] [3/5] buffer 65536 kb"
echo 65536 > buffer_size_kb

echo "[init_ftrace_sched] [4/5] tracing_on"
echo 1 > tracing_on

echo "[init_ftrace_sched] done: tracing_on=1 buffer_kb=65536 clock=global events=sched_switch,sched_waking,sched_wakeup"
