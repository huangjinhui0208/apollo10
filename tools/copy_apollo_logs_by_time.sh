#!/usr/bin/env bash
set -euo pipefail

# ══════════════════════════════════════════════════════════════
#  按时间段拷贝 Apollo 日志（仅关键模块）
#
#  Apollo 日志文件名格式：module.log.LEVEL.YYYYMMDD-HHMMSS.PID
#  其中时间戳是“进程启动时间”。一个进程启动后会持续往同一文件追加，
#  因此“采集窗口内活跃”的判定为：
#       文件启动时间 ≤ 结束时间  AND  文件最后修改时间 ≥ 开始时间
#
#  复制整文件后，由 trim_glog_by_time.py 严格按行首时间戳裁剪到
#  [开始, 结束] 闭区间：窗口之前的行（含过早的 "Log file created at"）与
#  窗口之后的行均丢弃，不再从文件/进程启动时刻起保留内容。
#
#  结束时间默认向后延长 LOG_END_PADDING_SEC（默认 2 秒），避免 glog 缓冲导致
#  末尾日志被裁掉；宁可多留几秒也不要少。
#
#  用法：
#    bash tools/copy_apollo_logs_by_time.sh <开始时间> <结束时间> [日志源目录] [输出根目录]
#
#  时间格式：14 位 YYYYMMDDHHMMSS（精确到秒），例如 20260526173400
#
#  示例：
#    bash tools/copy_apollo_logs_by_time.sh 20260526173400 20260526174015
#    bash tools/copy_apollo_logs_by_time.sh 20260526173400 20260526174015 /apollo/data/log /apollo/data/scb_data
# ══════════════════════════════════════════════════════════════

# ══════════════════════════════════════════════════════════════
#  关键模块白名单 - 仅复制以下模块的日志
# ══════════════════════════════════════════════════════════════
CRITICAL_MODULES=(
  "planning"       # 规划模块
  # "control"        # 控制模块
  "perception"     # 感知模块
  # "guardian"       # 安全模块
  "prediction"     # 预测模块
  "localization"   # 定位模块
  # "routing"        # 路由模块
  # "map"            # 地图模块
)

usage() {
  echo "用法:"
  echo "  bash tools/copy_apollo_logs_by_time.sh <开始时间> <结束时间> [日志源目录] [输出根目录]"
  echo
  echo "时间格式：14 位 YYYYMMDDHHMMSS（精确到秒），例如 20260526173400"
  echo
  echo "示例:"
  echo "  bash tools/copy_apollo_logs_by_time.sh 20260526173400 20260526174015"
  echo "  bash tools/copy_apollo_logs_by_time.sh 20260526173400 20260526174015 /apollo/data/log /apollo/data/scb_data"
  exit 1
}

if [ $# -lt 2 ]; then
  usage
fi

START_TS="$1"
END_TS_RAW="$2"
LOG_END_PADDING_SEC="${LOG_END_PADDING_SEC:-2}"

add_seconds_to_ts() {
  local ts="$1"
  local secs="$2"
  local epoch
  epoch=$(date -d "${ts:0:4}-${ts:4:2}-${ts:6:2} ${ts:8:2}:${ts:10:2}:${ts:12:2}" +%s)
  date -d "@$((epoch + secs))" +%Y%m%d%H%M%S
}

END_TS="$END_TS_RAW"
if [[ ! "$END_TS_RAW" =~ ^[0-9]{14}$ ]]; then
  echo "错误：结束时间格式必须是 14 位 YYYYMMDDHHMMSS，例如：20260526174015"
  exit 1
fi
if [[ "$LOG_END_PADDING_SEC" =~ ^[0-9]+$ && "$LOG_END_PADDING_SEC" -gt 0 ]]; then
  END_TS="$(add_seconds_to_ts "$END_TS_RAW" "$LOG_END_PADDING_SEC")"
fi

# 时间格式校验：必须 14 位数字
if [[ ! "$START_TS" =~ ^[0-9]{14}$ ]]; then
  echo "错误：开始时间格式必须是 14 位 YYYYMMDDHHMMSS，例如：20260526173400"
  exit 1
fi
if [[ ! "$END_TS" =~ ^[0-9]{14}$ ]]; then
  echo "错误：结束时间（含延长）无效"
  exit 1
fi

if [[ "$START_TS" > "$END_TS" ]]; then
  echo "错误：开始时间($START_TS) 晚于 结束时间($END_TS)"
  exit 1
fi

# 拆分用于人类可读显示与目录命名
START_DISPLAY="${START_TS:0:8}-${START_TS:8:6}"   # 20260526-173400
END_DISPLAY="${END_TS:0:8}-${END_TS:8:6}"         # 20260526-174015

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

SRC_LOG_DIR="${3:-${REPO_ROOT}/data/log}"
OUT_ROOT_DIR="${4:-${REPO_ROOT}/data/scb_data}"

# 输出目录：调用方传入的 OUT_ROOT_DIR 已包含 SESSION_ID
# start_collect.sh 传 ${SCB_DATA_BASE}/${SESSION_ID}，这里直接接 /log
DST_LOG_DIR="${OUT_ROOT_DIR}/log"

if [ ! -d "$SRC_LOG_DIR" ]; then
  echo "错误：日志源目录不存在：$SRC_LOG_DIR"
  exit 1
fi

mkdir -p "$DST_LOG_DIR"

echo "日志源目录：$SRC_LOG_DIR"
if [[ "$END_TS" != "$END_TS_RAW" ]]; then
  END_RAW_DISPLAY="${END_TS_RAW:0:8}-${END_TS_RAW:8:6}"
  echo "采集时间段：$START_DISPLAY  →  $END_RAW_DISPLAY（裁剪至 $END_DISPLAY，+${LOG_END_PADDING_SEC}s）"
else
  echo "采集时间段：$START_DISPLAY  →  $END_DISPLAY"
fi
echo "输出目录：$DST_LOG_DIR"
echo "关键模块白名单：${CRITICAL_MODULES[*]}"
echo

MATCH_COUNT=0
SKIP_COUNT=0

# 检查文件名是否在关键模块白名单中
is_critical_module() {
  local filename="$1"
  for module in "${CRITICAL_MODULES[@]}"; do
    if [[ "$filename" == "$module".log.* ]]; then
      return 0  # 匹配成功
    fi
  done
  return 1  # 不在白名单中
}

# 遍历日志源目录下所有文件，按时间段过滤
while IFS= read -r -d '' file; do
  fname="$(basename "$file")"

  # 检查是否在关键模块白名单中
  if ! is_critical_module "$fname"; then
    SKIP_COUNT=$((SKIP_COUNT + 1))
    continue
  fi

  # 从文件名提取启动时间戳 YYYYMMDD-HHMMSS
  # 匹配形如 *.log.LEVEL.YYYYMMDD-HHMMSS.PID 或包含该模式的文件
  if [[ "$fname" =~ ([0-9]{8})-([0-9]{6}) ]]; then
    file_start_date="${BASH_REMATCH[1]}"
    file_start_time="${BASH_REMATCH[2]}"
    file_start_ts="${file_start_date}${file_start_time}"   # 14 位数字
  else
    # 文件名中无时间戳（如符号链接 *.INFO），跳过
    SKIP_COUNT=$((SKIP_COUNT + 1))
    continue
  fi

  # 条件 1：文件启动时间 ≤ 结束时间
  # （进程在采集结束前启动，才可能在采集窗口内产生日志）
  if [[ "$file_start_ts" > "$END_TS" ]]; then
    SKIP_COUNT=$((SKIP_COUNT + 1))
    continue
  fi

  # 条件 2：文件最后修改时间 ≥ 开始时间
  # （排除采集开始前就已停止写入的历史文件）
  # 用 stat 获取 mtime 的 epoch 秒，再格式化为 14 位数字比较
  if stat -c %Y "$file" >/dev/null 2>&1; then
    mtime_epoch=$(stat -c %Y "$file")
  else
    # 兼容 macOS（本环境为 Linux，保留兜底）
    mtime_epoch=$(stat -f %m "$file")
  fi
  file_mtime_ts=$(date -d "@${mtime_epoch}" +%Y%m%d%H%M%S 2>/dev/null || echo "00000000000000")

  if [[ "$file_mtime_ts" < "$START_TS" ]]; then
    SKIP_COUNT=$((SKIP_COUNT + 1))
    continue
  fi

  cp -a "$file" "$DST_LOG_DIR/"
  echo "已复制：$fname  (启动:${file_start_date}-${file_start_time}, 修改:${file_mtime_ts:0:8}-${file_mtime_ts:8:6})"
  MATCH_COUNT=$((MATCH_COUNT + 1))
done < <(find "$SRC_LOG_DIR" -type f -print0)

echo
echo "完成：共复制 ${MATCH_COUNT} 个日志文件到：$DST_LOG_DIR"
if [ "$SKIP_COUNT" -gt 0 ]; then
  echo "跳过 ${SKIP_COUNT} 个文件（不在时间段内或无时间戳）"
fi

if [ "$MATCH_COUNT" -gt 0 ]; then
  TRIM_SCRIPT="${SCRIPT_DIR}/trim_glog_by_time.py"
  if [[ -f "$TRIM_SCRIPT" ]]; then
    echo
    echo "按采集窗口裁剪日志行：${START_DISPLAY} → ${END_DISPLAY}"
    TRIM_FILES=()
    while IFS= read -r -d '' f; do
      TRIM_FILES+=("$f")
    done < <(find "$DST_LOG_DIR" -maxdepth 1 -type f -print0)
    if [[ ${#TRIM_FILES[@]} -gt 0 ]]; then
      python3 "$TRIM_SCRIPT" "$START_TS" "$END_TS" "${TRIM_FILES[@]}"
    fi
  else
    echo "提醒：未找到 ${TRIM_SCRIPT}，跳过行级裁剪（日志可能略超出结束时间）"
  fi
fi

if [ "$MATCH_COUNT" -eq 0 ]; then
  echo "提醒：没有找到时间段 [$START_DISPLAY → $END_DISPLAY] 内的活跃日志文件。"
fi