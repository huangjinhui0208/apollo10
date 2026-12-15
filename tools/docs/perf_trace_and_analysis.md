# Apollo Perf Trace 打点与分析工具手册

本文档说明 Apollo 10 端到端性能打点体系：**运行时如何采集**、**落盘表结构与字段语义**、**离线分析工具如何关联**，以及当前各模块保留的 phase 配置。

---

## 1. 体系概览

```
┌─────────────────────────────────────────────────────────────────────────┐
│  运行时（各 Component）                                                  │
│  APOLLO_TRACE_EVENT / INPUT / OUTPUT / *_HDR 宏                         │
│       ↓                                                                 │
│  PerfTraceWriter（单例，后台 Poll 线程）                                 │
│       ↓                                                                 │
│  /apollo/data/perf_trace/<run_id>/                                      │
│    ├── events/<module>.<pid>.csv          ← 模块内 phase 时间点         │
│    ├── message_context/<module>.<pid>.csv ← 消息输入/输出边界 + 上下文   │
│    └── fusion_inputs/perception.multi_sensor_fusion.<pid>.csv            │
└─────────────────────────────────────────────────────────────────────────┘
         │
         ├─ trace_analyzer/main.py     ← 推荐：E2E、handoff、trace_link
         └─ analyze_perf.py            ← 模块 phase 统计图（读 events CSV）

独立（默认关闭）：
  LidarAuditLogger → lidar_audit_<pid>.jsonl（字段审计，非延迟 trace）
```

### 1.1 两套数据互不依赖

| 机制 | 开关 | 输出 | 用途 |
|------|------|------|------|
| **PerfTraceWriter** | `/apollo/data/perf_trace/.collect_active` | `events/`、`message_context/`、`fusion_inputs/` | 延迟、E2E、模块内 phase |
| **ShmPerfTraceWriter** | 编译期 `kShmPerfTraceEnabled`（当前 `false`） | `cyber_shm_write_abnormal_<pid>.csv` 等 | Cyber Writer/SHM 写路径（默认关） |
| **LidarAuditLogger** | 编译期 `kLidarAuditEnabled`（当前 `false`） | `lidar_audit_<pid>.jsonl` | Lidar 链路字段语义审计 |

关闭 audit **不会**影响 `APOLLO_TRACE_*` 落盘；关闭 SHM trace **不会**影响模块 events/message_context；三套机制代码路径独立。

### 1.2 时间基准

- **mono_ns**：`CLOCK_MONOTONIC_RAW` 纳秒，用于**模块内耗时**、**跨模块 handoff**（同一进程内单调递增）。
- **data_ts_ns / lidar_ts_ns / camera_ts_ns**：消息上的**传感器/业务时间**（纳秒），用于与 bag、定位时间对齐，**不**用于同一进程内两段 code 的差分（除非显式做传感器域分析）。

---

## 2. 采集开关与目录结构

### 2.1 开启采集

1. 创建触发文件（内容为一行 `run_id`）：

```bash
mkdir -p /apollo/data/perf_trace
echo "20260527_150000" > /apollo/data/perf_trace/.collect_active
```

2. `PerfTraceWriter` 后台线程每 100ms 检测该文件：
   - 存在 → `active_=true`，落盘到 `/apollo/data/perf_trace/<run_id>/`
   - 删除 → 关闭所有 CSV 句柄，停止写入

3. 关闭采集：删除 `.collect_active` 或清空其内容。

### 2.2 Run 目录布局（schema `e2e_trace_v3`）

```
/apollo/data/perf_trace/<run_id>/
├── events/
│   ├── planning.<pid>.csv
│   ├── control.<pid>.csv
│   ├── perception.lidar_detection.<pid>.csv
│   └── ...
├── message_context/
│   ├── planning.<pid>.csv
│   ├── prediction.<pid>.csv
│   └── ...
├── fusion_inputs/
│   └── perception.multi_sensor_fusion.<pid>.csv
└── analysis/                    ← trace_analyzer 输出（运行后生成）
    ├── trace_link_table.csv
    ├── e2e_frame_table.csv
    ├── module_phase_table.csv
    └── ...
```

> **说明**：旧版宽表 `{module}.csv`（根目录 17 列 legacy 格式）已不再由业务模块写入；当前打点宏全部走 **events + message_context** 窄表。模块级图表工具请对 **`events/`** 下单个 shard 文件分析，或直接使用 **trace_analyzer**。

---

## 3. 运行时打点 API

定义于 `modules/common/util/perf_trace_writer.h`。

### 3.1 宏一览

| 宏 | 写入表 | 典型用途 |
|----|--------|----------|
| `APOLLO_TRACE_EVENT(module, phase, trace_id, proc_id)` | events | 模块内阶段起止（`*_enter` / `*_exit`） |
| `APOLLO_TRACE_INPUT(...)` | events + message_context(`edge=in`) | 组件入口，带 channel / data_ts / object_count |
| `APOLLO_TRACE_OUTPUT(...)` | events + message_context(`edge=out`) | 组件出口 / Write 之后 |
| `APOLLO_TRACE_INPUT_HDR(..., HEADER, ...)` | 同上 + parent 元数据 | 从 protobuf Header 读 trace_id / parent_trace_ids |
| `APOLLO_TRACE_OUTPUT_HDR(...)` | 同上 | 输出消息 Header 版 |

**边界打点约定（当前策略）**：

- **感知**：多数组件仅保留 `proc_enter` + `output_pub`（模块总耗时）。
- **Planning**：`proc_enter` / `output_pub`（**output_pub 在 Proc 末**，含 command_status/history）+ `writer_enter/done` + RunOnce 子阶段。
- **Prediction**：`proc_enter` / `output_pub`（Proc 末）+ `writer_enter/done` + container/perception/evaluator/predictor。
- **Control**：`proc_enter` / `output_pub`（Proc 末，在 interactive_pub 之后）+ `cmd_write_enter/done` + 周期链。

### 3.2 event_id 关联

边界打点（`proc_enter` / `output_pub`）时写两行：**events** 记 phase 名，**message_context** 记 `edge=in|out`，**event_id 相同**。内部 phase（如 `planner_enter`）只有 events 行。

### 3.3 trace_id 与 proc_id

**trace_id 编码**（`modules/common/util/trace_id.h`）：

```
[8b kind][8b idx][16b pid16][32b local_seq]
  └─ 0x01=Lidar  0xF0=Fusion  …     └─ 进程内帧序号
```

| kind 常量 | 值 |  mint 位置 |
|-----------|-----|-----------|
| `kTraceKindLidar` | 0x01 | pointcloud_preprocess |
| `kTraceKindCamera` | 0x02 | 各 camera detection |
| `kTraceKindRadar` | 0x03 | radar detection |
| `kTraceKindFusion` | 0xF0 | multi_sensor_fusion 输出 |

最高字节为 kind：`0x01`=Lidar，`0xF0`=Fusion。fusion 之后下游模块 trace_id 均为同一个 F。

**语义契约**：

- **L/R/C…**：各 sensor 链在 preprocess/detection 处 **mint**，中间件 **透传** `message->trace_id_`。
- **F**：fusion 输出时在 `PerceptionObstacles.header.trace_id` 上 **新 mint**；`parent_trace_ids[]` 记录参与融合的多路 sensor trace。
- **下游**（prediction / planning / control）：`CopyTraceHeaderFields` 透传 **F** 与 parents，**不再 mint** 新 kind。

**proc_id**（主要 control / guardian）：

- 组件内 `fetch_add` 的**周期序号**，与 `trace_id=0` 的 `proc_enter` 配合，表示「第 N 个控制周期」。
- 数据帧锚点仍在 message_context 的 `trace_id=F` 上。

---

## 4. 原始表与分析表怎么读

运行时采集的是**原始表**（`<run_id>/events/` 等）；跑 `trace_analyzer` 后生成**分析表**（`<run_id>/analysis/`）。分析表是对原始表的配对、聚合和跨模块串联，**不必手算**。

```
原始表（采集）                    分析表（trace_analyzer 生成）
─────────────────                ─────────────────────────────
events/          ──配对 enter/exit──→  module_phase_table / module_phase_stats
message_context/ ──out 对 in────────→  message_handoff_detail / handoff_unmatched
fusion_inputs/   ──┐
events/          ──┴─sensor↔fusion──→  trace_link_table
trace_link + 上表 ──────────────────→  e2e_frame_table / e2e_summary
events + msg     ──按 proc_id────────→  control_cycle_detail / control_usage
三张原始表       ──规则检查──────────→  quality/*.csv
```

**三个通用字段**（原始表和分析表都会用到）：

| 字段 | 含义 |
|------|------|
| `trace_id` | 一帧数据的 ID；fusion 之后下游模块同一帧 trace_id 相同 |
| `proc_id` | Control 调度周期号；其他模块多为 0 |
| `mono_ns` | 单调时钟（ns），**算延迟只用 mono_ns 相减** |

---

### 4.1 原始表

原始表是「打点日志」，一行 = 某一时刻发生的一件事。

#### `events/` — 模块内各阶段的时间点

| 列 | 含义 |
|----|------|
| `module` | 模块名，对应文件名 `planning.<pid>.csv` |
| `phase` | 阶段名，如 `proc_enter`、`planner_enter`、`output_pub` |
| `trace_id` | 属于哪一帧；0 表示与具体帧无关（如 control 周期开始的 `proc_enter`） |
| `mono_ns` | 这一刻的时间戳 |
| `event_id` | 行序号；与 message_context 配对用 |

**怎么读：**

- 筛 `module` + `trace_id`，按 `mono_ns` 排序 → 一帧在该模块内的执行顺序。
- `proc_enter` 到 `output_pub` 的 mono_ns 差 = 模块总耗时。
- `*_enter` 到 `*_exit` 的 mono_ns 差 = 子阶段耗时。

#### `message_context/` — 消息输入/输出边界

只在 `proc_enter`（`edge=in`）和 `output_pub`（`edge=out`）时有行；与 events **event_id 相同**。

| 列 | 含义 |
|----|------|
| `edge` | `in` = 收到输入；`out` = 发布输出 |
| `channel` | Cyber topic |
| `input_seq` / `output_seq` | 消息 sequence_num（in 行有 input_seq，out 行有 output_seq，另一列为 0） |
| `data_ts_ns` | 消息业务时间（lidar_timestamp 等），用于和 bag 对齐，**不算模块耗时** |

**怎么读：**

- 看模块消费/发布了什么 → 筛 `edge=in` 或 `out`，看 `channel`。
- 算模块间传递 → 上游 `out` 与下游 `in`，**trace_id 相同**，mono_ns 差 = handoff 毫秒。

#### `fusion_inputs/` — 一帧融合引用了哪几路 sensor

一行 = 某帧 fusion 的一路 sensor 输入；同一 `fusion_trace_id` 可有多行。

| 列 | 含义 |
|----|------|
| `fusion_trace_id` | fusion 输出的 trace_id（下游用的 F） |
| `parent_trace_id` | 该路 sensor 的 trace_id |
| `is_main_sensor` | 1 = 主 sensor |

**怎么读：** 按 `fusion_trace_id` 分组 → 这一帧 F 由哪些 sensor 组成。

#### 原始表之间的关系

| | events | message_context |
|---|--------|-----------------|
| 一行代表 | 任意 phase 的时间点 | 仅输入/输出边界 |
| 算模块内耗时 | ✓ | ✗ |
| 算模块间 handoff | ✗ | ✓ |

Control 特殊：`proc_enter` 时 `trace_id=0`、`proc_id=N` 表周期开始；读到 planning 后后续行 `trace_id` 变为 F。

---

### 4.2 分析表

运行 `python3 tools/trace_analyzer/main.py <run_id>` 后，结果在 `<run_id>/analysis/`。先看 `summary.md`，再按需下钻。

#### 日常优先看的表（`analysis/tables/`）

**`module_phase_stats.csv`** — 各模块各阶段延迟汇总

| 列 | 含义 |
|----|------|
| `module` / `phase_label` | 模块与阶段别名（如 planning / planner） |
| `count` | 成功配对的样本数 |
| `p50_ms` / `p90_ms` / `p99_ms` / `max_ms` | 延迟分位数 |

**怎么读：** 快速回答「哪个模块哪段最慢」。来自原始 events 里 enter/exit phase 的 mono_ns 配对。

---

**`message_handoff_detail.csv`** — 模块间传递延迟（三跳）

| 列 | 含义 |
|----|------|
| `edge_name` | 哪一跳：perception→prediction / prediction→planning / planning→control |
| `trace_id` | 匹配键（均为 F） |
| `handoff_ms` | 下游 in 的 mono_ns 减上游 out 的 mono_ns |
| `mono_ns_src` / `mono_ns_dst` | 上游 out、下游 in 的原始时间戳 |

**怎么读：** 看链路「卡在哪一跳」。`handoff_ms` 过大或为负 → 查 `analysis/debug/handoff_unmatched.csv` 看为何没配上。

---

**`e2e_frame_table.csv`** — 每帧端到端生命周期（一行 = 一路 sensor 起点的一帧）

| 列 | 含义 |
|----|------|
| `parent_trace_id` / `fusion_trace_id` | sensor trace → fusion F |
| `sensor_origin_ns` … `last_control_output_ns` | 各关键节点的 mono_ns |
| `reaction_time_ms` | sensor 起点 → control **首次消费** planning（first_control_consume_ns） |
| `first_output_latency_ms` | sensor 起点 → control **首次输出**（first_control_output_ns） |
| `data_lifetime_ms` | sensor 起点 → control **末次输出**（last_control_output_ns） |
| `complete_path` | 1 = 关键节点齐全；0 = 缺段（看 `missing_stage`） |
| `control_reuse_count` | 同一 F 被 control 用了几个周期 |

**怎么读：** 回答「从 Lidar 到控制输出一共多少 ms」「这帧链路是否完整」。`complete_path=0` 时看 `missing_stage` 缺哪段。

---

**`e2e_summary.csv`** — 对 complete 帧的 E2E 指标汇总（p50/p90/p99）

**怎么读：** 看整趟 run 的 E2E 水平，不用逐帧翻。

---

#### 下钻用的表

**`module_phase_table.csv`** — 模块内 phase 配对明细（每对 enter/exit 一行）

| 列 | 含义 |
|----|------|
| `enter_phase` / `exit_phase` | 配对的两个阶段名 |
| `latency_ms` | 该样本耗时 |
| `pair_method` | `trace_id` 或 `time_window`（配对方式） |
| `is_e2e_related` | 是否属于 complete E2E 帧 |

**怎么读：** stats 里看到异常分位数后，来这里找具体慢样本（按 `latency_ms` 排序）。

---

**`trace_link_table.csv`** — sensor → fusion 桥接

| 列 | 含义 |
|----|------|
| `parent_trace_id` / `fusion_trace_id` | sensor trace 与 fusion F 的对应 |
| `sensor_origin_ns` | sensor 模块 proc_enter 的 mono_ns |
| `fusion_output_ns` | fusion output_pub 的 mono_ns |

**怎么读：** 看感知链路从 sensor 到 fusion 输出花了多久；是 `e2e_frame_table` 的上游依据。

---

**`control_cycle_detail.csv`** — 每个 control 周期一行（按 `proc_id`）

| 列 | 含义 |
|----|------|
| `proc_id` | 第几个控制周期 |
| `trace_id` | 本周期消费的 planning 帧（F） |
| `proc_enter` … `output_pub` 各 mono_ns | 周期内各阶段时间 |

**怎么读：** 分析 control 跳帧、周期抖动、某周期是否用了旧 planning。

---

**`control_usage.csv`** — 每个 planning 帧（F）被 control 怎么用

| 列 | 含义 |
|----|------|
| `fusion_trace_id` | planning 帧 F |
| `first_control_consume_ns` | 首次被 control 消费的 mono_ns |
| `control_reuse_count` | 被几个 control 周期使用 |

**怎么读：** 同一 F 被多个 proc_id 复用 = 跳帧或 control 比 planning 快。

---

#### 质控与 debug（有问题再看）

| 路径 | 用途 |
|------|------|
| `analysis/quality/trace_coverage.csv` | trace_id 非零比例；过低则配对不可靠 |
| `analysis/quality/fusion_parent_quality.csv` | fusion_inputs 与 header parents 是否一致 |
| `analysis/debug/handoff_unmatched.csv` | handoff 没配上的原因 |
| `analysis/debug/incomplete_e2e_frames.csv` | complete_path=0 的帧 |

---

### 4.3 从原始表到分析表：怎么对应

| 你想知道 | 看原始表 | 看分析表 |
|----------|----------|----------|
| planning 某帧 planner 段多慢 | events：同 trace_id 的 planner_enter/exit | module_phase_table（筛 module=planning, phase_label=planner） |
| prediction→planning 传递延迟 | message_context：prediction out + planning in，同 trace_id | message_handoff_detail（edge_name=prediction_to_planning） |
| Lidar 到 fusion 输出多久 | events：sensor proc_enter + fusion output_pub | trace_link_table 或 e2e_frame_table |
| 整帧 E2E 是否完整 | 需手动查多表 | e2e_frame_table 的 complete_path / missing_stage |
| control 是否跳帧 | events：control proc_id 与 trace_id 变化 | control_usage / control_cycle_detail |

**推荐顺序：** `summary.md` → `module_phase_stats` + `e2e_summary` → 有异常再查 `handoff_unmatched`、`e2e_frame_table`、`module_phase_table`。

---

### 4.4 其他

- **Legacy 宽表**（run 根目录 `{module}.csv`）：旧格式，当前不再写入。
- **LidarAuditLogger**（`lidar_audit_<pid>.jsonl`）：独立审计，与上述表无关。

---

## 5. 关联分析原理

trace_analyzer 按 §4 的规则自动配对，结果写入 `<run_id>/analysis/`。

### 5.1 模块内 phase 配对（module_phase）

**配置源**：`tools/analyze_perf.py` 中 `PHASE_PAIRS`（`trace_analyzer` 运行时 **import 同一份配置**）。

配对策略（优先级由高到低，`analyze_perf.pair_phases` / `module_phase.py` 一致）：

1. **trace_id**：enter/exit 两侧 trace_id 均非 0 且相同 → 取 enter 最小 mono_ns、exit 最大 mono_ns
2. **seq**（legacy 宽表列；events 表通常无 seq，跳过）
3. **时间窗口**：每个 enter 找其后最近 exit，0 < Δt < 5000 ms

Planning / Control 的部分 pair 在 `SKIP_SEQ_MODS` 中强制走 trace_id 或时间窗口。

**latency_ms** = `(mono_ns_end - mono_ns_start) / 1e6`

### 5.2 跨模块 message handoff

定义于 `trace_analyzer/config.py` → `CHANNEL_EDGES`：

| edge 名 | 上游 | 下游 | 默认 max_ms |
|---------|------|------|-------------|
| `perception_to_prediction` | fusion `output_pub` | prediction `proc_enter` | 50 |
| `prediction_to_planning` | prediction `output_pub` | planning `proc_enter` | 200 |
| `planning_to_control` | planning `output_pub` | control `proc_ready` | 100 |

匹配键：**trace_id 相等**（均为 F）。输出 `message_handoff_detail.csv` / 未匹配 `handoff_unmatched.csv`。

### 5.3 trace_link（sensor → fusion）

由 `fusion_inputs` + `events` 构建：每个 `(parent_trace_id, fusion_trace_id)` 一行，关联 sensor 侧 `proc_enter` 与 fusion 输出时间。

### 5.4 e2e_frame_table

每行一个 **(parent_trace_id, fusion_trace_id)** 或 public 视图下一行一个 F，包含：

| 概念 | 含义 |
|------|------|
| `reaction_time_ms` | sensor_origin → control 首次消费 planning |
| `first_output_latency_ms` | sensor_origin → control 首次 output_pub |
| `data_lifetime_ms` | sensor_origin → control 末次 output_pub |
| `complete_path` | 关键节点 + 三跳 handoff 均齐全 |
| `control_reuse_count` | 同一 F 被 control 复用次数 |

### 5.5 control 周期 vs 数据帧

Control 的 `proc_enter(trace_id=0, proc_id=N)` 表示**调度周期**；同一周期内消费的 planning 帧由 message_context 中 `trace_id=F` 标识。`control_reuse` 分析「一个 F 被多少个 proc_id 使用 / 跳帧」。

---

## 6. 当前各模块 Phase 配置

以下与 `tools/analyze_perf.py` → `PHASE_PAIRS` 同步（2025-05 精简后）。

### 6.1 感知（统一 proc_enter → output_pub = total）

`pointcloud_preprocess`、`lidar_detection`、`lidar_detection_filter`、`lidar_tracking`、`lidar_output`、`pointcloud_map_based_roi`、`pointcloud_ground_detection`、`multi_sensor_fusion`、全部 radar/camera/traffic_light/motion_service 等。

### 6.2 Prediction

| pair 名 | enter → exit |
|---------|----------------|
| total | proc_enter → output_pub |
| container_update | container_enter → container_exit |
| on_perception | perception_enter → perception_exit |
| evaluator | evaluator_enter → evaluator_exit |
| predictor | predictor_enter → predictor_exit |
| writer | writer_enter → writer_done |
| post_write | writer_done → output_pub |

### 6.3 Planning

| pair 名 | enter → exit |
|---------|----------------|
| total | proc_enter → output_pub |
| runonce | runonce_enter → runonce_exit |
| frame_init | frame_init_enter → frame_init_exit |
| reference_line | reference_line_enter → reference_line_exit |
| stitching | stitching_enter → stitching_exit |
| traffic_decider | traffic_decider_enter → traffic_decider_exit |
| planner | planner_enter → planner_exit |
| trajectory_finalize | trajectory_finalize_enter → trajectory_finalize_exit |
| pre_write | runonce_exit → writer_enter |
| writer | writer_enter → writer_done |
| post_write | writer_done → output_pub |

已移除：rerouting、fill_header、relative_time_adjust 等短耗时 phase。

### 6.4 Control

| pair 名 | enter → exit |
|---------|----------------|
| total | proc_enter → output_pub |
| observe | proc_enter → observe_done |
| localview_assembly | observe_done → proc_ready |
| pre_check_input | proc_ready → check_input_enter |
| check_input | check_input_enter → check_input_exit |
| solve | solve_enter → solve_exit |
| post_solve | solve_exit → cmd_write_enter |
| **cmd_write** | **cmd_write_enter → cmd_write_done** |
| post_write | cmd_write_done → output_pub |
| interactive_pub | interactive_pub_enter → interactive_pub_done |

---

## 7. 分析工具使用指南

### 7.1 trace_analyzer（E2E 主工具，推荐）

```bash
# 基础分析 + 导出 CSV
python3 tools/trace_analyzer/main.py /apollo/data/perf_trace/<run_id>

# 含图表
python3 tools/trace_analyzer/main.py /apollo/data/perf_trace/<run_id> --plots

# Fusion 桥 debug 表
python3 tools/trace_analyzer/main.py /apollo/data/perf_trace/<run_id> --debug
```

**输入**：`<run_id>/events/`、`message_context/`、`fusion_inputs/`

**输出**：`<run_id>/analysis/`（核心表在 `tables/`，质控在 `quality/`，异常在 `debug/`）

| 产出文件 | 内容 |
|----------|------|
| `tables/module_phase_stats.csv` | 模块 phase 延迟 P50/P90/P99（**日常首选**） |
| `tables/message_handoff_detail.csv` | 三跳模块间 handoff |
| `tables/e2e_frame_table.csv` | 每帧 E2E 生命周期 |
| `tables/e2e_summary.csv` | E2E 指标汇总 |
| `tables/module_phase_table.csv` | phase 配对明细（下钻用） |
| `tables/trace_link_table.csv` | sensor ↔ fusion F |
| `tables/control_cycle_detail.csv` | control 周期明细 |
| `tables/control_usage.csv` | F 复用统计 |
| `debug/handoff_unmatched.csv` | 未能配对的 handoff |
| `quality/*.csv` | 表级质控 |
| `summary.md` | 一页摘要 |

**流水线**：`load → validate → trace_link → control_reuse → e2e_frame → module_phase → quality → export`

评审清单见：`tools/trace_analyzer/docs/e2e_review_checklist.md`

### 7.2 analyze_perf.py（模块 phase 图表）

```bash
# 对单个 events shard（注意文件名含 pid）
python3 tools/analyze_perf.py \
  /apollo/data/perf_trace/<run_id>/events/planning.12345.csv \
  /tmp/plots

# 或对整个 events 目录批量（每个 *.csv 一个 module.pid 名）
python3 tools/analyze_perf.py \
  /apollo/data/perf_trace/<run_id>/events/ \
  /tmp/plots \
  --modules planning,control,prediction
```

**输出**：各 module 的 latency scatter + CDF、调度 jitter 图。

**注意**：文件名 stem 为 `planning.12345` 时，模块过滤 `--modules planning` 仍可用（`startswith`）。

模块级下钻（慢样本、phase 明细）请用 `trace_analyzer` 产出的 `analysis/tables/module_phase_table.csv`。

---

## 8. 推荐使用流程

```
1. 路测前
   echo "<run_id>" > /apollo/data/perf_trace/.collect_active

2. 路测后
   rm /apollo/data/perf_trace/.collect_active

3. 总览（分析表）
   python3 tools/trace_analyzer/main.py <run_id>
   看 analysis/summary.md
   看 analysis/tables/module_phase_stats.csv（模块耗时）
   看 analysis/tables/e2e_summary.csv（E2E 水平）

4. 有异常再下钻
   handoff 问题 → analysis/debug/handoff_unmatched.csv
   E2E 缺段   → analysis/tables/e2e_frame_table.csv（missing_stage）
   慢样本     → analysis/tables/module_phase_table.csv

5. 需看原始打点
   模块内细节 → events/<module>.<pid>.csv
   模块间边界 → message_context/<module>.<pid>.csv
```

---

## 9. 常见问题

**Q: 关掉 LidarAuditLogger 后感知 delay 还会记录吗？**  
A: 会。只要 `.collect_active` 在，events / message_context 正常写。

**Q: analyze_perf 扫 run 根目录没有 CSV？**  
A: 新 schema 只在 `events/` 子目录；请对子目录或单 shard 分析，或用 trace_analyzer。

**Q: phase 配对结果偏少？**  
A: 看 events 里 `trace_id` 非零比例；低于 90% 会回退时间窗口配对。检查 fusion 是否 mint F、下游是否 `CopyTraceHeaderFields`。

**Q: handoff_unmatched 多？**  
A: 查 message_context 是否缺 `output_pub` / `proc_enter`、channel 是否与 `config.CHANNEL_EDGES` 一致、trace_id 是否为 0。

**Q: 修改 phase 后旧 run 能否对比？**  
A: 不能。改 C++ 打点必须**新录 run** 再与基线 run 对比（见 e2e_review_checklist §5.2）。

---

## 10. 代码索引

|  topic | 路径 |
|--------|------|
| 写盘与宏 | `modules/common/util/perf_trace_writer.h/.cc` |
| trace_id | `modules/common/util/trace_id.h` |
| Header 透传 | `modules/common/util/trace_header_util.h` |
| Audit（独立） | `modules/common/util/lidar_audit_logger.h/.cc` |
| Phase 配置 | `tools/analyze_perf.py` → `PHASE_PAIRS` |
| E2E 分析 | `tools/trace_analyzer/` |
| 评审清单 | `tools/trace_analyzer/docs/e2e_review_checklist.md` |

---

*文档版本：与 e2e_trace_v3 / 2025-05 phase 精简策略对齐。*
