# Trace E2E 评审清单（一页式）

**目标成熟度：L3**（sensor-origin E2E 可信 + 单帧可回放 + control 周期语义清晰 + 基线回归）  
**主键契约：** `trace_id` = fusion 帧 `F`（handoff / reuse）；`parent_trace_ids` = 多父 links（sensor `L/R/C…`）

| 符号 | 含义 |
|------|------|
| ☐ | 未做 / 待验收 |
| ✅ | 已通过 |
| N/A | 本阶段不要求 |

---

## 1. 语义契约（负责人：架构 / 工具 Owner）

| # | 检查项 | 验收标准 | 状态 |
|---|--------|----------|------|
| 1.1 | 双键模型文档化 | 全员认同：`trace_id` 仅作公共链主键；多父用 `parent_trace_ids` / `fusion_inputs` | ☐ |
| 1.2 | `complete_path` 定义 | 与 `e2e_frame.py` 一致：9 时间点 + 三跳 handoff + reaction/lifetime > 0 | ☐ |
| 1.3 | Control 周期语义 | `proc_enter(trace_id=0, proc_id=N)` = 周期；数据锚点在 `INPUT/OUTPUT` 的 `F` | ☐ |
| 1.4 | 两种 E2E 视图 | **public**：按 `fusion_trace_id`；**sensor-origin**：`trace_link` 每 `(parent,F)` 一行 | ☐ |

---

## 2. 运行时 · Sensor 链（负责人：感知）

| # | 检查项 | 验收标准 | 状态 |
|---|--------|----------|------|
| 2.1 | Lidar mint | `pointcloud_preprocess` 生成 `MakeTraceId(Lidar)` 并写入 `trace_id_` | ☐ |
| 2.2 | 中间件透传 | roi / ground / detection / tracking / lidar_output 等 **不 mint 新 id**，只传 `message->trace_id_` | ☐ |
| 2.3 | Radar / Camera mint | 各 detection 组件 `MakeTraceId(Radar/Camera)` + `output_pub` 带 trace | ☐ |
| 2.4 | PHASE 与 C++ 一致 | `tools/analyze_perf.py` 中 `PHASE_PAIRS` / `SCHED_PHASE` 与组件内 `APOLLO_TRACE_*` phase 名一致（`proc_enter` vs `tick`） | ☐ |
| 2.5 | 子阶段打点齐全 | 雷达 `get_car_speed` / `get_roi` 等已编译且 **新 trace 已重录** | ☐ |

**关键文件：** `pointcloud_preprocess_component.cc`、`radar_detection_component.cc`、`analyze_perf.py`

---

## 3. 运行时 · Fusion（负责人：感知 / Fusion）

| # | 检查项 | 验收标准 | 状态 |
|---|--------|----------|------|
| 3.1 | 发布语义 | `header.trace_id = F`；`parent_trace_ids[]` = 参与融合的 sensor traces | ☐ |
| 3.2 | `fusion_inputs.csv` | 与 header parents **集合一致**（允许顺序不同） | ☐ |
| 3.3 | 输入/输出 trace | 输入 `proc_enter` 用 **sensor id**；`output_pub` 用 **F** | ☐ |
| 3.4 | Fusion 边界 phase | C++ 有 `proc_enter`/`output_pub`；analyzer `trace_link` 用 **同一 phase**（勿用不存在的 `tick`） | ☐ |
| 3.5 | `active_traces` 监控 | 记录 `parents_per_fusion`、漏父率；暂 **不收紧** deque 逻辑除非监控超标 | ☐ |

**关键文件：** `multi_sensor_fusion_component.cc`、`trace_link.py`、`config.py`（`SENSOR_SCHED_PHASE`）

---

## 4. 运行时 · Downstream（负责人：预测 / 规划 / 控制）

| # | 检查项 | 验收标准 | 状态 |
|---|--------|----------|------|
| 4.1 | Prediction | `FillHeader` 后恢复 `trace_id=F` + 全量 `parent_trace_ids` | ☐ |
| 4.2 | Planning `trace_id` | `plan_tid = pred.trace_id`；RunOnce **前** 写入 trajectory header | ☐ |
| 4.3 | **Phase 1** parent 透传 | `CopyTraceHeaderFields`：`FillHeader` **之后** 拷到 planning / control / guardian header | ☐ |
| 4.4 | 禁止新 mint | planning / control / guardian **不** `MakeTraceId` 新 kind | ☐ |
| 4.5 | message_context 边界 | pred/plan/ctl `INPUT`/`OUTPUT`：`trace_valid=1`，`trace_id=F`，`data_ts_ns`/seq 齐全 | ☐ |
| 4.6 | Control 周期 | `guardian`/`control` 已打 `proc_id`；reuse 分析用 `proc_id` + `F` | ☐ |

**关键文件：** `prediction_component.cc`、`planning_component.cc`、`control_component.cc`、`guardian_component.cc`

---

## 5. 采集与落盘（负责人：路测 / 运维）

| # | 检查项 | 验收标准 | 状态 |
|---|--------|----------|------|
| 5.1 | perf_trace 开启 | 本次 run 的 `events/`、`message_context/`、`fusion_inputs/` 均非空 | ☐ |
| 5.2 | 二进制版本 | 记录 git sha / 镜像 tag；**新 phase 必须新录**，勿用旧 run 评新代码 | ☐ |
| 5.3 | run 元数据 | `run_id`、时长、是否 estop / 降级模式 | ☐ |
| 5.4 | 基线 run 固定 | 至少 1 个「合格」`run_dir` 作回归（改前改后对比） | ☐ |

**路径：** `/apollo/data/perf_trace/<run_id>/`

---

## 6. 离线 Analyzer（负责人：工具 / 性能）

| # | 检查项 | 验收标准 | 状态 |
|---|--------|----------|------|
| 6.1 | Pipeline | `load → trace_link → control_reuse → e2e_frame → module_phase → quality` 无报错 | ☐ |
| 6.2 | Handoff 主键 | 三跳仅 `merge(on=trace_id)`，窗口见 `config.HANDOFF_MAX_MS` | ☐ |
| 6.3 | `complete_path` 不回归 | 改后占比 ≥ 基线 − 2%（同 run 重放仅适用于未改 C++ 时） | ☐ |
| 6.4 | `handoff_unmatched` | 不显著增加；记录各 edge `reason` TopN | ☐ |
| 6.5 | 质量门禁 | `parent_trace_id` 零值、fusion=parent 自环、parents_per_fusion 异常 | ☐ |
| 6.6 | Phase 1 后（可选） | planning header parents vs `fusion_inputs` 一致率 ≥ 95%（需 bag 或新工具） | N/A |

**命令：**

```bash
python tools/trace_analyzer/main.py /apollo/data/perf_trace/<run_id>
```

**产出：** `trace_link_table.csv`、`e2e_frame_table.csv`、`message_handoff_detail.csv`、`handoff_unmatched.csv`

---

## 7. 验证与 Go/No-Go（负责人：QA / 工具 Owner）

| # | 检查项 | 通过线 | 状态 |
|---|--------|--------|------|
| 7.1 | 编译 | planning / control / guardian / 感知相关 target 通过 | ☐ |
| 7.2 | `trace_id` 不变 | pl/ctl 输出仍等于 pred 输入的 `F` | ☐ |
| 7.3 | Handoff | 三跳 match 数不下降（同版本新录 run 对比） | ☐ |
| 7.4 | Parent 集合 | pred/pl（Phase 1 后 pl/ctl）parent 集合 = fusion_inputs 同 F | ☐ |
| 7.5 | 回滚预案 | 单 commit revert `CopyTraceHeaderFields` 即可 | ☐ |

**Phase 1 未 Go → 禁止并行：** fusion `active_traces` 收紧、proto 新字段、`message_context` schema v3。

---

## 8. 成熟度对照（汇报用）

| 级别 | 能力 | 依赖层面 |
|------|------|----------|
| **L1** | 公共链 F→pred→pl→ctl | §4.5、§5、§6 handoff |
| **L2** | + sensor-origin、多父桥 | §2、§3、§6 `trace_link` |
| **L3** | + 单帧回放、control 周期清晰 | §2.4、§4.6、§6 events 全 phase |
| **L4** | + 消息自描述、质控闭环 | §4.3、§3.2、§6.5–6.6、§7 |

**当前推荐路径：** 先 **L1 基线稳定** → **Phase 1（§4.3）** → 修 **§3.4 fusion phase** → 再追 L3/L4。

---

## 9. 推进顺序（Phase 1–4 代码已齐，改完后一次编译）

| Phase | 内容 | 代码状态 |
|-------|------|----------|
| **1** | `CopyTraceHeaderFields` → planning / control / guardian | ✅ |
| **1.5** | fusion main-first parents + `VerifyFusionParentSets` AWARN | ✅ |
| **2** | `primary_parent_trace_id` in trace_link；`fusion_parent_quality` | ✅ |
| **3** | `e2e_trace_v3` message_context 列；`APOLLO_TRACE_*_HDR` 边界 | ✅ |
| **4** | analyzer schema/quality/export；清单与 v2 兼容加载 | ✅ |

**编译（全部 Phase 完成后执行一次）：**

```bash
cd /media/ssd/apollo10
bash apollo.sh build_opt_gpu planning prediction control guardian perception
```

**验证：** 新录 perf_trace → `python tools/trace_analyzer/main.py <run_id>` → §7 Go/No-Go

---

## 10. 相关代码索引

| 主题 | 路径 |
|------|------|
| trace_id 编码 | `modules/common/util/trace_id.h` |
| Header 字段 | `modules/common_msgs/basic_msgs/header.proto` |
| 落盘三表 | `modules/common/util/perf_trace_writer.cc` |
| Handoff | `tools/trace_analyzer/analysis/message_handoff.py` |
| E2E 帧 | `tools/trace_analyzer/analysis/e2e_frame.py` |
| 多父桥 | `tools/trace_analyzer/analysis/trace_link.py` |
| Control 复用 | `tools/trace_analyzer/analysis/control_reuse.py` |
| 配置 | `tools/trace_analyzer/config.py`、`tools/analyze_perf.py` |

---

*文档版本：与仓库 trace_analyzer + perf_trace v2 对齐；Phase 1 实施前后请更新 §4.3 / §6.6 / §7 状态列。*
