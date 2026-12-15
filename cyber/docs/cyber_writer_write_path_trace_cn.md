# Cyber Writer 写路径打点与对账说明

本文说明当前仓库里 **SHM 写路径（Writer::Write）** 的打点位置、落盘内容、涉及文件，以及 **与模块 trace 对账时常见困惑的原因**。与 `cyber/docs/shm_write_observability_cn.md` 互补：前者偏「竞争观测」总览，本文偏 **Writer 账本、V1 CSV、分析脚本**。

---

## 1. 目标与边界

**要回答的问题（设计上）**

1. **模块层** `write_ms`（如 `cmd_write_enter`→`cmd_write_done`）与 **Cyber 层**一次 `Writer::Write()` 是否对齐；多出来的时间来自 **模块外**、**Writer 内未命名段**，还是 **trace 落盘（finalize）**。
2. **`writer_transmit`** 变慢主要是 **墙钟等待（off-CPU）** 还是 **线程 CPU 在跑**（对比 `wall_ns` 与 `cpu_ns`）。
3. **transmit 内** 各 `shm_*` 子阶段与 **`writer_transmit`** 的关系：**子阶段是提示，不是与 transmit 做加法闭环**（可能重叠、未全覆盖）。

**不在本文承诺的范围**

- 全量每次 `Write` 都落盘（默认仍是 **超阈值 / accounting 白名单** 才写，见下文）。
- 用子阶段之和还原 **100%** 的 `writer_transmit`（除非 Transmit 内每段都有墙钟切片）。

---

## 2. 调用链总览（从模块到 SHM）

以 **control** 为例（`modules/control/control_component/control_component.cc`）：

- `APOLLO_TRACE_V2("control", "cmd_write_enter", ...)`
- `control_cmd_writer_->Write(control_command);`  → 进入 **`cyber/node/writer.h`** 的 `Writer::Write`
- `APOLLO_TRACE_V2("control", "cmd_write_done", ...)`

**planning** 同理：`writer_enter` / `writer_done` 包住 `planning_writer_->Write(...)`（具体见 `modules/planning/...` 与 `tools/analyze_cyber_shm.py` 里 `MODULE_CONFIGS`）。

因此：**模块 `write_ms` 严格包住一次 `Write()`**（在现有夹点不变的前提下）。

---

## 3. Cyber 侧打点位置（按时间顺序）

### 3.1 `Writer<MessageT>::Write`（值类型入口）

文件：**`cyber/node/writer.h`**

| 顺序 | 动作 | 说明 |
|------|------|------|
| 1 | `ShmWriteTlsBeginValuePublish()` | 新开 TLS：`write_id`、**`writer_body` 起点（mono + 线程 CPU）** |
| 2 | 计时 + `make_shared` + `ShmWriteTlsSetValueCopy(...)` | 对应落盘 phase **`writer_copy`**（在 Finalize 时与其它阶段一并写） |
| 3 | `Write(msg_ptr)` | 进入指针重载 |

### 3.2 `Writer<MessageT>::Write(shared_ptr)`（真正 publish）

文件：**`cyber/node/writer.h`**

| 顺序 | 动作 | 说明 |
|------|------|------|
| 1 | `ShmWriteTlsEnsurePtrPublish()` | 若当前线程尚无 publish 上下文，则新建 `write_id` 与 body 起点（**仅指针路径**时发生） |
| 2 | `tx_wall_b/cpu_b` … `Transmit(msg_ptr)` … `tx_wall_e/cpu_e` | 整段 SHM 发送 |
| 3 | `ShmWriteTlsSetTransmit(...)` | 记录 **`writer_transmit` 的 wall_ns / cpu_ns**（在 Finalize 里写成一行） |
| 4 | `ShmWriteTlsSetWriterBodyEnd()` | **body 在 Finalize 之前结束**：不含 `ShmWriteTlsFinalizePublish` 内部与写 CSV |
| 5 | `ShmWriteTlsFinalizePublish(...)` → **`fin_flags`** | 阈值 / accounting 判断；**仅当实际落盘**时返回非 0 的 **`row_flags`**，并写 phase 行 + **`WriteSlowMarker`**；未超阈返回 **0** |
| 6 | `WriteShmTraceTraceFinalizeRow(..., fin_flags)`（**仅 `fin_flags != 0`**） | **`trace_finalize`** 与 phase 行 **同一 `flags`**；Finalize 调用本身的 wall/cpu，**不经 TLS** |

**`writer_body` 语义（V1）**  
从 **`BeginValuePublish` / `EnsurePtrPublish`** 起，到 **`SetWriterBodyEnd`** 止。包含 **`writer_copy`（值路径）+ `writer_transmit`（Transmit）** 以及 Writer 内夹在中间的极短逻辑；**不包含** `FinalizePublish` 内工作及 **finalize 之后** 的 `trace_finalize` 行（后者单独计量）。

### 3.3 `ShmTransmitter::Transmit`（leaf 阶段）

文件：**`cyber/transport/transmitter/shm_transmitter.h`**

在 `Transmit()` 内通过 **`ShmWriteTlsPushShmPhase`** 压入 TLS，Finalize 时与父阶段一起落盘，典型 phase：

- `shm_bytesize`
- `shm_acquire_block`
- `shm_serialize`
- `shm_msg_info`
- `shm_release_block`
- `shm_notify`

每段带 **`mono_ns_begin` / `mono_ns_end`**（与 `ShmPerfMonoNowNs()` 一致）以及 **wall_ns / cpu_ns**（由 `push_shm` 的 `w0,w1` 与 `c0,c1` 差分得到）。

**arena 路径说明**  
`arena_transmit_` 由 `GlobalData::IsChannelEnableArenaShm(channel_id)` 等决定（见同文件构造函数）。若走 arena 且部分代码路径在第一个 `push_shm` 之前执行较久，可能出现 **`writer_transmit` 很大但若干 `shm_*` 之和很小**——属于 **未打点区间在 transmit 包络内**，不是脚本算术错误。

### 3.4 阈值与「accounting」全量

文件：**`cyber/common/shm_perf_trace_writer.cc`**

- **`LookupChannelThresholds(channel)`**：仅对部分 channel（如 `/apollo/control`、`/apollo/planning`）配置各 phase 的 **超阈值（ns）**；未配置的 channel **整次 publish 可能完全不写 SHM 行**。
- **默认**：任一参与判定的阶段超阈 → `reason` 里拼 exceed 标签 → 写 abnormal 文件。
- **排查模式（accounting）**：环境变量  
  - `SHM_TRACE_MODE=accounting`  
  - `SHM_TRACE_CHANNELS=/apollo/control,/apollo/planning`（逗号分隔）  
  - `SHM_TRACE_DURATION_SEC`（默认 60）  
  在持续时间内，对白名单 channel **每次** 通过 Finalize 的 publish **强制** `reason=accounting` 落盘（仍受「有 perf_trace run」等条件约束：`ShmPerfTraceWriter` 读 **`.collect_active`** 取 run_id，**约 200ms 缓存** 以降低高频读文件开销）。

### 3.5 竞争（可选）

文件：**`cyber/common/shm_perf_trace_writer.cc`**、`cyber/transport/shm/segment.cc` 等  

Contention 行写入 **`write/cyber_shm_contention_<pid>.csv`**，与 write 表分离；分析脚本里可选读 contention，此处不展开。

---

## 4. 落盘文件与 CSV 形态

**根路径**（代码里写死）：`/apollo/data/perf_trace/<run_id>/write/`

| 文件 | 内容 |
|------|------|
| `cyber_shm_write_abnormal_<pid>.csv` | 默认超阈值 + accounting 时的 write trace |
| `cyber_shm_contention_<pid>.csv` | 锁等待等（schema 独立） |

### 4.1 Cyber Writer Accounting Trace **V1**（当前实现）

当 CSV 表头包含 **`phase_level`、`begin_ns`、`end_ns`** 等列时，`tools/analyze_cyber_shm.py` 识别为 **V1**，走 **write_id 聚合 + accounting top10**。

**典型列（以 `ShmPerfTraceWriter` 写入顺序为准）**  

`run_id, write_id, phase, phase_level, channel, pid, tid, begin_ns, end_ns, wall_ns, cpu_ns, msg_size, block_index, reason, flags`

- **`phase_level`**：`writer` / `leaf` / `trace`
- **`begin_ns` / `end_ns`**：单调时钟边界（与 `ShmPerfMonoNowNs()` 同源），用于与模块窗做 **区间重叠**
- **`wall_ns` / `cpu_ns`**：该段墙钟与 **当前线程 CPU 时间**差（`CLOCK_THREAD_CPUTIME_ID`）
- **`flags`**：bit0 accounting 行、bit2 等（实现见 `shm_perf_trace_writer.cc`）

### 4.2 旧版（无 V1 列）

仍可能见到仅 **`mono_ns` + 旧列** 的 abnormal 文件；脚本走 **时间窗内按 phase 求和** 的旧关联逻辑（见 `correlate_module_writes`）。

---

## 5. 分析脚本：`tools/analyze_cyber_shm.py`

### 5.1 模块窗

- 从 **`control.csv` / `planning.csv`** 等按 `MODULE_CONFIGS` 拼 **`enter_ns`～`done_ns`**，得到 **`write_ms`**。
- **`match_mode`**（默认 `pidtid`）：SHM 行需与窗的 **channel + pid (+tid)** 一致再聚合。

### 5.2 V1 路径（`correlate_accounting_v1`）

1. 用 **`begin_ns/end_ns` 与模块窗 `[enter_ns, done_ns]` 区间重叠** 取候选行（避免仅用 `end_ns` 切片漏行）。
2. **Anchor `write_id`**：依次尝试与窗有正重叠的 **`writer_body` → `writer_transmit` → `writer_copy` → `trace_finalize`**；仍无时在 **同 channel + 模块 pid** 下任取带 `write_id` 且重叠最大的一行（兜底）。
3. 用该 **`write_id` + channel (+pid，及是否放宽 tid)** 从全表聚合各 phase，填 **top10 表**（`writer_body_ms`、`trace_finalize_ms`、`transmit_wall_ms`、`transmit_cpu_ms`、`transmit_wait_ms`（已 `max(0, wall−cpu)`）等）。

**仍可能出现 NaN 的情况**

- 窗内时间重叠的 Cyber 行 **0 条**，或 **有 1 条但 channel/pid 与模块窗不一致**（例如只有别 channel 的噪声重叠）。
- **未开 accounting** 且 **未超阈** → 该次 `Write` **没有任何 CSV 行**，脚本无法关联。

### 5.3 旧路径

`writer_copy` / `writer_transmit` 等在窗内 **duration 求和**；**`gap_ms = write_ms − copy − transmit`** 会把 **finalize 写盘、未进 transmit 计时的尾巴** 以及 **abnormal-only 缺行** 混进「gap」。

---

## 6. 涉及文件清单（按角色）

| 角色 | 路径 |
|------|------|
| Writer 边界与 finalize 外包 | `cyber/node/writer.h` |
| TLS、阈值、落盘、accounting、V1 行格式 | `cyber/common/shm_perf_trace_writer.{h,cc}` |
| Transmit 内 leaf 打点 | `cyber/transport/transmitter/shm_transmitter.h` |
| channel 阈值表 | `shm_perf_trace_writer.cc` 内 `LookupChannelThresholds` |
| Arena 是否启用（与 planning 是否走 arena 分支） | `cyber/common/global_data.{h,cc}`、`cyber/conf/cyber.pb.conf`（`arena_shm_conf`） |
| control 模块窗 | `modules/control/control_component/control_component.cc` |
| 分析脚本与模块配置 | `tools/analyze_cyber_shm.py` |
| 历史设计说明 | `cyber/docs/shm_write_observability_cn.md` |

---

## 7. 常见现象与原因对照

| 现象 | 可能原因 |
|------|-----------|
| **`transmit_wall` 大、`shm_*` 之和很小** | Transmit 内 **未全部 `push_shm`**；或 **arena 前段**无 leaf；或 **CPU 在跑但未拆到 leaf**（看 **`transmit_cpu`** 与 **`transmit_wait`**）。 |
| **旧口径 `gap_ms` 大** | **`trace_finalize` + Finalize 内写文件** 不在 `writer_transmit` 里；或 **abnormal 无行**；或 **窗与 SHM 错 pid**。 |
| **V1 `module_outer_gap_ms` 仍非零** | 模块 **enter/done** 与 Cyber **mono** 边界误差；或模块夹点与 `Write()` 边界仍不完全一致（应极小）。 |
| **`writer_internal_gap_ms` 非零** | `writer_body` 内除 copy+transmit 外的 **极短代码路径**；或测量粒度。 |
| **`trace_finalize_ms` 大** | **Finalize / 写 CSV 锁竞争** 明显，解释 control 类「落盘尾巴」。 |
| **control top10 偶发 NaN** | 该慢窗内 **无匹配 channel+pid 的 anchor 行** 或 **仅一条无关行**；开 **accounting** 或查该窗 **原始 CSV** 可验证。 |
| **planning 与 control 行为不一致** | 消息大小、阈值、reader 拓扑、是否 arena **均可不同**；需分 channel 看。 |

---

## 8. 建议操作顺序（排查一次慢写）

1. 确认 **`/apollo/data/perf_trace/.collect_active`** 与本次 **`run_id`** 下 **`write/`** 有对应 pid 的 CSV。  
2. 对 control/planning 开短时 **`SHM_TRACE_MODE=accounting`** + **`SHM_TRACE_CHANNELS=...`**，复现后关回。  
3. **`python3 tools/analyze_cyber_shm.py <run_dir>`**：若识别 **V1**，看 **accounting top10**；否则看旧表 + 必要时 **`--audit-write-id`**。  
4. 对单笔 **`write_id`** 在 CSV 里 grep，核对 **`writer_body` / `writer_transmit` / `trace_finalize` / 各 `shm_*`** 的时间顺序与数值。

---

## 9. 版本与维护

本文描述以仓库内 **当前** `writer.h`、`shm_perf_trace_writer.*`、`shm_transmitter.h`、`analyze_cyber_shm.py` 为准。若后续改动 CSV 列或 TLS 语义，请同步更新本节与 `shm_write_observability_cn.md`。

---

## 10. ftrace 慢写 marker 与 dump（可选）

**目的**：超阈值落盘 abnormal CSV 时，向 **`/sys/kernel/tracing/trace_marker`** 写一行 **`SHM_SLOW_WRITE`**，便于与 **`sched_switch` / `sched_wakeup`** 对齐，分析 off-CPU。

| 组件 | 路径 |
|------|------|
| 写 marker | `cyber/common/shm_perf_trace_writer.cc`：`WriteSlowMarker`（`FinalizePublish` 写完所有 `DetailWriteShmTrace` 之后） |
| 放权 | `tools/setup_ftrace_perm.sh`（默认由 **`init_ftrace_sched.sh`** 调用，亦可单独执行） |
| 初始化 trace | `tools/init_ftrace_sched.sh`（`trace_clock=global`，`buffer_size_kb=65536`，开启 sched 事件） |
| 守护读 pipe | `tools/watch_trace.py`（默认输出 **`/apollo/data/perf_trace/ftrace_dumps/`**，可用环境变量 **`FTRACE_DUMP_DIR`** 覆盖） |

**marker 格式**（单行）  
`SHM_SLOW_WRITE channel=<name> write_id=<id> wall_ns=<ns> cpu_ns=<ns> marker_mono_ns=<ns> reason=<text>`  
其中 **`marker_mono_ns` 字段名保留**；数值为 **`FinalizePublish` 内采样的 `span_end_ns`**，与 **`ShmPerfMonoNowNs()`（`CLOCK_MONOTONIC_RAW`）** 及 SHM CSV 的 **`begin_ns`/`end_ns`** **同源**。**`wall_ns`** 为本次 publish 从 TLS **`wall_start`** 到该 **`span_end_ns`** 的墙钟跨度；**`cpu_ns`** 为 **`writer_body` 线程 CPU 差分**（无 body 时退化为 **copy+transmit** 的 `cpu_ns` 之和）。

**事后对齐（分析脚本）**：ftrace 行首时间戳 `ftrace_ts` 与内核 **`trace_clock`** 有关；从 marker 解析 **`marker_mono_ns`**（RAW 域）后，按你们选定的 **`trace_clock`** 建立 **`offset = ftrace_ts - marker_mono_ns`**，平移 sched 行后再与 CSV 的 **`begin_ns`/`end_ns`** 做区间比较（与 CSV 同域后不再需要「MONOTONIC vs RAW」混减）。

**启动顺序（典型）**：**`init_ftrace_sched.sh`**（默认**内部先执行** `setup_ftrace_perm.sh`）→ **`watch_trace.py`** → 再拉起 planning/control。若已手动做过放权且希望**不改动 chmod**、仅重置 buffer/事件，可 **`SKIP_FTRACE_PERM=1 sudo bash tools/init_ftrace_sched.sh`**。

### 10.1 Orin 宿主机：每次重启后的推荐顺序

以下在 **宿主机终端** 执行（路径按实际仓库挂载改为「宿主机路径」）。

**第一步：初始化 ftrace（内含放权）**

`init_ftrace_sched.sh` 会在配置 buffer/事件**之前**自动执行同目录下的 **`setup_ftrace_perm.sh`**（挂载 tracefs、`chmod` 放开 `trace_marker` 写与 `trace_pipe` 读）。**一条命令即可：**

```bash
sudo bash /宿主机路径/tools/init_ftrace_sched.sh
```

- 仅当需要 **跳过放权、只改 tracing 参数** 时：`SKIP_FTRACE_PERM=1 sudo bash /宿主机路径/tools/init_ftrace_sched.sh`
- 仍可 **单独**执行放权：`sudo bash /宿主机路径/tools/setup_ftrace_perm.sh`（例如只刷新权限、不 `echo > trace` 清空 buffer 时）

**内核重启后 tracefs 权限会恢复，需重新执行第一步。**

**第二步：启动守护进程**

另开 **一个** 宿主机终端，保持前台运行（关掉即停止抓 dump）：

```bash
python3 /宿主机路径/tools/watch_trace.py
```

第一步已放权时，一般 **无需**再对 `watch_trace.py` 使用 `sudo`。若跳过了放权，则需：`sudo python3 ...`。

**第三步：正常启动 Apollo**

进容器，按原有流程启动即可。带 **`WriteSlowMarker`** 的 Cyber 二进制需在重启前已编译部署。

**dump 目录**：默认 **`/apollo/data/perf_trace/ftrace_dumps`**（可用环境变量 **`FTRACE_DUMP_DIR`** 覆盖）。请确认宿主机/绑定卷上该路径存在或可写；也可用 **`mkdir -p`** 提前创建。

**注意**

- 第一步 **`sudo`** 在未免密时会提示密码；同一会话内 `sudo` 可能短时缓存。
- 第二步终端需 **一直开着**；后台可用 `nohup`。
- **`setup_ftrace_perm`** 会降低 tracefs 上部分文件的 others 权限要求，**仅建议在受控调试机/台架上使用**；生产环境请评估安全策略。
