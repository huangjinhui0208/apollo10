# Cyber SHM 打点改造说明

## 背景与目标

本次改造遵循以下原则：

- 最小侵入
- 不改业务逻辑
- 能与模块层打点关联

目标是补齐 Cyber SHM 写路径观测能力，定位一次 Write 变慢的具体阶段，并识别 `AcquireBlock` 慢时的主要等待原因（Reader 占用 / Writer 占用 / 其他）。

## 变更范围

### 必改文件

- `cyber/common/shm_perf_trace_writer.h`（新增）
- `cyber/common/shm_perf_trace_writer.cc`（新增）
- `cyber/transport/shm/block.h`
- `cyber/transport/shm/block.cc`
- `cyber/transport/shm/segment.cc`
- `cyber/transport/transmitter/shm_transmitter.h`
- `cyber/common/BUILD`

### 未引入的依赖方向

- 未引入 `cyber -> modules/common` 反向依赖
- 打点能力统一放在 `cyber/common`

## 核心改动说明

## 1) 新增 Cyber 层 SHM 打点工具

新增轻量工具：

- `cyber/common/shm_perf_trace_writer.h`
- `cyber/common/shm_perf_trace_writer.cc`

提供能力：

1. 检查 `/apollo/data/perf_trace/.collect_active` 是否存在
2. 读取 `run_id`
3. 输出到 `/apollo/data/perf_trace/<run_id>/cyber_shm_write.csv`
4. 提供统一接口 `WriteShmTrace(const ShmTraceRow&)`
5. 提供单调时钟接口 `ShmPerfMonoNowNs()`

CSV 头定义：

`run_id,phase,mono_ns,pid,tid,channel,channel_id,msg_size,block_index,cost_ns,try_count,fail_read_count,fail_write_count,fail_other_count`

说明：

- `trace_id` 和 `write_span_id` 暂未引入（与本轮目标一致）
- 当采集未激活时自动关闭文件并静默返回，避免热路径额外负担

## 2) block 仅增加观测能力

文件：

- `cyber/transport/shm/block.h`
- `cyber/transport/shm/block.cc`

改动：

- 保留原接口 `bool TryLockForWrite();`
- 新增重载 `bool TryLockForWrite(int32_t* observed_lock_num);`
- 原接口改为委托新重载：`TryLockForWrite(nullptr)`

行为：

- 加锁失败时，通过 `observed_lock_num` 返回当前观测锁值
- 加锁成功时，`observed_lock_num` 返回 `kWriteExclusive`
- 未在 `block.cc` 写 CSV，避免高频自旋场景下 IO 污染性能

## 3) segment 统计可写 block 获取自旋信息

文件：

- `cyber/transport/shm/segment.cc`

关键函数：

- `Segment::GetNextWritableBlockIndex()`

新增统计维度：

- `try_count`
- `fail_read_count`
- `fail_write_count`
- `fail_other_count`
- `cost_ns`（从开始尝试到成功拿到 block）

判定逻辑：

- 调用 `TryLockForWrite(&observed_lock)`
- 失败后根据 `observed_lock` 分类：
  - `> 0` 记为 `fail_read_count`
  - `< 0` 记为 `fail_write_count`
  - `== 0` 记为 `fail_other_count`

记录策略：

- 成功拿到 block 后，仅在以下条件记录：
  - `try_count > 1`，或
  - `cost_ns > 100000`（100us）
- phase 固定为：`shm_get_writable_block`

该数据可用于回答：

- Write 慢是否主要卡在获取可写 block
- 失败主要由 Reader 占用还是 Writer 占用引起

## 4) shm_transmitter 分阶段耗时拆分

文件：

- `cyber/transport/transmitter/shm_transmitter.h`

关键函数：

- `ShmTransmitter<M>::Transmit(...)`

新增阶段打点（phase）：

- `shm_bytesize`
- `shm_acquire_block`
- `shm_serialize`
- `shm_msg_info`
- `shm_release_block`
- `shm_notify`

每个阶段记录：

- `mono_ns`
- `channel`
- `channel_id`
- `msg_size`
- `block_index`（无 block 时为 `-1`）
- `cost_ns`
- `pid` / `tid`（由 writer 填充）

说明：

- 非 arena 路径完整拆分上述 6 段
- arena 分支中，串行化到普通 block 的路径也按阶段记录
- 不改变原有成功/失败分支和返回语义，仅增加观测

## 5) 构建调整

文件：

- `cyber/common/BUILD`

改动：

- 将 `shm_perf_trace_writer.cc` 加入 `cyber_common` 的 `srcs`
- 将 `shm_perf_trace_writer.h` 加入 `cyber_common` 的 `hdrs`

依赖方向保持：

- `cyber/transport -> cyber/common`

## 数据解读建议

当发现某次 SHM Write 延迟升高时，可按如下顺序排查：

1. 看 `shm_acquire_block.cost_ns` 是否突出  
   - 若突出，再看同次附近的 `shm_get_writable_block`
2. 看 `shm_get_writable_block.try_count` 是否高  
3. 看失败构成：
   - `fail_read_count` 高：更多是 Reader 占用导致 Writer 自旋
   - `fail_write_count` 高：更多是 Writer 之间竞争
4. 若 `shm_serialize` 高：关注消息体积与序列化成本
5. 若 `shm_notify` 高：关注 notifier/eventfd 路径调度开销

## 本次改造边界

- 未引入业务逻辑修改
- 未修改 SHM 协议结构
- 未新增跨层复杂依赖
- 未引入 `trace_id` / `write_span_id`

## 验证状态

- 已完成代码级改造与静态检查（IDE lints 无新增错误）
- 当前环境未提供 `bazel` 命令，未在本会话内完成目标编译验证

建议在可用构建环境执行最小目标编译验证：

- `//cyber/transport:cyber_transport`

