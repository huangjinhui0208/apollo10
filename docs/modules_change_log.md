# Apollo modules 改动记录

> **基线**: Apollo v10.0 官方源码 (`https://github.com/ApolloAuto/apollo`, tag `v10.0.0`)  
> **对比**: 当前 `modules/` vs Apollo 原生 v10.0  
> **生成**: 2026-06-30

---

## 目录

1. 新增文件
2. 代码改动
3. 配置改动
4. 改动影响总结

---

## 1. 新增文件（原生 Apollo v10.0 不存在）

### 1.1 `modules/common/util/trace_id.h`

E2E trace_id 编码方案。当前代码 [trace_id.h](file:///media/ssd/apollo10/modules/common/util/trace_id.h) — 原生 Apollo v10.0 **无此文件**。

```cpp
// trace_id 位布局: [8b kind][8b idx][16b pid16][32b local_seq]
constexpr uint8_t kTraceKindLidar        = 0x01;
constexpr uint8_t kTraceKindCamera       = 0x02;
constexpr uint8_t kTraceKindRadar        = 0x03;
constexpr uint8_t kTraceKindFusion       = 0xF0;
constexpr uint8_t kTraceKindTrafficLight = 0xFE;
constexpr uint8_t kTraceKindLane         = 0xFF;

inline uint64_t MakeTraceId(uint8_t kind, uint8_t idx, uint32_t local_seq);
inline uint8_t   TraceKind(uint64_t tid);
inline uint8_t   TraceIdx(uint64_t tid);
inline uint32_t  TraceSeq(uint64_t tid);
```

### 1.2 `modules/common/util/trace_header_util.h`

跨模块 trace 传播。当前代码 [trace_header_util.h](file:///media/ssd/apollo10/modules/common/util/trace_header_util.h) — 原生 Apollo **无此文件**。

```cpp
void CopyTraceHeaderFields(const Header& src, Header* dst);
uint64_t PrimaryParentTraceId(const Header& h);
uint32_t ParentTraceCount(const Header& h);
```

### 1.3 `modules/common/util/lidar_audit_logger.h` + `.cc`

Lidar 管线时间戳审计日志（JSONL 格式，**默认关闭**）。原生 Apollo **无此文件**。

```cpp
class LidarAuditLogger {
  static constexpr bool kLidarAuditEnabled = false;
  void LogPointCloud(...);
  void LogLidarFrameMessage(...);
  void LogSensorFrameMessage(...);
  void LogPerceptionObstaclesPb(...);
};
```

### 1.4 `modules/dreamview_plus/conf/hmi_modes/external_sim.pb.txt`

Carla 外部仿真 HMI 模式配置。原生 Apollo **无此文件**。

---

## 2. 代码改动

### 2.1 `modules/common_msgs/basic_msgs/header.proto`

```diff
 message Header {
   // ... 原有 9 个字段 ...
+
+  // ===== Tracing v2 =====
+  optional fixed64 trace_id = 100;
+  repeated fixed64 parent_trace_ids = 101;
+  // ======================
 }
```

原生: 无 trace_id/parent_trace_ids。当前: 新增 2 个字段。optional/repeated，不设值时不占字节。

---

### 2.2 `modules/common/util/util.h`

```diff
 // 文件末尾新增:
+template <typename SrcMsg, typename DstMsg>
+inline void CopyTraceId(const SrcMsg& src, DstMsg* dst) {
+  if (src.header().trace_id() != 0) {
+    dst->mutable_header()->set_trace_id(src.header().trace_id());
+  }
+  for (auto p : src.header().parent_trace_ids()) {
+    dst->mutable_header()->add_parent_trace_ids(p);
+  }
+}
```

原生: 无此函数。当前: 新增 `CopyTraceId` 模板。

---

### 2.3 `modules/common/util/BUILD`

原生: 无 trace_id/trace_header_util/lidar_audit_logger 三个 target。当前: 新增这三个 target。`perf_trace_writer` deps 从 `[]` 改为 `[":trace_id", ":trace_header_util"]`。

---

### 2.4 `modules/common/util/perf_trace_writer.h` + `.cc`

```diff
// 核心变更: 从单一宽表扩展为 4 种表 + 8 个 macro
```

| 项目 | 原生 v10.0 | 当前 |
|------|-----------|------|
| 输出根目录 | `/apollo/data/perf_trace/{run_id}/` | `/apollo/data/scb_data/{run_id}/trace/` |
| 触发文件 | `/apollo/data/perf_trace/.collect_active` | `/apollo/data/scb_data/.collect_active` |
| 表类型 | 1 种 (LEGACY_WIDE) | 4 种 (LEGACY + EVENTS + MSG_CTX + FUSION_INPUTS) |
| macros | 仅 `APOLLO_TRACE` | 8 个 macros |
| trace_id/parent_trace | 无 | 有 |
| measurement_time_ns | 无 | 有 |

新增 struct: `EventRow`, `EdgeRow`, `FusionInputRow`。新增表: `events/{module}.{pid}.csv`, `message_context/{module}.{pid}.csv`, `fusion_inputs/{module}.{pid}.csv`。旧 macro `APOLLO_TRACE` 保留兼容。

---

### 2.5 `modules/perception/pointcloud_preprocess/pointcloud_preprocess_component.cc`

原生代码: `Proc()` 无任何 trace 打点，`InternalProc(in_msg, out_msg)` 只有处理逻辑。

```diff
 #include "modules/perception/pointcloud_preprocess/pointcloud_preprocess_component.h"
+#include "modules/common/util/trace_id.h"
+#include "modules/common/util/lidar_audit_logger.h"

 bool PointCloudPreprocessComponent::Proc(...) {
   PERF_FUNCTION()
-  AINFO << "Enter pointcloud preprocess ...";
+  // 生成 lidar trace_id
+  static std::atomic<uint32_t> s_lidar_local_seq{0};
+  const uint64_t trace_id = MakeTraceId(kTraceKindLidar, 0,
+      s_lidar_local_seq.fetch_add(1));
+
+  APOLLO_TRACE_INPUT("perception.pointcloud_preprocess", "proc_enter",
+      trace_id, 0, ...);
+  LidarAuditLogger::Instance().LogPointCloud("A_pointcloud_input", "input",
+      trace_id, message);

   auto out_message = std::make_shared<onboard::LidarFrameMessage>();
-  bool status = InternalProc(message, out_message);
+  out_message->trace_id_ = trace_id;          // ← 传播到下游
+  bool status = InternalProc(message, out_message, trace_id);

+  LidarAuditLogger::Instance().LogLidarFrameMessage("B_...", "output_before_write",
+      trace_id, out_message);
   if (status) {
     writer_->Write(out_message);
   }
+  APOLLO_TRACE_OUTPUT("perception.pointcloud_preprocess", "output_pub",
+      trace_id, 0, ...);
   return status;
 }

-  bool InternalProc(in_msg, out_msg);
+  bool InternalProc(in_msg, out_msg, uint64_t trace_id);
```

**影响**: 纯 trace 观测。trace_id 通过 `out_message->trace_id_` 传播到整个 lidar 管线。


---

### 2.6 `modules/prediction/prediction_component.cc`

**原生 v10.0**: `PredictionEndToEndProc()` **无任何 trace 打点**。代码流程: `FillHeader()` → `prediction_writer_->Write()` → 结束。

**当前**: 在 `FillHeader()` 前后插入大量 trace 打点，关键是在 FillHeader 后恢复 trace：

```diff
  bool PredictionComponent::PredictionEndToEndProc(...) {
-   // 无 trace 打点
-   message_process_->OnPerception(perception_msg, &prediction_obstacles);
+   APOLLO_TRACE_INPUT_HDR("prediction", "proc_enter",
+       perception_msg->header(), 0, ...);
+
+   message_process_->OnPerception(perception_msg, &prediction_obstacles);

    FillHeader(node_->Name(), &prediction_obstacles);
+
+   // FillHeader 会覆写 header，所以在这之后恢复 trace_id
+   if (perception_msg->header().has_trace_id()) {
+     prediction_obstacles.mutable_header()->set_trace_id(
+         perception_msg->header().trace_id());
+   }
+   for (auto ptid : perception_msg->header().parent_trace_ids()) {
+     prediction_obstacles.mutable_header()->add_parent_trace_ids(ptid);
+   }
+
+   APOLLO_TRACE_EVENT("prediction", "writer_enter", out_tid, 0);
    prediction_writer_->Write(prediction_obstacles);
+   APOLLO_TRACE_EVENT("prediction", "writer_done", out_tid, 0);
+
+   APOLLO_TRACE_OUTPUT_HDR("prediction", "output_pub", ...);
  }
```

**影响**: 纯 trace 观测。`FillHeader` 后的 trace 恢复确保了 trace_id 传播到 planning 时不丢失。

---

### 2.7 `modules/prediction/common/message_process.cc`

```diff
  void MessageProcess::OnPerception(...) {
+   const uint64_t trace_id = perception_obstacles.header().trace_id();
+   APOLLO_TRACE_EVENT("prediction","evaluator_enter",trace_id,0);
    evaluator_manager->Run(...);
+   APOLLO_TRACE_EVENT("prediction","evaluator_exit",trace_id,0);

+   APOLLO_TRACE_EVENT("prediction","predictor_enter",trace_id,0);
    predictor_manager->Run(...);
+   APOLLO_TRACE_EVENT("prediction","predictor_exit",trace_id,0);
  }
```

---

### 2.8 `modules/planning/planning_component/planning_component.cc`

```diff
+ #include "modules/common/util/trace_header_util.h"
+
+ namespace {
+ void CopyPredictionHeaderTraceFields(
+     const std::shared_ptr<PredictionObstacles>& pred,
+     ADCTrajectory* traj) {
+   CopyTraceHeaderFields(pred->header(), traj->mutable_header());
+ }
+ }

  bool PlanningComponent::Proc(...) {
+   APOLLO_TRACE_INPUT_HDR("planning", "proc_enter", pred_hdr, 0, ...);
+   APOLLO_TRACE_EVENT("planning", "runonce_enter", plan_tid, 0);
    planning_base_->RunOnce(local_view_, &adc_trajectory_pb);
+   APOLLO_TRACE_EVENT("planning", "runonce_exit", plan_tid, 0);

    FillHeader(node_->Name(), &adc_trajectory_pb);
+   // 从 prediction header 复制 trace_id 到 planning 输出
+   CopyPredictionHeaderTraceFields(local_view_.prediction_obstacles,
+                                   &adc_trajectory_pb);

+   APOLLO_TRACE_EVENT("planning", "writer_enter", out_tid, 0);
    planning_writer_->Write(adc_trajectory_pb);
+   APOLLO_TRACE_EVENT("planning", "writer_done", out_tid, 0);
+   APOLLO_TRACE_OUTPUT_HDR("planning", "output_pub", ...);
  }
```

**影响**: 纯 trace 观测。

---

### 2.9 `modules/planning/planning_component/on_lane_planning.cc`

**原生 v10.0**: `RunOnce()` 连续执行 6 个阶段，无中间打点，无中文注释。

**当前**: 每个阶段前后用 `APOLLO_TRACE_EVENT` 打点 + 中文注释标注阶段名和排查方向：

```diff
  void OnLanePlanning::RunOnce(const LocalView& local_view, ADCTrajectory* ptr) {
+   const uint64_t trace_id = ptr->header().trace_id();

+   // 1. frame_init: InitFrame + VehicleStateProvider
+   APOLLO_TRACE_EVENT("planning","frame_init_enter",trace_id,0);
    [原有 InitFrame 代码]
+   APOLLO_TRACE_EVENT("planning","frame_init_exit",trace_id,0);

+   // 2. reference_line
+   APOLLO_TRACE_EVENT("planning","reference_line_enter",trace_id,0);
    [原有 ReferenceLineProvider 代码]
+   APOLLO_TRACE_EVENT("planning","reference_line_exit",trace_id,0);

+   // 3. stitching: TrajectoryStitcher
+   APOLLO_TRACE_EVENT("planning","stitching_enter",trace_id,0);
    [原有 Stitcher 代码]
+   APOLLO_TRACE_EVENT("planning","stitching_exit",trace_id,0);

+   // 4. traffic_decider
+   APOLLO_TRACE_EVENT("planning","traffic_decider_enter",trace_id,0);
    [原有 traffic_decider 代码]
+   APOLLO_TRACE_EVENT("planning","traffic_decider_exit",trace_id,0);

+   // 5. planner (通常最慢)
+   APOLLO_TRACE_EVENT("planning","planner_enter",trace_id,0);
    status = Plan(start_timestamp, stitching_trajectory, ptr);
+   APOLLO_TRACE_EVENT("planning","planner_exit",trace_id,0);

+   // 6. trajectory_finalize
+   APOLLO_TRACE_EVENT("planning","trajectory_finalize_enter",trace_id,0);
    [原有 Finalize 代码]
+   APOLLO_TRACE_EVENT("planning","trajectory_finalize_exit",trace_id,0);
  }
```

**影响**: 纯 trace 观测。将原先的 planning 黑盒拆为 6 个可观测阶段。


---

### 2.10 `modules/control/control_component/control_component.cc`

**原生 v10.0**: 无任何 `APOLLO_TRACE_*` 打点。`Proc()` 直接 `ProduceControlCommand()` → `FillHeader()` → `Write()`。

**当前**: 迁移到新 trace API，覆盖 10+ 个阶段：

```diff
  bool ControlComponent::Proc(...) {
+   APOLLO_TRACE_INPUT_HDR("control", "proc_enter", local_view_->header(), ...);
+
    [原有: 合并 chassis/pad/landing_signal 到 local_view]
+   APOLLO_TRACE_EVENT("control", "observe_done", trace_id, proc_id);

    ProduceControlCommand(local_view_, &control_cmd_);
    // ProduceControlCommand 内部:
+   APOLLO_TRACE_EVENT("control", "proc_ready", ...);   // 含 measurement_time_ns
+   APOLLO_TRACE_EVENT("control", "check_input_enter", ...);
    StatusCheck(local_view);
+   APOLLO_TRACE_EVENT("control", "check_input_exit", ...);
+   APOLLO_TRACE_EVENT("control", "checktimestamp_result", ...);
+   APOLLO_TRACE_EVENT("control", "solve_enter", ...);
    controller_agent_->ComputeControlCommand(local_view);
+   APOLLO_TRACE_EVENT("control", "solve_exit", ...);
+   APOLLO_TRACE_EVENT("control", "estop_trigger", ...);
+   APOLLO_TRACE_V2("control", "write_enter", ...);

    FillHeader(node_->Name(), &control_cmd_);
+   // FillHeader 后恢复 trace_id
+   control_cmd_.mutable_header()->set_trace_id(trace_id);
    control_cmd_writer_->Write(control_cmd_);
+   APOLLO_TRACE_EVENT("control", "write_done", ...);
+   APOLLO_TRACE_OUTPUT_HDR("control", "output_pub", ...);
  }
```

**影响**: 纯 trace 观测。核心控制算法未变。

---

### 2.11 `modules/guardian/guardian_component.cc`

```diff
+ #include "modules/common/util/trace_header_util.h"
+ #include <atomic>

  bool GuardianComponent::Proc() {
+   const uint32_t proc_id = guardian_proc_cycle_id_.fetch_add(1) + 1u;
+   APOLLO_TRACE_INPUT("guardian", "proc_enter", in_tid, proc_id, ...);

    if (safety_mode_triggered) {
      TriggerSafetyMode();
    } else {
      PassThroughControlCommand();
    }
    FillHeader(node_->Name(), &guardian_cmd_);
+   // 从 control_cmd header 透传 trace 到 guardian 输出
+   CopyTraceHeaderFields(control_cmd_.header(), guardian_cmd_.mutable_header());
    guardian_writer_->Write(guardian_cmd_);
+
+   APOLLO_TRACE_OUTPUT_HDR("guardian", "output_pub", proc_id, ...);
  }

+ // in .h:
+ std::atomic<uint32_t> guardian_proc_cycle_id_{0};
```

---

### 2.12 `modules/canbus/canbus_component.cc`

```diff
  bool CanbusComponent::Proc() {
+   const uint32_t proc_id = ++canbus_proc_cycle_id_;
+   APOLLO_TRACE_INPUT("canbus", "proc_enter", cmd_trace_id, proc_id, ...);

    PublishChassis();

+   APOLLO_TRACE_OUTPUT("canbus", "output_pub", cmd_trace_id, proc_id, ...);
  }

+ // in .h:
+ uint32_t canbus_proc_cycle_id_{0};
```

---

### 2.13 Perception 子模块 (19 个)

以下各子模块原生 v10.0 **无任何 APOLLO_TRACE_* 宏调用**。当前均在 `Proc()/InternalProc()` 入口/出口新增 `APOLLO_TRACE_INPUT/OUTPUT/EVENT` 打点：

| 模块 | 改动 | 新增内容 |
|------|------|---------|
| camera_detection_bev | .cc + .h + BUILD | proc_enter/exit + source_ts_ns_ |
| camera_detection_multi_stage | .cc + .h + BUILD | proc_enter/exit |
| camera_detection_single_stage | .cc + .h + BUILD | proc_enter/exit |
| camera_location_estimation | .cc + .h + BUILD | proc_enter/exit |
| camera_location_refinement | .cc + .h + BUILD | proc_enter/exit |
| camera_tracking | .cc + BUILD | proc_enter/exit |
| lane_detection | .cc | 宏更新(+1/-1) |
| lidar_detection | .cc + BUILD | proc_enter/algo_begin/algo_end/output_pub + audit logger |
| lidar_detection_filter | .cc + BUILD | 输入/输出边界 |
| lidar_output | .cc + BUILD | 输入/输出边界 |
| lidar_tracking | .cc + BUILD | proc_enter/exit |
| motion_service | .cc + .h + BUILD | 输入/输出边界 |
| pointcloud_ground_detection | .cc + BUILD | proc_enter/exit |
| pointcloud_map_based_roi | .cc + BUILD | proc_enter/exit |
| radar4d_detection | .cc + .h + BUILD | proc_enter/exit |
| radar_detection | .cc + .h + BUILD | proc_enter/exit |
| traffic_light_detection | .cc + BUILD | proc_enter/exit |
| traffic_light_recognition | .cc + BUILD | proc_enter/exit |
| traffic_light_region_proposal | .cc + BUILD | proc_enter/exit |
| traffic_light_tracking | .cc + BUILD | proc_enter/exit |

内部消息结构体新增 trace 字段: `camera_detection_component_messages.h`, `inner_component_messages.h`, `lidar_inner_component_messages.h`, `frame.h`, `lidar_frame.h`。

**所有以上 perception 改动均为纯 trace 观测，不改变业务逻辑。**

---

### 2.14 `modules/planning/tasks/fallback_path/fallback_path.cc` — **业务逻辑变更**

**原生 v10.0**: ADC 超出 lane boundary → FallbackPath 直接失败。

**当前**: 引入 `kRecoveryBuffer = 0.1`（10cm），对前 3 个 knot 扩展边界：

```diff
  bool FallbackPath::DecidePathBounds(std::vector<PathBoundary>* boundary) {
    // ... ExtendBoundaryByADC ...

+   {
+     double adc_l = init_sl_state_.second[0];
+     constexpr double kRecoveryBuffer = 0.1;
+     constexpr size_t kExtendKnots = 3;
+     size_t n = std::min(kExtendKnots, path_bound.size());
+     for (size_t i = 0; i < n; ++i) {
+       if (adc_l > path_bound[i].l_upper.l)
+         path_bound[i].l_upper.l = adc_l + kRecoveryBuffer;
+       if (adc_l < path_bound[i].l_lower.l)
+         path_bound[i].l_lower.l = adc_l - kRecoveryBuffer;
+     }
+   }

    path_bound.set_label(absl::StrCat("fallback/", "self"));
  }
```

**影响**: 轻微越线时增加恢复成功率。仅在正常 planning 失败时触发 fallback 使用。

---

### 2.15 `modules/planning/tasks/lane_follow_path/lane_follow_path.cc` — **业务逻辑变更**

**原生 v10.0**: ADC 超出 lane boundary → 直接 return false。

**当前**: 区分轻度/重度越线：

```diff
- if (init_sl_state_.second[0] > path_bound[0].l_upper.l ||
-     init_sl_state_.second[0] < path_bound[0].l_lower.l) {
-   AINFO << "not in self lane ...";
-   return false;
+ double adc_l = init_sl_state_.second[0];
+ constexpr double kRecoveryBuffer = 0.1;
+ constexpr double kMaxRecovery = 0.2;
+ constexpr size_t kExtendKnots = 3;
+
+ // 重度越界 (>0.2) → 仍然失败
+ if (adc_l > path_bound[0].l_upper.l + kMaxRecovery ||
+     adc_l < path_bound[0].l_lower.l - kMaxRecovery) {
+   AINFO << "Too far out of lane, giving up.";
+   return false;
+ }
+
+ // 轻度越界 (<0.2) → 扩展前 3 个 knot 边界
+ for (size_t i = 0; i < std::min(kExtendKnots, path_bound.size()); ++i) {
+   if (adc_l > path_bound[i].l_upper.l)
+     path_bound[i].l_upper.l = adc_l + kRecoveryBuffer;
+   if (adc_l < path_bound[i].l_lower.l)
+     path_bound[i].l_lower.l = adc_l - kRecoveryBuffer;
+ }
```

**影响**: 改变 LaneFollow 正常路径的边界约束。

---

### 2.16 `modules/perception/lidar_detection/detector/center_point_detection/center_point_detection.cc` — **业务逻辑变更**

**重大修改**，`Init()` 和 `Detect()` 函数逻辑重构（+122/-74 行）。原生: 仅 PaddlePaddle 推理。当前: 同时支持 TensorRT 推理 + refine 打点。推理引擎从 Paddle→TRT 切换。

### 2.17 `modules/perception/multi_sensor_fusion/multi_sensor_fusion_component.cc` — **业务逻辑变更**

新增大量 trace 代码（+204/-10 行），记录多传感器融合的每个子传感器输入信息到 `FUSION_INPUTS` 表。

