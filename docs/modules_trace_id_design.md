# Modules Trace ID 设计与改动梳理

## 文档目标

本文档聚焦 `modules/` 下 `trace_id` 体系，回答以下问题：

- 涉及了哪些组件
- 每个组件做了哪些改动（生成 / 读取 / 透传 / 打点）
- 具体动了哪些文件
- 设计是怎样的
- trace_id 是如何沿链路向下游传递的

## 一、涉及组件总览

`trace_id` 目前覆盖的主链路组件如下：

- 感知（Perception）
  - lidar：预处理、ROI、地面分割、检测、过滤、跟踪、输出
  - camera：single-stage、multi-stage、bev、location estimation/refinement、tracking
  - radar：radar / radar4d
  - multi_sensor_fusion
- 预测（Prediction）
- 规划（Planning）
- 控制（Control）
- 守护（Guardian）
- 公共层（modules/common、basic_msgs/header）

## 二、设计核心

## 1) trace_id 的角色

- `trace_id`：一条业务链路（从感知到控制/守护）在一次处理中的主追踪 ID。
- `parent_trace_ids`：用于聚合场景（尤其 fusion）记录父链路来源。

## 2) trace_id 生成规则

位于 `modules/common/util/trace_id.h`，采用 64 位编码：

- 高 8 位：kind（链路类型）
- 次高 8 位：idx（组件/传感器索引）
- 中间 16 位：pid 低 16 位
- 低 32 位：本地自增序列（local_seq）

即：`[8b kind][8b idx][16b pid16][32b local_seq]`

## 3) 批次维度与链路维度

- `run_id`：采集批次维度（文件目录分桶）
- `trace_id`：链路因果维度（跨组件关联）
- 两者关系：正交；`run_id` 管“哪次采集”，`trace_id` 管“哪条链路”。

## 三、组件改动详情

## 1) Perception：源头生成 + 中间透传 + 融合重建

### 源头组件（生成 trace_id）

典型在入口 `Proc(...)` 生成 `trace_id`，并写入内部消息：

- lidar：`PointCloudPreprocessComponent::Proc`
- camera：`CameraDetectionSingleStageComponent::Proc`、`CameraDetectionMultiStageComponent::Proc`、`CameraDetectionBevComponent::OnReceiveImage`
- radar：`RadarDetectionComponent::Proc`、`Radar4dDetectionComponent::Proc`

### 中间组件（读取并透传）

如：

- `pointcloud_map_based_roi`
- `pointcloud_ground_detection`
- `lidar_detection`
- `lidar_detection_filter`
- `lidar_tracking`
- `camera_location_estimation`
- `camera_location_refinement`
- `camera_tracking`

这些组件均从输入消息读 `trace_id`，并写入输出消息继续传递，同时在 `APOLLO_TRACE_V2` 打点中携带。

### Fusion（生成新 trace_id + 记录 parent）

`MultiSensorFusionComponent` 的关键设计：

- 对融合结果生成新的 fusion trace（作为当前主链路 ID）
- 输出到 `PerceptionObstacles.header.trace_id`
- 同时把上游活动 trace 快照写入 `PerceptionObstacles.header.parent_trace_ids`

### LidarOutput（序列化后补写）

`LidarOutputComponent` 会在序列化后补写 `PerceptionObstacles.header.trace_id`，确保最终对外消息头字段完整。

## 2) Prediction：继承感知 trace 并继续透传

`PredictionComponent` 主要动作：

- 从 `PerceptionObstacles.header.trace_id` 读取
- 在 `FillHeader` 后显式回填 `PredictionObstacles.header.trace_id`
- 同步透传 `parent_trace_ids`
- 在各阶段 `APOLLO_TRACE_V2` 使用同一个 trace

## 3) Planning：继承预测 trace 并输出到轨迹

`PlanningComponent` 主要动作：

- 从 `PredictionObstacles.header.trace_id` 读取
- 输出时写入 `ADCTrajectory.header.trace_id`
- 规划阶段打点统一携带 trace

`OnLanePlanning` 内部阶段打点也使用轨迹头里的 `trace_id`。

## 4) Control：继承轨迹 trace 并写入控制命令

`ControlComponent` 主要动作：

- 从 `ADCTrajectory.header.trace_id` 读取
- 写入 `ControlCommand.header.trace_id`
- 在 `check_input/solve/cmd_write/output_pub` 等关键阶段打点带 trace

说明：在局部数据尚未组装完成前，早期个别打点可能记录 `trace_id=0`，属于设计内行为。

## 5) Guardian：继承控制 trace 并下发守护命令

`GuardianComponent` 主要动作：

- 从 `ControlCommand.header.trace_id` 读取
- 写入 `GuardianCommand.header.trace_id`
- 输出打点沿用该 trace

## 四、trace_id 传递路径（自上而下）

典型端到端链路如下：

1. 感知入口组件生成 `trace_id`
2. 感知内部组件逐跳透传
3. fusion 生成新主 `trace_id`，并写 `parent_trace_ids`
4. `PerceptionObstacles.header.trace_id`
5. `PredictionObstacles.header.trace_id`
6. `ADCTrajectory.header.trace_id`
7. `ControlCommand.header.trace_id`
8. `GuardianCommand.header.trace_id`

关键点：

- 跨组件通常经过 `writer/read callback` 的通道边界（线程边界）
- `trace_id` 通过消息头字段传播，不依赖线程本地状态
- 因此能够跨线程、跨模块稳定关联

## 五、变更文件清单（modules 下）

以下为 `modules/` 范围内与 `trace_id` 机制直接相关的关键文件（按功能分组）：

### 1) 公共机制与消息定义

- `modules/common_msgs/basic_msgs/header.proto`
- `modules/common/util/trace_id.h`
- `modules/common/util/perf_trace_writer.h`
- `modules/common/util/perf_trace_writer.cc`

### 2) Control / Planning / Prediction / Guardian

- `modules/control/control_component/control_component.cc`
- `modules/planning/planning_component/planning_component.cc`
- `modules/planning/planning_component/on_lane_planning.cc`
- `modules/prediction/prediction_component.cc`
- `modules/guardian/guardian_component.cc`

### 3) Perception（Lidar）

- `modules/perception/pointcloud_preprocess/pointcloud_preprocess_component.cc`
- `modules/perception/pointcloud_preprocess/pointcloud_preprocess_component.h`
- `modules/perception/pointcloud_map_based_roi/pointcloud_map_based_roi_component.cc`
- `modules/perception/pointcloud_ground_detection/pointcloud_ground_detection_component.cc`
- `modules/perception/lidar_detection/lidar_detection_component.cc`
- `modules/perception/lidar_detection_filter/lidar_detection_filter_component.cc`
- `modules/perception/lidar_tracking/lidar_tracking_component.cc`
- `modules/perception/lidar_output/lidar_output_component.cc`

### 4) Perception（Camera）

- `modules/perception/camera_detection_single_stage/camera_detection_single_stage_component.cc`
- `modules/perception/camera_detection_single_stage/camera_detection_single_stage_component.h`
- `modules/perception/camera_detection_multi_stage/camera_detection_multi_stage_component.cc`
- `modules/perception/camera_detection_multi_stage/camera_detection_multi_stage_component.h`
- `modules/perception/camera_detection_bev/camera_detection_bev_component.cc`
- `modules/perception/camera_location_estimation/camera_location_estimation_component.cc`
- `modules/perception/camera_location_refinement/camera_location_refinement_component.cc`
- `modules/perception/camera_tracking/camera_tracking_component.cc`

### 5) Perception（Radar + Fusion）

- `modules/perception/radar_detection/radar_detection_component.cc`
- `modules/perception/radar_detection/radar_detection_component.h`
- `modules/perception/radar4d_detection/radar4d_detection_component.cc`
- `modules/perception/radar4d_detection/radar4d_detection_component.h`
- `modules/perception/multi_sensor_fusion/multi_sensor_fusion_component.cc`
- `modules/perception/multi_sensor_fusion/multi_sensor_fusion_component.h`

### 6) 感知内部消息结构

- `modules/perception/common/onboard/inner_component_messages/inner_component_messages.h`
- `modules/perception/common/onboard/inner_component_messages/lidar_inner_component_messages.h`
- `modules/perception/common/onboard/inner_component_messages/camera_detection_component_messages.h`
- `modules/perception/common/base/frame.h`
- `modules/perception/common/lidar/common/lidar_frame.h`

### 7) 相关 BUILD

`trace_id` 能力接入后，多个 perception 子模块 `BUILD` 文件增加了对 trace 工具或相关 common 依赖的引用（路径较分散，按子模块维护）。

## 六、当前方案的价值

- 可以跨 perception->prediction->planning->control->guardian 做端到端耗时归因
- fusion 场景可通过 `parent_trace_ids` 回溯来源
- `run_id` + `trace_id` 双维组织，既可做批次隔离，也可做单链路关联

## 七、后续建议

- 统一约束：所有模块输出消息均在 `FillHeader` 后显式回填 `trace_id`
- 在跨线程异步路径加“trace 继承检查”单测（避免漏传）
- 对 `trace_id=0` 的早期打点做标注分类，降低分析噪声

