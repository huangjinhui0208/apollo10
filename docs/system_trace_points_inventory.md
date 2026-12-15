# 系统打点清单（按文件）

## 统计口径

本清单基于代码扫描，统计以下打点形式：

- `APOLLO_TRACE(...)`
- `APOLLO_TRACE_V2(...)`
- `WriteShmTrace(...)`（Cyber SHM 打点）

扫描范围：

- `modules/`
- `cyber/`

说明：

- 同一文件中重复调用同一 phase 仅列一次。
- `APOLLO_TRACE` 最终会展开到 `APOLLO_TRACE_V2`，但此处按源代码调用形式展示。

## 一、Cyber 打点

### `cyber/transport/shm/segment.cc`

- `shm_get_writable_block`

阶段含义：

- 统计获取可写 block 的自旋总耗时与失败原因分布（read/write/other）。

### `cyber/transport/transmitter/shm_transmitter.h`

- `shm_bytesize`
- `shm_acquire_block`
- `shm_serialize`
- `shm_msg_info`
- `shm_release_block`
- `shm_notify`

阶段含义：

- 将一次 SHM write 拆成可归因的 6 段耗时。

### `cyber/common/shm_perf_trace_writer.h`

- `WriteShmTrace` 接口声明（打点输出入口）

### `cyber/common/shm_perf_trace_writer.cc`

- `WriteShmTrace` 接口实现（落盘到 `cyber_shm_write.csv`）

## 二、Modules 打点

### `modules/control/control_component/control_component.cc`

- `check_input_enter`
- `check_input_exit`
- `solve_enter`
- `solve_exit`
- `estop_trigger`
- `proc_enter`
- `observe_done`
- `proc_ready`
- `cmd_write_enter`
- `cmd_write_done`
- `output_pub`
- `interactive_pub_enter`
- `interactive_pub_done`

### `modules/planning/planning_component/planning_component.cc`

- `proc_enter`
- `rerouting_check_enter`
- `rerouting_check_exit`
- `localview_ready`
- `checkinput_fail`
- `checkinput_pass`
- `runonce_enter`
- `runonce_exit`
- `fill_header_enter`
- `fill_header_exit`
- `writer_enter`
- `writer_done`
- `output_pub`
- `checkinput_writer_enter`
- `checkinput_writer_done`

### `modules/planning/planning_component/on_lane_planning.cc`

- `frame_init_enter`
- `frame_init_exit`
- `reference_line_enter`
- `reference_line_exit`
- `stitching_enter`
- `stitching_exit`
- `traffic_decider_enter`
- `traffic_decider_exit`
- `planner_enter`
- `planner_exit`
- `trajectory_finalize_enter`
- `trajectory_finalize_exit`

### `modules/prediction/prediction_component.cc`

- `proc_enter`
- `container_enter`
- `container_exit`
- `perception_enter`
- `perception_exit`
- `fill_header_enter`
- `fill_header_exit`
- `writer_enter`
- `writer_done`
- `output_pub`

### `modules/prediction/common/message_process.cc`

- `container_process_enter`
- `container_process_exit`
- `scenario_run_enter`
- `scenario_run_exit`
- `build_lane_graph_enter`
- `build_lane_graph_exit`
- `assign_caution_enter`
- `assign_caution_exit`
- `right_of_way_enter`
- `right_of_way_exit`
- `evaluator_enter`
- `evaluator_exit`
- `predictor_enter`
- `predictor_exit`

### `modules/guardian/guardian_component.cc`

- `proc_enter`
- `output_pub`

### `modules/perception/pointcloud_preprocess/pointcloud_preprocess_component.cc`

- `proc_enter`
- `output_pub`
- `msg_preprocess`
- `msg_output_init`
- `frame_pool`
- `tf_lookup`
- `extrinsics`
- `cloud_preprocess`

### `modules/perception/pointcloud_map_based_roi/pointcloud_map_based_roi_component.cc`

- `tick`
- `output_pub`
- `map_manager`
- `map_manager_done`
- `roi_filter`
- `roi_filter_done`

### `modules/perception/pointcloud_ground_detection/pointcloud_ground_detection_component.cc`

- `tick`
- `output_pub`
- `ground_detector`
- `ground_detector_done`

### `modules/perception/lidar_detection/lidar_detection_component.cc`

- `proc_enter`
- `output_pub`
- `detector_enter`
- `detector_exit`
- `object_builder_enter`
- `object_builder_exit`

### `modules/perception/lidar_detection_filter/lidar_detection_filter_component.cc`

- `proc_enter`
- `output_pub`

### `modules/perception/lidar_tracking/lidar_tracking_component.cc`

- `proc_enter`
- `output_pub`

### `modules/perception/lidar_output/lidar_output_component.cc`

- `tick`
- `extract_objects`
- `extract_objects_done`
- `serialize`
- `serialize_done`
- `output_pub`

### `modules/perception/camera_detection_single_stage/camera_detection_single_stage_component.cc`

- `tick`
- `output_pub`
- `fill_image`
- `get_tf`
- `detector`

### `modules/perception/camera_detection_multi_stage/camera_detection_multi_stage_component.cc`

- `tick`
- `output_pub`
- `fill_image`
- `get_tf`
- `detector`

### `modules/perception/camera_detection_bev/camera_detection_bev_component.cc`

- `tick`
- `receive_images`
- `detect`
- `get_tf`
- `transform_to_world`
- `make_msg`
- `write`
- `output_pub`

### `modules/perception/camera_location_estimation/camera_location_estimation_component.cc`

- `tick`
- `copy_message`
- `transform`
- `output_pub`

### `modules/perception/camera_location_refinement/camera_location_refinement_component.cc`

- `tick`
- `postprocessor`
- `output_pub`

### `modules/perception/camera_tracking/camera_tracking_component.cc`

- `tick`
- `output_pub`
- `copy_timestamp`
- `create_frame`
- `tracker`

### `modules/perception/radar_detection/radar_detection_component.cc`

- `tick`
- `output_pub`
- `preprocessor`
- `preprocessor_done`
- `get_tf`
- `get_tf_done`
- `get_car_speed`
- `get_roi`
- `perception`
- `perception_done`

### `modules/perception/radar4d_detection/radar4d_detection_component.cc`

- `tick`
- `output_pub`
- `frame_init`
- `get_tf`
- `get_tf_done`
- `get_car_speed`
- `get_roi`
- `preprocessor`
- `preprocessor_done`
- `perception`
- `perception_done`

### `modules/perception/multi_sensor_fusion/multi_sensor_fusion_component.cc`

- `tick`
- `output_pub`
- `fusion_process`
- `fusion_process_done`
- `roi_check`
- `serialize`
- `serialize_done`

### `modules/perception/traffic_light_detection/traffic_light_detection_component.cc`

- `tick`
- `proc`
- `write`
- `output_pub`

### `modules/perception/traffic_light_region_proposal/traffic_light_region_proposal_component.cc`

- `tick`
- `check_camera`
- `update_camera_selection`
- `sync_info`
- `fill_image`
- `timestamp_monitor`
- `verify_projection`
- `write`
- `output_pub`

### `modules/perception/traffic_light_recognition/traffic_light_recognition_component.cc`

- `tick`
- `proc`
- `write`
- `output_pub`

### `modules/perception/traffic_light_tracking/traffic_light_tracking_component.cc`

- `tick`
- `proc`
- `track`
- `sync_v2x`
- `transform_output`
- `output_pub`

### `modules/perception/motion_service/motion_service_component.cc`

- `image_tick`
- `receive_image`
- `localization_tick`
- `process_status`
- `add_motion`
- `publish_tick`
- `get_buffer`
- `output_pub`

### `modules/canbus/canbus_component.cc`

- `proc_enter`
- `publish_chassis`

## 三、打点宏定义文件

### `modules/common/util/perf_trace_writer.h`

- `APOLLO_TRACE_V2` 宏定义
- `APOLLO_TRACE` 宏定义（对 V2 的封装）

该文件不属于业务阶段打点调用点，但定义了系统主要打点入口。

## 四、快速使用建议

- 排查端到端时延：优先看 `planning/control/prediction` 的 `*_enter/*_exit` 与 `writer_*`、`output_pub`。
- 排查感知内部阶段：看各 perception 组件的算法 phase（如 `detector`、`tracker`、`preprocessor`）。
- 排查 Cyber SHM 写慢：看 `shm_acquire_block`、`shm_get_writable_block`、`shm_notify`。

