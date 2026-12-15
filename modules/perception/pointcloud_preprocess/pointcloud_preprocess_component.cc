/******************************************************************************
 * Copyright 2023 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

#include "modules/perception/pointcloud_preprocess/pointcloud_preprocess_component.h"

#include "cyber/profiler/profiler.h"
#include "cyber/time/clock.h"
#include "modules/common/util/trace_id.h"
#include "modules/perception/common/algorithm/sensor_manager/sensor_manager.h"
#include "modules/perception/common/lidar/common/lidar_frame_pool.h"
#include "modules/common/util/perf_trace_writer.h"

namespace apollo {
namespace perception {
namespace lidar {

using apollo::cyber::Clock;
using apollo::cyber::common::GetAbsolutePath;

std::atomic<uint32_t> PointCloudPreprocessComponent::seq_num_{0};

bool PointCloudPreprocessComponent::Init() {
  PointCloudPreprocessComponentConfig comp_config;
  if (!GetProtoConfig(&comp_config)) {
    AERROR << "Get PointCloudPreprocessComponentConfig file failed";
    return false;
  }
  AINFO << "PointCloud Preprocess Component Configs: "
        << comp_config.DebugString();

  output_channel_name_ = comp_config.output_channel_name();
  sensor_name_ = comp_config.sensor_name();
  // Use sensor_name as lidar to novatel child_frame_id. If not equal
  // we can use `sensor_info_` to get child_frame_id
  lidar2novatel_tf2_child_frame_id_ = comp_config.sensor_name();
  lidar_query_tf_offset_ =
      static_cast<float>(comp_config.lidar_query_tf_offset());

  auto plugin_param = comp_config.plugin_param();
  std::string cloud_preprocessor_name = plugin_param.name();
  config_path_ = plugin_param.config_path();
  config_file_ = plugin_param.config_file();
  cloud_preprocessor_ = BasePointCloudPreprocessorRegisterer::GetInstanceByName(
      cloud_preprocessor_name);
  CHECK_NOTNULL(cloud_preprocessor_);
  // writer
  writer_ =
      node_->CreateWriter<onboard::LidarFrameMessage>(output_channel_name_);

  if (!InitAlgorithmPlugin()) {
    AERROR << "Failed to init pointcloud preprocess component plugin.";
    return false;
  }

  return true;
}

bool PointCloudPreprocessComponent::Proc(
    const std::shared_ptr<drivers::PointCloud>& message) {
  PERF_FUNCTION()
  // ===== Tracing: generate trace_id =====
  static std::atomic<uint32_t> s_lidar_local_seq{0};
  const uint64_t trace_id = ::apollo::common::util::MakeTraceId(
      ::apollo::common::util::kTraceKindLidar,
      0 /*idx*/,
      s_lidar_local_seq.fetch_add(1, std::memory_order_relaxed));
  const bool trace_valid = (trace_id != 0);
  // =========================================
  AINFO << std::setprecision(16)
        << "Enter pointcloud preprocess component, message timestamp: "
        << message->measurement_time()
        << " current timestamp: " << Clock::NowInSeconds();

  uint64_t lidar_timestamp_ns = 0;
  if (message->has_header() && message->header().has_lidar_timestamp()) {
    lidar_timestamp_ns = message->header().lidar_timestamp();
  }

  uint32_t header_sequence_num = 0;
  if (message->has_header() && message->header().has_sequence_num()) {
    header_sequence_num = message->header().sequence_num();
  }

  // 根据配置 sensor_name 选择输入 channel（与 velodyne128 / lidar128 等命名对齐）
  const std::string input_channel =
      (sensor_name_ == "velodyne128" || sensor_name_ == "lidar128")
          ? "/apollo/sensor/lidar128/compensator/PointCloud2"
          : "/apollo/sensor/velodyne64/compensator/PointCloud2";

  const uint64_t preproc_enter_ns = ::apollo::common::util::MonoNowNs();
  const double sensor_time = message->measurement_time();
  const double ingress_ms = (Clock::NowInSeconds() - sensor_time) * 1e3;

  APOLLO_TRACE_INPUT(
      "perception.pointcloud_preprocess", "proc_enter", trace_id, 0,
      trace_valid, input_channel.c_str(), header_sequence_num,
      lidar_timestamp_ns, 0);
  ::apollo::common::util::ScopedPerfTraceEvent proc_exit_trace(
      "perception.pointcloud_preprocess", "proc_exit", trace_id, 0);

  if (trace_valid) {
    ::apollo::common::util::TraceAnchorRow anchor;
    anchor.trace_id = trace_id;
    anchor.sensor_kind = "lidar";
    anchor.sensor_id = sensor_name_;
    anchor.data_ts_ns = lidar_timestamp_ns;
    anchor.sensor_time_sec = sensor_time;
    anchor.preproc_enter_ns = preproc_enter_ns;
    anchor.ingress_ms = ingress_ms;
    ::apollo::common::util::RecordTraceAnchor(anchor);
  }

  auto out_message = std::make_shared<onboard::LidarFrameMessage>();
  out_message->trace_id_ = trace_id;

  bool status = InternalProc(message, out_message, trace_id);
  if (status) {
    out_message->trace_id_ = trace_id;
    if (out_message->lidar_frame_) {
      out_message->lidar_frame_->trace_id = trace_id;
    }

    const uint64_t publish_enter_ns = ::apollo::common::util::MonoNowNs();
    writer_->Write(out_message);
    APOLLO_TRACE_OUTPUT_AT(
        publish_enter_ns, "perception.pointcloud_preprocess", "output_pub",
        trace_id, 0, trace_valid, output_channel_name_.c_str(), 0,
        out_message->lidar_timestamp_, 0);
    AINFO << "Send pointcloud preprocess output message.";
  }

  return status;
}

bool PointCloudPreprocessComponent::InitAlgorithmPlugin() {
  ACHECK(algorithm::SensorManager::Instance()->GetSensorInfo(sensor_name_,
                                                             &sensor_info_));
  // pointcloud preprocessor init
  PointCloudPreprocessorInitOptions preprocessor_init_options;
  preprocessor_init_options.sensor_name = sensor_name_;
  preprocessor_init_options.config_path = config_path_;
  preprocessor_init_options.config_file = config_file_;
  ACHECK(cloud_preprocessor_->Init(preprocessor_init_options));

  // static transform
  lidar2world_trans_.Init(lidar2novatel_tf2_child_frame_id_);
  return true;
}

bool PointCloudPreprocessComponent::InternalProc(
    const std::shared_ptr<const drivers::PointCloud>& in_message,
    const std::shared_ptr<onboard::LidarFrameMessage>& out_message,
    uint64_t /*trace_id*/) {
  uint32_t seq_num = seq_num_.fetch_add(1);
  const double timestamp = in_message->measurement_time();
  const double cur_time = Clock::NowInSeconds();
  const double start_latency = (cur_time - timestamp) * 1e3;
  AINFO << std::setprecision(16) << "FRAME:Preprocess:Start:msg_time["
        << timestamp << "]:sensor[" << sensor_name_ << "]:cur_time[" << cur_time
        << "]:cur_latency["         << start_latency << "]";

  out_message->timestamp_ = timestamp;
  out_message->lidar_timestamp_ = in_message->header().lidar_timestamp();
  out_message->seq_num_ = seq_num;
  out_message->process_stage_ = onboard::ProcessStage::LIDAR_DETECTION;
  out_message->error_code_ = apollo::common::ErrorCode::OK;

  auto& frame = out_message->lidar_frame_;
  frame = lidar::LidarFramePool::Instance().Get();
  frame->cloud = base::PointFCloudPool::Instance().Get();
  frame->timestamp = timestamp;
  frame->sensor_info = sensor_info_;

  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  Eigen::Affine3d pose_novatel = Eigen::Affine3d::Identity();
  const double lidar_query_tf_timestamp =
      timestamp - lidar_query_tf_offset_ * 0.001;
  if (!lidar2world_trans_.GetSensor2worldTrans(lidar_query_tf_timestamp, &pose,
                                               &pose_novatel)) {
    out_message->error_code_ = apollo::common::ErrorCode::PERCEPTION_ERROR_TF;
    AERROR << "Failed to get pose at time: " << lidar_query_tf_timestamp;
    return false;
  }

  frame->lidar2world_pose = pose;
  frame->novatel2world_pose = pose_novatel;
  // pointcloud preprocessor
  PointCloudPreprocessorOptions preprocessor_option;
  if (!lidar2world_trans_.GetExtrinsics(
      &preprocessor_option.sensor2novatel_extrinsics)) {
    AERROR << "Get sensor2novatel extrinsics error.";
    return false;
  }
  frame->lidar2novatel_extrinsics =
      preprocessor_option.sensor2novatel_extrinsics;

  PERF_BLOCK("cloud_preprocessor")
  if (!cloud_preprocessor_->Preprocess(
      preprocessor_option, in_message, frame.get())) {
    AERROR << "Pointcloud preprocess error.";
    return false;
  }
  PERF_BLOCK_END

  return true;
}

}  // namespace lidar
}  // namespace perception
}  // namespace apollo
