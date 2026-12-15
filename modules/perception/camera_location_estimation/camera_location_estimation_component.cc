/******************************************************************************
 * Copyright 2023 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the License);
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/
#include "modules/perception/camera_location_estimation/camera_location_estimation_component.h"

#include <string>

#include "cyber/profiler/profiler.h"
#include "modules/common/util/perf_trace_writer.h"

namespace apollo {
namespace perception {
namespace camera {

void CameraLocationEstimationComponent::InitTransformer(
    const CameraLocationEstimation& location_estimation_param) {
  TransformerInitOptions transformer_init_options;
  auto plugin_param = location_estimation_param.plugin_param();
  transformer_init_options.config_path = plugin_param.config_path();
  transformer_init_options.config_file = plugin_param.config_file();
  transformer_.reset(
      BaseTransformerRegisterer::GetInstanceByName(plugin_param.name()));
  ACHECK(transformer_ != nullptr);
  ACHECK(transformer_->Init(transformer_init_options))
      << "Failed to init: " << plugin_param.name();
}

bool CameraLocationEstimationComponent::Init() {
  CameraLocationEstimation location_estimation_param;
  if (!GetProtoConfig(&location_estimation_param)) {
    AERROR << "Load camera location estimation component config failed!";
    return false;
  }

  InitTransformer(location_estimation_param);

  output_obstacles_channel_name_ =
      location_estimation_param.channel().output_obstacles_channel_name();
  writer_ =
      node_->CreateWriter<onboard::CameraFrame>(output_obstacles_channel_name_);
  return true;
}

bool CameraLocationEstimationComponent::Proc(
    const std::shared_ptr<onboard::CameraFrame>& msg) {
  PERF_FUNCTION()
  const uint64_t trace_id = (msg ? msg->trace_id : 0);
  // CameraFrame 仅有几何帧时间 timestamp；measurement_time_ns 用其纳秒值，硬件
  // camera_timestamp 不可用故 lidar/camera/radar 传感器列为 0。
  uint64_t measurement_time_ns = 0;
  if (msg != nullptr) {
    measurement_time_ns = static_cast<uint64_t>(msg->timestamp * 1e9);
  }
  const bool trace_valid = (trace_id != 0);
  APOLLO_TRACE_INPUT(
      "perception.camera_location_estimation", "proc_enter", trace_id, 0,
      trace_valid, "/perception/camera/objects",
      static_cast<uint32_t>(msg->frame_id), measurement_time_ns,
      static_cast<uint32_t>(msg->detected_objects.size()));
  std::shared_ptr<onboard::CameraFrame> out_message(new (std::nothrow)
                                                        onboard::CameraFrame);
  out_message->frame_id = msg->frame_id;
  out_message->timestamp = msg->timestamp;
  out_message->data_provider = msg->data_provider;
  out_message->detected_objects = msg->detected_objects;
  out_message->feature_blob = msg->feature_blob;
  out_message->camera_k_matrix = msg->camera_k_matrix;
  out_message->camera2world_pose = msg->camera2world_pose;
  out_message->trace_id = trace_id;

  PERF_BLOCK("location_estimation_transform")
  if (!transformer_->Transform(out_message.get())) {
    AERROR << "Failed to transform.";
    return false;
  }
  PERF_BLOCK_END

  const uint64_t publish_enter_ns = ::apollo::common::util::MonoNowNs();
  writer_->Write(out_message);
  APOLLO_TRACE_OUTPUT_AT(
      publish_enter_ns, "perception.camera_location_estimation", "output_pub",
      trace_id, 0, trace_valid, output_obstacles_channel_name_.c_str(),
      static_cast<uint32_t>(out_message->frame_id), measurement_time_ns,
      static_cast<uint32_t>(out_message->detected_objects.size()));
  return true;
}

}  // namespace camera
}  // namespace perception
}  // namespace apollo
