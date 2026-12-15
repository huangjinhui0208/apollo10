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

#include "modules/perception/lidar_detection_filter/lidar_detection_filter_component.h"
#include "modules/common/util/perf_trace_writer.h"

#include "cyber/common/log.h"
#include "cyber/profiler/profiler.h"
#include "cyber/time/clock.h"

namespace apollo {
namespace perception {
namespace lidar {

using apollo::cyber::Clock;

bool LidarDetectionFilterComponent::Init() {
  LidarDetectionFilterComponentConfig comp_config;
  if (!GetProtoConfig(&comp_config)) {
    AERROR << "Get LidarDetectionFilterComponentConfig file failed";
    return false;
  }
  AINFO << "Lidar Detection Filter Component Configs: "
        << comp_config.DebugString();

  output_channel_name_ = comp_config.output_channel_name();
  writer_ = node_->CreateWriter<LidarFrameMessage>(output_channel_name_);

  use_object_filter_bank_ = comp_config.use_object_filter_bank();
  if (use_object_filter_bank_) {
    auto plugin_param = comp_config.plugin_param();
    ObjectFilterInitOptions filter_bank_init_options;
    filter_bank_init_options.config_path = plugin_param.config_path();
    filter_bank_init_options.config_file = plugin_param.config_file();
    ACHECK(filter_bank_.Init(filter_bank_init_options));
  }

  return true;
}

bool LidarDetectionFilterComponent::Proc(
    const std::shared_ptr<LidarFrameMessage>& message) {
  PERF_FUNCTION()
  const uint64_t trace_id = (message ? message->trace_id_ : 0);
  const bool trace_valid = (trace_id != 0);
  const uint64_t data_ts_ns = message ? message->lidar_timestamp_ : 0ULL;

  APOLLO_TRACE_INPUT(
      "perception.lidar_detection_filter", "proc_enter", trace_id, 0,
      trace_valid, "/perception/lidar/detection", 0, data_ts_ns, 0);
  ::apollo::common::util::ScopedPerfTraceEvent proc_exit_trace(
      "perception.lidar_detection_filter", "proc_exit", trace_id, 0);
  // internal proc
  bool status = InternalProc(message);
  if (status) {
    const double cur_time = Clock::NowInSeconds();
    const double cur_latency = (cur_time - message->timestamp_) * 1e3;
    AINFO << std::setprecision(16) << "FRAME_STATISTICS:DetectionFilter:End:msg_time["
          << message->timestamp_ << "]:cur_time[" << cur_time
          << "]:cur_latency[" << cur_latency << "]";
    const uint64_t publish_enter_ns = ::apollo::common::util::MonoNowNs();
    writer_->Write(message);
    APOLLO_TRACE_OUTPUT_AT(
        publish_enter_ns, "perception.lidar_detection_filter", "output_pub",
        trace_id, 0, trace_valid, output_channel_name_.c_str(), 0, data_ts_ns,
        0);
    AINFO << "Send lidar detection filter message.";
  }
  return status;
}

bool LidarDetectionFilterComponent::InternalProc(
    const std::shared_ptr<onboard::LidarFrameMessage>& in_message) {
  const uint64_t trace_id = (in_message ? in_message->trace_id_ : 0);
  ObjectFilterOptions filter_options;

  PERF_BLOCK("filter_bank")
  if (use_object_filter_bank_) {
    if (!filter_bank_.Filter(filter_options, in_message->lidar_frame_.get())) {
      AINFO << "Lidar detection filter banck error.";
      return false;
    }
  }
  PERF_BLOCK_END

  return true;
}

}  // namespace lidar
}  // namespace perception
}  // namespace apollo
