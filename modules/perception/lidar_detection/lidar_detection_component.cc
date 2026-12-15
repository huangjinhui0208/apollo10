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

#include "modules/perception/lidar_detection/lidar_detection_component.h"

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <string>
#include <thread>

#include "cyber/common/log.h"
#include "cyber/profiler/profiler.h"
#include "cyber/time/clock.h"
#include "modules/common/util/perf_trace_writer.h"

namespace apollo {
namespace perception {
namespace lidar {

using apollo::cyber::Clock;

namespace {

constexpr double kSensorAgeWarnMs = 150.0;
constexpr int32_t kMaxInjectDelayMs = 1000;

// Shared with tools/debug_lidar_det_delay.sh (host + container via workspace mount).
constexpr const char* kLidarDetDelayCtlFiles[] = {
    "/apollo_workspace/data/debug/lidar_det_delay_ms",
    "/apollo/data/debug/lidar_det_delay_ms",
    "/tmp/lidar_det_delay_ms",
};

bool FindInjectCtlFile(std::string* ctl_path) {
  for (const char* path : kLidarDetDelayCtlFiles) {
    std::ifstream ifs(path);
    if (ifs.is_open()) {
      if (ctl_path != nullptr) {
        *ctl_path = path;
      }
      return true;
    }
  }
  return false;
}

bool InjectCtlFileExists() { return FindInjectCtlFile(nullptr); }

// Returns -1 if file exists but content is invalid, 0 if disabled, >0 delay_ms.
int32_t ReadInjectDelayMsFromFile() {
  std::string ctl_path;
  if (!FindInjectCtlFile(&ctl_path)) {
    return 0;
  }
  std::ifstream ifs(ctl_path);
  if (!ifs.is_open()) {
    return 0;
  }
  std::string content;
  if (!std::getline(ifs, content)) {
    return -1;
  }
  const auto start = content.find_first_not_of(" \t\r\n");
  if (start == std::string::npos) {
    return -1;
  }
  const auto end = content.find_last_not_of(" \t\r\n");
  content = content.substr(start, end - start + 1);
  char* parse_end = nullptr;
  const long value = std::strtol(content.c_str(), &parse_end, 10);
  if (parse_end == content.c_str() || *parse_end != '\0') {
    return -1;
  }
  if (value <= 0 || value > kMaxInjectDelayMs) {
    return -1;
  }
  return static_cast<int32_t>(value);
}

}  // namespace

bool LidarDetectionComponent::Init() {
  LidarDetectionComponentConfig comp_config;
  if (!GetProtoConfig(&comp_config)) {
    AERROR << "Get LidarDetectionComponentConfig file failed";
    return false;
  }
  AINFO << "Lidar Detection Component Configs: " << comp_config.DebugString();

  sensor_name_ = comp_config.sensor_name();
  // writer
  output_channel_name_ = comp_config.output_channel_name();
  writer_ =
      node_->CreateWriter<onboard::LidarFrameMessage>(output_channel_name_);

  use_object_builder_ = comp_config.use_object_builder();

  // detector init
  auto plugin_param = comp_config.plugin_param();
  std::string detector_name = plugin_param.name();
  BaseLidarDetector* detector =
      BaseLidarDetectorRegisterer::GetInstanceByName(detector_name);
  CHECK_NOTNULL(detector);
  detector_.reset(detector);

  LidarDetectorInitOptions detection_init_options;
  detection_init_options.sensor_name = sensor_name_;
  detection_init_options.config_path = plugin_param.config_path();
  detection_init_options.config_file = plugin_param.config_file();
  ACHECK(detector_->Init(detection_init_options))
      << "lidar detector init error";

  // TODO(zero): Fix paddle doesn't output log to file
  FLAGS_logtostderr = 0;

  // object builder init
  if (use_object_builder_) {
    ObjectBuilderInitOptions builder_init_options;
    ACHECK(builder_.Init(builder_init_options));
  }

  AINFO << "Successfully init lidar detection component.";
  return true;
}

bool LidarDetectionComponent::Proc(
    const std::shared_ptr<LidarFrameMessage>& message) {
  PERF_FUNCTION()
  const uint64_t trace_id = (message ? message->trace_id_ : 0);
  const bool trace_valid = (trace_id != 0);
  const uint64_t data_ts_ns = message ? message->lidar_timestamp_ : 0ULL;

  // Sensor age at Proc entry = measurement_time → det enter (NOT Cyber queue
  // wait alone). Capture before TRACE_INPUT so sync CSV I/O is not counted in.
  const uint64_t det_enter_mono_ns = ::apollo::common::util::MonoNowNs();
  const double det_enter_time = Clock::NowInSeconds();
  const double sensor_age_at_det_enter_ms =
      message ? (det_enter_time - message->timestamp_) * 1e3 : -1.0;

  APOLLO_TRACE_INPUT(
      "perception.lidar_detection", "proc_enter", trace_id, 0, trace_valid,
      "/perception/lidar/pointcloud_ground_detection", 0, data_ts_ns, 0);
  ::apollo::common::util::ScopedPerfTraceEvent proc_exit_trace(
      "perception.lidar_detection", "proc_exit", trace_id, 0);
  const int32_t inject_sleep_ms =
      message ? ApplyDelayInjection(message->timestamp_) : 0;
  bool status = InternalProc(message);
  if (status) {
    const double cur_time = Clock::NowInSeconds();
    const uint64_t det_exit_mono_ns = ::apollo::common::util::MonoNowNs();
    // Includes TRACE_INPUT I/O + inject sleep + InternalProc.
    const double proc_ms =
        static_cast<double>(det_exit_mono_ns - det_enter_mono_ns) / 1e6;
    const double sensor_age_at_det_exit_ms =
        (cur_time - message->timestamp_) * 1e3;
    // Thresholded alert only — full-sample age/RT stats must come from
    // FRAME_STATISTICS + perf_trace (proc_enter/output_pub), not this WARN.
    if (inject_sleep_ms > 0 ||
        sensor_age_at_det_enter_ms >= kSensorAgeWarnMs) {
      AWARN << std::setprecision(16) << "[LIDAR_DET_AGE] msg_time="
            << message->timestamp_ << std::fixed << std::setprecision(1)
            << " sensor_age_at_det_enter_ms=" << sensor_age_at_det_enter_ms
            << " inject_sleep_ms=" << inject_sleep_ms
            << " proc_ms=" << proc_ms
            << " sensor_age_at_det_exit_ms=" << sensor_age_at_det_exit_ms;
    }
    AINFO << std::setprecision(16)
          << "FRAME_STATISTICS:LidarDetection:End:msg_time["
          << message->timestamp_ << "]:cur_time[" << cur_time
          << "]:cur_latency[" << sensor_age_at_det_exit_ms
          << "]:sensor_age_at_det_enter_ms[" << sensor_age_at_det_enter_ms
          << "]";
    const uint64_t publish_enter_ns = ::apollo::common::util::MonoNowNs();
    writer_->Write(message);
    APOLLO_TRACE_OUTPUT_AT(
        publish_enter_ns, "perception.lidar_detection", "output_pub", trace_id,
        0, trace_valid, output_channel_name_.c_str(), 0, data_ts_ns, 0);
    AINFO << "Send Lidar detection output message.";
  } else {
    // Compact fail marker for offline pairing with proc_enter; no object dump.
    APOLLO_TRACE_EVENT("perception.lidar_detection", "proc_fail", trace_id, 0);
  }
  return status;
}

int32_t LidarDetectionComponent::ApplyDelayInjection(double msg_time) {
  const int32_t delay_ms = ReadInjectDelayMsFromFile();
  if (delay_ms <= 0) {
    if (delay_ms < 0 && InjectCtlFileExists()) {
      if (!inject_invalid_content_) {
        std::string ctl_path;
        FindInjectCtlFile(&ctl_path);
        AWARN << "[LIDAR_DET_INJECT_CTRL] invalid ctl file content, skip inject"
              << " ctl_file=" << ctl_path;
        inject_invalid_content_ = true;
      }
    } else {
      inject_invalid_content_ = false;
    }
    if (inject_enabled_) {
      AINFO << "[LIDAR_DET_INJECT_CTRL] enabled=0";
      inject_enabled_ = false;
      inject_delay_ms_ = 0;
    }
    return 0;
  }

  inject_invalid_content_ = false;
  if (!inject_enabled_) {
    std::string ctl_path;
    FindInjectCtlFile(&ctl_path);
    AINFO << "[LIDAR_DET_INJECT_CTRL] enabled=1 delay_ms=" << delay_ms
          << " ctl_file=" << ctl_path;
    inject_enabled_ = true;
    inject_delay_ms_ = delay_ms;
  } else if (delay_ms != inject_delay_ms_) {
    AINFO << "[LIDAR_DET_INJECT_CTRL] enabled=1 delay_ms_changed old="
          << inject_delay_ms_ << " new=" << delay_ms;
    inject_delay_ms_ = delay_ms;
  }

  const double before_sleep_time = Clock::NowInSeconds();
  std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
  const double after_sleep_time = Clock::NowInSeconds();
  AINFO << std::setprecision(16) << "[LIDAR_DET_INJECT] msg_time=" << msg_time
        << " delay_ms=" << delay_ms
        << " before_sleep_time=" << before_sleep_time
        << " after_sleep_time=" << after_sleep_time;
  return delay_ms;
}

bool LidarDetectionComponent::InternalProc(
    const std::shared_ptr<onboard::LidarFrameMessage>& in_message) {
  // detector
  PERF_BLOCK("lidar_detector")
  LidarDetectorOptions detection_options;
  if (!detector_->Detect(detection_options, in_message->lidar_frame_.get())) {
    AERROR << "Lidar detector detect error!";
    return false;
  }
  PERF_BLOCK_END

  // object builder
  PERF_BLOCK("object_builder")
  if (use_object_builder_) {
    ObjectBuilderOptions builder_options;
    if (!builder_.Build(builder_options, in_message->lidar_frame_.get())) {
      AERROR << "Lidar detector, object builder error.";
      return false;
    }
  }
  PERF_BLOCK_END

  return true;
}

}  // namespace lidar
}  // namespace perception
}  // namespace apollo
