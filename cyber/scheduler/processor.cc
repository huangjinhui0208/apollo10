/******************************************************************************
 * Copyright 2018 The Apollo Authors. All Rights Reserved.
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

#include "cyber/scheduler/processor.h"

#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>

#include <cerrno>
#include <chrono>

#include "cyber/common/global_data.h"
#include "cyber/common/log.h"
#include "cyber/croutine/croutine.h"
#include "cyber/scheduler/notify_trace.h"
#include "cyber/time/time.h"

namespace apollo {
namespace cyber {
namespace scheduler {

using apollo::cyber::common::GlobalData;

Processor::Processor() { running_.store(true); }

Processor::~Processor() { Stop(); }

void Processor::Run() {
  tid_.store(static_cast<int>(syscall(SYS_gettid)));
  AINFO << "processor_tid: " << tid_;
  snap_shot_->processor_id.store(tid_);
  bool ftrace_registration_attempted = false;
  bool ftrace_registered = false;
  bool prediction_ftrace_registration_stopped = false;
  auto prediction_ftrace_retry_at = std::chrono::steady_clock::time_point::min();

  while (cyber_likely(running_.load())) {
    if (cyber_likely(context_ != nullptr)) {
      // Register on the OS thread before it resumes any Prediction callback.
      if (!ftrace_registered && !prediction_ftrace_registration_stopped &&
          IsPredictionNotifyFtraceEnabled()) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= prediction_ftrace_retry_at) {
          const std::string name =
              "prediction_processor_" + std::to_string(tid_.load());
          const int result = InitializeThreadFtraceCurrentThread(name.c_str());
          ftrace_registered = result == 0;
          if (result < 0) {
            prediction_ftrace_registration_stopped = result == -ESHUTDOWN;
            prediction_ftrace_retry_at = now + std::chrono::seconds(1);
            AERROR << "Prediction Processor thread_ftrace registration failed: "
                   << result;
          }
        }
      }
      auto croutine = context_->NextRoutine();
      if (croutine) {
        snap_shot_->execute_start_time.store(cyber::Time::Now().ToNanosecond());
        snap_shot_->routine_name = croutine->name();
        croutine->Resume();
        croutine->Release();
      } else {
        snap_shot_->execute_start_time.store(0);
        if (!ftrace_registered && !ftrace_registration_attempted &&
            IsControlProcessFtraceEnabled()) {
          ftrace_registration_attempted = true;
          const std::string name =
              "control_processor_wait_" + std::to_string(tid_.load());
          const int result = InitializeThreadFtraceCurrentThread(name.c_str());
          ftrace_registered = result == 0;
          if (result < 0) {
            AERROR << "Control Processor thread_ftrace registration failed: "
                   << result;
          }
        }
        const bool prediction_wait = IsPredictionNotifyFtraceEnabled() &&
                                     !IsControlProcessFtraceEnabled();
        const bool ftrace_started = ftrace_registered &&
            (prediction_wait ? StartPredictionProcessorWaitFtrace()
                             : StartControlProcessorWaitFtrace());
        context_->Wait();
        if (ftrace_started) {
          if (prediction_wait) {
            StopPredictionProcessorWaitFtrace();
          } else {
            StopControlProcessorWaitFtrace();
          }
        }
      }
    } else {
      std::unique_lock<std::mutex> lk(mtx_ctx_);
      cv_ctx_.wait_for(lk, std::chrono::milliseconds(10));
    }
  }
  if (ftrace_registered) {
    const int result = ShutdownThreadFtraceCurrentThread();
    if (result < 0 && result != -ENOENT) {
      AERROR << "Processor thread_ftrace unregister failed: "
             << result;
    }
  }
}

void Processor::Stop() {
  if (!running_.exchange(false)) {
    return;
  }

  if (context_) {
    context_->Shutdown();
  }

  cv_ctx_.notify_one();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void Processor::BindContext(const std::shared_ptr<ProcessorContext>& context) {
  context_ = context;
  std::call_once(thread_flag_,
                 [this]() { thread_ = std::thread(&Processor::Run, this); });
}

std::atomic<pid_t>& Processor::Tid() {
  while (tid_.load() == -1) {
    cpu_relax();
  }
  return tid_;
}

}  // namespace scheduler
}  // namespace cyber
}  // namespace apollo
