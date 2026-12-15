/******************************************************************************
 * Copyright 2019 The Apollo Authors. All Rights Reserved.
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

#include "cyber/timer/timing_wheel.h"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <limits>

#include "cyber/scheduler/notify_trace.h"
#include "cyber/task/task.h"
#include "modules/common/util/perf_trace_writer.h"

namespace apollo {
namespace cyber {

namespace {

// The TimingWheel ticks every 2 ms. Only persist overruns that consume at
// least half a tick; smaller timing noise is not useful for the Control
// >14 ms period-tail evidence chain.
constexpr uint64_t kDefaultRateOverrunThresholdUs = 1000;

uint64_t RateOverrunThresholdNs() {
  static const uint64_t threshold_ns = []() {
    const char* raw =
        std::getenv("APOLLO_TIMINGWHEEL_RATE_OVERRUN_THRESHOLD_US");
    if (raw == nullptr || *raw == '\0') {
      return kDefaultRateOverrunThresholdUs * 1000ULL;
    }

    errno = 0;
    char* end = nullptr;
    const unsigned long long threshold_us = std::strtoull(raw, &end, 10);
    if (errno == ERANGE || end == raw || *end != '\0' ||
        threshold_us > std::numeric_limits<uint64_t>::max() / 1000ULL) {
      return kDefaultRateOverrunThresholdUs * 1000ULL;
    }
    return static_cast<uint64_t>(threshold_us) * 1000ULL;
  }();
  return threshold_ns;
}

}  // namespace

void TimingWheel::Start() {
  std::lock_guard<std::mutex> lock(running_mutex_);
  if (!running_) {
    ADEBUG << "TimeWheel start ok";
    running_ = true;
    tick_thread_ = std::thread([this]() { this->TickFunc(); });
    scheduler::Instance()->SetInnerThreadAttr("timer", &tick_thread_);
  }
}

void TimingWheel::Shutdown() {
  std::lock_guard<std::mutex> lock(running_mutex_);
  if (running_) {
    running_ = false;
    if (tick_thread_.joinable()) {
      tick_thread_.join();
    }
  }
}

void TimingWheel::Tick() {
  auto& bucket = work_wheel_[current_work_wheel_index_];
  {
    std::lock_guard<std::mutex> lock(bucket.mutex());
    auto ite = bucket.task_list().begin();
    while (ite != bucket.task_list().end()) {
      auto task = ite->lock();
      if (task) {
        ADEBUG << "index: " << current_work_wheel_index_
               << " timer id: " << task->timer_id_;
        auto* callback =
            reinterpret_cast<std::function<void()>*>(&(task->callback));
        const bool trace_control_timer = task->enable_control_timer_trace;
        const uint64_t fire_id = trace_control_timer
                                     ? ++task->control_timer_fire_id
                                     : 0ULL;
        const uint32_t timer_id = static_cast<uint32_t>(task->timer_id_);
        if (trace_control_timer) {
          last_tick_control_fire_id_ = fire_id;
          last_tick_control_timer_id_ = timer_id;
          APOLLO_TRACE_EVENT("control", "cyber_timer_due", fire_id,
                             timer_id);
          APOLLO_TRACE_EVENT("control", "cyber_timer_async_enqueue_enter",
                             fire_id, timer_id);
        }
        auto async_task = [this, callback, trace_control_timer, fire_id,
                           timer_id] {
          if (this->running_) {
            if (trace_control_timer) {
              APOLLO_TRACE_EVENT("control", "cyber_timer_callback_enter",
                                 fire_id, timer_id);
            }
            (*callback)();
            if (trace_control_timer) {
              APOLLO_TRACE_EVENT("control", "cyber_timer_callback_exit",
                                 fire_id, timer_id);
            }
          }
        };
        if (trace_control_timer) {
          ScopedTaskManagerTrace task_manager_trace("control", fire_id,
                                                    timer_id);
          cyber::Async(std::move(async_task));
        } else {
          cyber::Async(std::move(async_task));
        }
        if (trace_control_timer) {
          APOLLO_TRACE_EVENT("control", "cyber_timer_async_enqueue_exit",
                             fire_id, timer_id);
        }
      }
      ite = bucket.task_list().erase(ite);
    }
  }
}

void TimingWheel::AddTask(const std::shared_ptr<TimerTask>& task) {
  AddTask(task, current_work_wheel_index_);
}

void TimingWheel::AddTask(const std::shared_ptr<TimerTask>& task,
                          const uint64_t current_work_wheel_index) {
  if (task->enable_control_timer_trace) {
    // TimerComponent sets this flag only when config.name() is exactly
    // "control".  Opening the process gate here prevents every other
    // mainboard TimingWheel from registering with the shared collector.
    scheduler::EnableControlProcessFtrace();
  }
  if (!running_) {
    Start();
  }
  auto work_wheel_index = current_work_wheel_index +
                          static_cast<uint64_t>(std::ceil(
                              static_cast<double>(task->next_fire_duration_ms) /
                              TIMER_RESOLUTION_MS));
  if (work_wheel_index >= WORK_WHEEL_SIZE) {
    auto real_work_wheel_index = GetWorkWheelIndex(work_wheel_index);
    task->remainder_interval_ms = real_work_wheel_index;
    auto assistant_ticks = work_wheel_index / WORK_WHEEL_SIZE;
    if (assistant_ticks == 1 &&
        real_work_wheel_index < current_work_wheel_index_) {
      work_wheel_[real_work_wheel_index].AddTask(task);
      ADEBUG << "add task to work wheel. index :" << real_work_wheel_index;
    } else {
      auto assistant_wheel_index = 0;
      {
        std::lock_guard<std::mutex> lock(current_assistant_wheel_index_mutex_);
        assistant_wheel_index = GetAssistantWheelIndex(
            current_assistant_wheel_index_ + assistant_ticks);
        assistant_wheel_[assistant_wheel_index].AddTask(task);
      }
      ADEBUG << "add task to assistant wheel. index : "
             << assistant_wheel_index;
    }
  } else {
    work_wheel_[work_wheel_index].AddTask(task);
    ADEBUG << "add task [" << task->timer_id_
           << "] to work wheel. index :" << work_wheel_index;
  }
}

void TimingWheel::Cascade(const uint64_t assistant_wheel_index) {
  auto& bucket = assistant_wheel_[assistant_wheel_index];
  std::lock_guard<std::mutex> lock(bucket.mutex());
  auto ite = bucket.task_list().begin();
  while (ite != bucket.task_list().end()) {
    auto task = ite->lock();
    if (task) {
      work_wheel_[task->remainder_interval_ms].AddTask(task);
    }
    ite = bucket.task_list().erase(ite);
  }
}

void TimingWheel::TickFunc() {
  int ftrace_register_ret = -EAGAIN;
  bool ftrace_registration_attempted = false;
  Rate rate(TIMER_RESOLUTION_MS * 1000000);  // ms to ns
  while (running_) {
    if (!ftrace_registration_attempted &&
        scheduler::IsControlProcessFtraceEnabled()) {
      // This one-time setup can allocate or connect to the collector.  The
      // Control-task gate prevents non-Control processes from reaching it.
      ftrace_registration_attempted = true;
      ftrace_register_ret = scheduler::InitializeThreadFtraceCurrentThread(
          "control_timingwheel_notify_processor");
      if (ftrace_register_ret < 0) {
        AERROR << "Control Notify thread_ftrace registration failed: "
               << ftrace_register_ret;
      }
    }
    last_tick_control_fire_id_ = 0;
    last_tick_control_timer_id_ = 0;
    const bool trace_rate =
        apollo::common::util::PerfTraceWriter::Instance().IsActive();
    const uint64_t tick_start_ns =
        trace_rate ? apollo::common::util::MonoNowNs() : 0;
    Tick();
    // AINFO_EVERY(1000) << "Tick " << TickCount();
    tick_count_++;
    const uint64_t sleep_start_ns =
        trace_rate ? apollo::common::util::MonoNowNs() : 0;
    const uint64_t tick_wall_ns =
        trace_rate && sleep_start_ns >= tick_start_ns
            ? sleep_start_ns - tick_start_ns
            : 0ULL;
    rate.Sleep();
    const uint64_t sleep_end_ns =
        trace_rate ? apollo::common::util::MonoNowNs() : 0;
    // Tick() owns the current bucket lock, submits every due callback, and
    // waits for each synchronous TaskManager::Enqueue() call to return.  A
    // slow row therefore closes the gap between a slow inner NotifyTask row
    // and the whole timer-slot processing interval.  Queue this diagnostic
    // only after Rate::Sleep() returns so tracing does not contaminate the
    // measured sleep interval.
    if (trace_rate && tick_wall_ns >= RateOverrunThresholdNs()) {
      apollo::common::util::ControlTimerDiagnosticRow row;
      row.phase = "cyber_timingwheel_tick_slow";
      row.trace_id = last_tick_control_fire_id_;
      row.proc_id = last_tick_control_fire_id_ != 0
                        ? last_tick_control_timer_id_
                        : static_cast<uint32_t>(current_work_wheel_index_);
      row.start_mono_ns = tick_start_ns;
      row.end_mono_ns = sleep_start_ns;
      apollo::common::util::PerfTraceWriter::Instance()
          .WriteControlTimerDiagnostic(row);
    }
    const int64_t requested_sleep_ns = rate.LastRequestedSleepNs();
    const uint64_t sleep_wall_ns =
        trace_rate && sleep_end_ns >= sleep_start_ns
            ? sleep_end_ns - sleep_start_ns
            : 0ULL;
    const uint64_t sleep_overshoot_ns =
        requested_sleep_ns > 0 &&
                sleep_wall_ns > static_cast<uint64_t>(requested_sleep_ns)
            ? sleep_wall_ns - static_cast<uint64_t>(requested_sleep_ns)
            : 0ULL;
    // Rate::Sleep() checks whether the loop is already late before calling
    // SleepUntil(), but it cannot report a late return from SleepUntil().
    // Persist only material late-wakeup intervals so the normal 500 Hz timer
    // path remains free of trace records.
    if (trace_rate && sleep_overshoot_ns >= RateOverrunThresholdNs()) {
      apollo::common::util::ControlTimerDiagnosticRow row;
      row.phase = "cyber_timingwheel_rate_sleep_overshoot";
      row.trace_id = last_tick_control_fire_id_;
      row.proc_id = last_tick_control_fire_id_ != 0
                        ? last_tick_control_timer_id_
                        : static_cast<uint32_t>(current_work_wheel_index_);
      row.start_mono_ns = sleep_start_ns;
      row.end_mono_ns = sleep_end_ns;
      row.overrun_ns = sleep_overshoot_ns;
      apollo::common::util::PerfTraceWriter::Instance()
          .WriteControlTimerDiagnostic(row);
    }
    const uint64_t overrun_ns =
        rate.LastSleepOverrun()
            ? static_cast<uint64_t>(-rate.LastRequestedSleepNs())
            : 0ULL;
    if (trace_rate && rate.LastSleepOverrun() &&
        overrun_ns >= RateOverrunThresholdNs()) {
      apollo::common::util::ControlTimerDiagnosticRow row;
      row.phase = "cyber_timingwheel_rate_overrun";
      row.trace_id = last_tick_control_fire_id_;
      row.proc_id = last_tick_control_fire_id_ != 0
                        ? last_tick_control_timer_id_
                        : static_cast<uint32_t>(current_work_wheel_index_);
      row.start_mono_ns = tick_start_ns;
      row.end_mono_ns = sleep_end_ns;
      row.overrun_ns = overrun_ns;
      row.rate_rebased = rate.LastSleepRebased();
      apollo::common::util::PerfTraceWriter::Instance()
          .WriteControlTimerDiagnostic(row);
    }
    // Keep index maintenance out of both Tick() and Rate::Sleep() evidence.
    // This interval includes the work-wheel index mutex and, once per work
    // wheel revolution, assistant-wheel advancement plus Cascade().
    const uint32_t completed_work_wheel_index =
        static_cast<uint32_t>(current_work_wheel_index_);
    const uint64_t advance_start_ns =
        trace_rate ? apollo::common::util::MonoNowNs() : 0;
    {
      std::lock_guard<std::mutex> lock(current_work_wheel_index_mutex_);
      current_work_wheel_index_ =
          GetWorkWheelIndex(current_work_wheel_index_ + 1);
    }
    if (current_work_wheel_index_ == 0) {
      {
        std::lock_guard<std::mutex> lock(current_assistant_wheel_index_mutex_);
        current_assistant_wheel_index_ =
            GetAssistantWheelIndex(current_assistant_wheel_index_ + 1);
      }
      Cascade(current_assistant_wheel_index_);
    }
    const uint64_t advance_end_ns =
        trace_rate ? apollo::common::util::MonoNowNs() : 0;
    const uint64_t advance_wall_ns =
        trace_rate && advance_end_ns >= advance_start_ns
            ? advance_end_ns - advance_start_ns
            : 0ULL;
    if (trace_rate && advance_wall_ns >= RateOverrunThresholdNs()) {
      apollo::common::util::ControlTimerDiagnosticRow row;
      row.phase = "cyber_timingwheel_advance_slow";
      row.trace_id = last_tick_control_fire_id_;
      row.proc_id = last_tick_control_fire_id_ != 0
                        ? last_tick_control_timer_id_
                        : completed_work_wheel_index;
      row.start_mono_ns = advance_start_ns;
      row.end_mono_ns = advance_end_ns;
      apollo::common::util::PerfTraceWriter::Instance()
          .WriteControlTimerDiagnostic(row);
    }
  }
  if (ftrace_register_ret == 0) {
    const int ftrace_unregister_ret =
        scheduler::ShutdownThreadFtraceCurrentThread();
    if (ftrace_unregister_ret < 0) {
      AERROR << "Control Notify thread_ftrace unregister failed: "
             << ftrace_unregister_ret;
    }
  }
}

TimingWheel::TimingWheel() {}

}  // namespace cyber
}  // namespace apollo
