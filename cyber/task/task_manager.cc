/**************Scheduler::****************************************************************
 * Copyright 2018 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Vesched_infoon 2.0 (the "License");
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

#include "cyber/task/task_manager.h"

#include <sched.h>
#include <sys/resource.h>
#include <time.h>

#include <cstdlib>
#include <cstring>
#include <limits>

#include "cyber/common/global_data.h"
#include "cyber/croutine/croutine.h"
#include "cyber/croutine/routine_factory.h"
#include "cyber/scheduler/scheduler_factory.h"
#include "cyber/scheduler/notify_trace.h"
#include "modules/common/util/perf_trace_writer.h"

namespace apollo {
namespace cyber {

using apollo::cyber::common::GlobalData;
static const char* const task_prefix = "/internal/task";

namespace {
thread_local TaskManagerTraceContext task_manager_trace_context;

constexpr uint64_t kDefaultSlowNotifyThresholdUs = 500;
uint64_t ThreadCpuNowNs() {
  struct timespec ts;
  if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) != 0) {
    return 0;
  }
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + ts.tv_nsec;
}

void ReadThreadContextSwitches(uint64_t* voluntary, uint64_t* involuntary) {
  struct rusage usage = {};
  if (getrusage(RUSAGE_THREAD, &usage) != 0) {
    *voluntary = 0;
    *involuntary = 0;
    return;
  }
  *voluntary = static_cast<uint64_t>(usage.ru_nvcsw);
  *involuntary = static_cast<uint64_t>(usage.ru_nivcsw);
}

uint64_t SlowNotifyThresholdNs() {
  static const uint64_t threshold_ns = []() {
    const char* value =
        std::getenv("APOLLO_TASKMANAGER_NOTIFY_SLOW_THRESHOLD_US");
    if (value == nullptr || *value == '\0') {
      return kDefaultSlowNotifyThresholdUs * 1000ULL;
    }
    char* end = nullptr;
    const unsigned long long threshold_us = std::strtoull(value, &end, 10);
    if (end == value || *end != '\0' ||
        threshold_us > std::numeric_limits<uint64_t>::max() / 1000ULL) {
      return kDefaultSlowNotifyThresholdUs * 1000ULL;
    }
    return static_cast<uint64_t>(threshold_us) * 1000ULL;
  }();
  return threshold_ns;
}
}  // namespace

ScopedTaskManagerTrace::ScopedTaskManagerTrace(const char* module,
                                               uint64_t trace_id,
                                               uint32_t proc_id)
    : previous_(task_manager_trace_context) {
  task_manager_trace_context = {module, trace_id, proc_id};
}

ScopedTaskManagerTrace::~ScopedTaskManagerTrace() {
  task_manager_trace_context = previous_;
}

ScopedTaskManagerNotifyTrace::ScopedTaskManagerNotifyTrace(
    uint32_t worker_index, bool enabled)
    : enabled_(enabled && task_manager_trace_context.module != nullptr &&
               apollo::common::util::PerfTraceWriter::Instance().IsActive()),
      worker_index_(worker_index),
      trace_id_(task_manager_trace_context.trace_id) {
  if (!enabled_) {
    return;
  }
  wall_start_ns_ = apollo::common::util::MonoNowNs();
  thread_cpu_start_ns_ = ThreadCpuNowNs();
  ReadThreadContextSwitches(&voluntary_context_switches_start_,
                            &involuntary_context_switches_start_);
  cpu_start_ = sched_getcpu();
  scheduler::BeginNotifyRuntimeTrace();
}

ScopedTaskManagerNotifyTrace::~ScopedTaskManagerNotifyTrace() {
  if (!enabled_) {
    return;
  }
  const uint64_t wall_end_ns = apollo::common::util::MonoNowNs();
  const uint64_t thread_cpu_end_ns = ThreadCpuNowNs();
  const int32_t cpu_end = sched_getcpu();
  uint64_t voluntary_end = 0;
  uint64_t involuntary_end = 0;
  ReadThreadContextSwitches(&voluntary_end, &involuntary_end);
  const auto runtime_metrics = scheduler::EndNotifyRuntimeTrace();

  const uint64_t wall_ns =
      wall_end_ns >= wall_start_ns_ ? wall_end_ns - wall_start_ns_ : 0;
  if (wall_ns < SlowNotifyThresholdNs()) {
    return;
  }

  apollo::common::util::ControlTimerDiagnosticRow row;
  row.phase = "cyber_taskmanager_notify_task_slow";
  row.trace_id = trace_id_;
  row.proc_id = worker_index_;
  row.start_mono_ns = wall_start_ns_;
  row.end_mono_ns = wall_end_ns;
  row.thread_cpu_ns = thread_cpu_end_ns >= thread_cpu_start_ns_
                          ? thread_cpu_end_ns - thread_cpu_start_ns_
                          : 0;
  row.mutex_lock_wall_ns = runtime_metrics.mutex_lock_wall_ns;
  row.cv_notify_ns = runtime_metrics.cv_notify_ns;
  row.voluntary_context_switches =
      voluntary_end >= voluntary_context_switches_start_
          ? voluntary_end - voluntary_context_switches_start_
          : 0;
  row.involuntary_context_switches =
      involuntary_end >= involuntary_context_switches_start_
          ? involuntary_end - involuntary_context_switches_start_
          : 0;
  row.cpu_start = cpu_start_;
  row.cpu_end = cpu_end;
  apollo::common::util::PerfTraceWriter::Instance()
      .WriteControlTimerDiagnostic(row);
}

void TraceTaskManagerEvent(const char* phase) {
  TraceTaskManagerEvent(phase, task_manager_trace_context.proc_id);
}

void TraceTaskManagerEvent(const char* phase, uint32_t proc_id) {
  const auto& context = task_manager_trace_context;
  if (context.module == nullptr) {
    return;
  }
  APOLLO_TRACE_EVENT(context.module, phase, context.trace_id, proc_id);
}

bool IsTaskManagerTraceEnabled() {
  return task_manager_trace_context.module != nullptr;
}

bool IsTaskManagerNotifyDetailTraceEnabled() {
  static const bool enabled = []() {
    const char* value = std::getenv("APOLLO_TASKMANAGER_NOTIFY_DETAIL_TRACE");
    return value != nullptr && std::string(value) == "1";
  }();
  return enabled;
}

void TaskManager::NotifyWorkers(bool trace_task_manager,
                                bool trace_notify_detail) {
  const bool trace_control_notify =
      trace_task_manager && task_manager_trace_context.module != nullptr &&
      std::strcmp(task_manager_trace_context.module, "control") == 0;
  const bool trace_prediction_notify =
      trace_task_manager && task_manager_trace_context.module != nullptr &&
      std::strcmp(task_manager_trace_context.module, "prediction") == 0 &&
      scheduler::IsPredictionNotifyFtraceEnabled();
  scheduler::SetNotifyProcessorFtraceEnabled(
      trace_control_notify || trace_prediction_notify);

  for (uint32_t task_index = 0; task_index < tasks_.size(); ++task_index) {
    if (trace_notify_detail) {
      TraceTaskManagerEvent("cyber_taskmanager_notify_task_enter", task_index);
    }
    {
      ScopedTaskManagerNotifyTrace notify_runtime_trace(task_index,
                                                        trace_task_manager);
      scheduler::Instance()->NotifyTask(tasks_[task_index]);
    }
    if (trace_notify_detail) {
      TraceTaskManagerEvent("cyber_taskmanager_notify_task_exit", task_index);
    }
  }

  scheduler::SetNotifyProcessorFtraceEnabled(false);
}

TaskManager::TaskManager()
    : task_queue_size_(1000),
      task_queue_(new base::BoundedQueue<std::function<void()>>()) {
  if (!task_queue_->Init(task_queue_size_, new base::BlockWaitStrategy())) {
    AERROR << "Task queue init failed";
    throw std::runtime_error("Task queue init failed");
  }
  auto func = [this]() {
    while (!stop_) {
      std::function<void()> task;
      if (!task_queue_->Dequeue(&task)) {
        auto routine = croutine::CRoutine::GetCurrentRoutine();
        routine->HangUp();
        continue;
      }
      task();
    }
  };

  num_threads_ = scheduler::Instance()->TaskPoolSize();
  auto factory = croutine::CreateRoutineFactory(std::move(func));
  tasks_.reserve(num_threads_);
  for (uint32_t i = 0; i < num_threads_; i++) {
    auto task_name = task_prefix + std::to_string(i);
    tasks_.push_back(common::GlobalData::RegisterTaskName(task_name));
    if (!scheduler::Instance()->CreateTask(factory, task_name)) {
      AERROR << "CreateTask failed:" << task_name;
    }
  }
}

TaskManager::~TaskManager() { Shutdown(); }

void TaskManager::Shutdown() {
  if (stop_.exchange(true)) {
    return;
  }
  for (uint32_t i = 0; i < num_threads_; i++) {
    scheduler::Instance()->RemoveTask(task_prefix + std::to_string(i));
  }
}

}  // namespace cyber
}  // namespace apollo
