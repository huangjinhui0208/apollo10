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

#ifndef CYBER_TASK_TASK_MANAGER_H_
#define CYBER_TASK_TASK_MANAGER_H_

#include <atomic>
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "cyber/base/bounded_queue.h"
#include "cyber/scheduler/scheduler_factory.h"

namespace apollo {
namespace cyber {

// Opt-in context for attributing one caller's synchronous TaskManager work.
// The context is thread-local, so normal Async callers neither emit trace
// records nor share state with the instrumented caller.
struct TaskManagerTraceContext {
  const char* module = nullptr;
  uint64_t trace_id = 0;
  uint32_t proc_id = 0;
};

class ScopedTaskManagerTrace {
 public:
  ScopedTaskManagerTrace(const char* module, uint64_t trace_id,
                         uint32_t proc_id);
  ~ScopedTaskManagerTrace();

  ScopedTaskManagerTrace(const ScopedTaskManagerTrace&) = delete;
  ScopedTaskManagerTrace& operator=(const ScopedTaskManagerTrace&) = delete;

 private:
  TaskManagerTraceContext previous_;
};

// Measures one synchronous Scheduler::NotifyTask() call.  It emits a single
// diagnostic row only when the wall time exceeds the configured threshold;
// normal calls perform no trace enqueue.
class ScopedTaskManagerNotifyTrace {
 public:
  ScopedTaskManagerNotifyTrace(uint32_t worker_index, bool enabled);
  ~ScopedTaskManagerNotifyTrace();

  ScopedTaskManagerNotifyTrace(const ScopedTaskManagerNotifyTrace&) = delete;
  ScopedTaskManagerNotifyTrace& operator=(
      const ScopedTaskManagerNotifyTrace&) = delete;

 private:
  bool enabled_ = false;
  uint32_t worker_index_ = 0;
  uint64_t trace_id_ = 0;
  uint64_t wall_start_ns_ = 0;
  uint64_t thread_cpu_start_ns_ = 0;
  uint64_t voluntary_context_switches_start_ = 0;
  uint64_t involuntary_context_switches_start_ = 0;
  int32_t cpu_start_ = -1;
};

void TraceTaskManagerEvent(const char* phase);
void TraceTaskManagerEvent(const char* phase, uint32_t proc_id);
bool IsTaskManagerTraceEnabled();
// Legacy per-worker enter/exit events are disabled by default because one
// Async wakes every TaskManager worker. Set
// APOLLO_TASKMANAGER_NOTIFY_DETAIL_TRACE=1 before mainboard starts only when
// the full event sequence is explicitly needed; slow-call summaries do not
// depend on this switch.
bool IsTaskManagerNotifyDetailTraceEnabled();

class TaskManager {
 public:
  virtual ~TaskManager();

  void Shutdown();

  template <typename F, typename... Args>
  auto Enqueue(F&& func, Args&&... args)
      -> std::future<typename std::result_of<F(Args...)>::type> {
    using return_type = typename std::result_of<F(Args...)>::type;
    auto task = std::make_shared<std::packaged_task<return_type()>>(
        std::bind(std::forward<F>(func), std::forward<Args>(args)...));
    if (!stop_.load()) {
      const bool trace_task_manager = IsTaskManagerTraceEnabled();
      const bool trace_notify_detail =
          trace_task_manager && IsTaskManagerNotifyDetailTraceEnabled();
      if (trace_task_manager) {
        TraceTaskManagerEvent("cyber_taskmanager_queue_enqueue_enter");
      }
      task_queue_->Enqueue([task]() { (*task)(); });
      if (trace_task_manager) {
        TraceTaskManagerEvent("cyber_taskmanager_queue_enqueue_exit");
        TraceTaskManagerEvent("cyber_taskmanager_notify_tasks_enter");
      }
      NotifyWorkers(trace_task_manager, trace_notify_detail);
      if (trace_task_manager) {
        TraceTaskManagerEvent("cyber_taskmanager_notify_tasks_exit");
      }
    }
    std::future<return_type> res(task->get_future());
    return res;
  }

 private:
  // Keep Control scope selection out of the Enqueue template. The optional
  // thread_ftrace boundary is applied to each NotifyProcessor() call below it.
  void NotifyWorkers(bool trace_task_manager, bool trace_notify_detail);

  uint32_t num_threads_ = 0;
  uint32_t task_queue_size_ = 1000;
  std::atomic<bool> stop_ = {false};
  std::vector<uint64_t> tasks_;
  std::shared_ptr<base::BoundedQueue<std::function<void()>>> task_queue_;
  DECLARE_SINGLETON(TaskManager);
};

}  // namespace cyber
}  // namespace apollo

#endif  // CYBER_TASK_TASK_MANAGER_H_
