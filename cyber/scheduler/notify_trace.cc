/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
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

#include "cyber/scheduler/notify_trace.h"

#include <dlfcn.h>
#include <time.h>

#include <atomic>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace apollo {
namespace cyber {
namespace scheduler {
namespace {

thread_local bool notify_runtime_trace_active = false;
thread_local NotifyRuntimeMetrics notify_runtime_metrics;
thread_local bool thread_ftrace_registered = false;
thread_local bool notify_processor_ftrace_enabled = false;
std::atomic<bool> control_process_ftrace_enabled{false};
std::atomic<bool> prediction_process_ftrace_enabled{false};

constexpr char kThreadFtraceLibrary[] =
    "/media/ssd/ftrace-thread/build/libthread_ftrace.so";
constexpr char kThreadFtraceOutputDir[] =
    "/media/ssd/tmp/thread_ftrace";

using ThreadFtraceSetOutputDirFn = int (*)(const char*);
using ThreadFtraceRegisterFn = int (*)(const char*);
using ThreadFtraceCallFn = int (*)();

struct ThreadFtraceApi {
  void* handle = nullptr;
  ThreadFtraceRegisterFn register_thread = nullptr;
  ThreadFtraceCallFn start = nullptr;
  ThreadFtraceCallFn stop = nullptr;
  ThreadFtraceCallFn unregister_thread = nullptr;
};

ThreadFtraceApi& GetThreadFtraceApi() {
  static ThreadFtraceApi api;
  return api;
}

uint64_t MonoNowNs() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + ts.tv_nsec;
}

}  // namespace

void BeginNotifyRuntimeTrace() {
  notify_runtime_metrics = {};
  notify_runtime_trace_active = true;
}

NotifyRuntimeMetrics EndNotifyRuntimeTrace() {
  notify_runtime_trace_active = false;
  return notify_runtime_metrics;
}

uint64_t NotifyRuntimeTraceNowNs() {
  return notify_runtime_trace_active ? MonoNowNs() : 0;
}

void AddNotifyMutexLockWallNs(uint64_t duration_ns) {
  if (notify_runtime_trace_active) {
    notify_runtime_metrics.mutex_lock_wall_ns += duration_ns;
  }
}

void AddNotifyCvNotifyNs(uint64_t duration_ns) {
  if (notify_runtime_trace_active) {
    notify_runtime_metrics.cv_notify_ns += duration_ns;
  }
}

int InitializeThreadFtraceCurrentThread(const char* name) {
  if (thread_ftrace_registered) { return 0; }
  // Processor threads can first initialize the shared API concurrently.
  static std::mutex initialize_mutex;
  std::lock_guard<std::mutex> lock(initialize_mutex);
  auto& api = GetThreadFtraceApi();
  if (api.handle == nullptr) {
    void* handle = dlopen(kThreadFtraceLibrary, RTLD_NOW | RTLD_LOCAL);
    if (handle == nullptr) {
      return -ENOSYS;
    }
    const auto set_output_dir = reinterpret_cast<ThreadFtraceSetOutputDirFn>(
        dlsym(handle, "thread_ftrace_set_output_dir"));
    const auto register_thread = reinterpret_cast<ThreadFtraceRegisterFn>(
        dlsym(handle, "thread_ftrace_register"));
    const auto start = reinterpret_cast<ThreadFtraceCallFn>(
        dlsym(handle, "thread_ftrace_start"));
    const auto stop = reinterpret_cast<ThreadFtraceCallFn>(
        dlsym(handle, "thread_ftrace_stop"));
    const auto unregister_thread = reinterpret_cast<ThreadFtraceCallFn>(
        dlsym(handle, "thread_ftrace_unregister"));
    if (set_output_dir == nullptr || register_thread == nullptr ||
        start == nullptr || stop == nullptr || unregister_thread == nullptr) {
      dlclose(handle);
      return -ENOSYS;
    }
    const int output_dir_result = set_output_dir(kThreadFtraceOutputDir);
    if (output_dir_result != 0) {
      dlclose(handle);
      return output_dir_result;
    }
    // Keep the library loaded while Apollo may call the cached functions.
    api.handle = handle;
    api.register_thread = register_thread;
    api.start = start;
    api.stop = stop;
    api.unregister_thread = unregister_thread;
  }
  const int result = api.register_thread(name);
  thread_ftrace_registered = result == 0;
  return result;
}

void EnableControlProcessFtrace() {
  control_process_ftrace_enabled.store(true, std::memory_order_release);
}

bool IsControlProcessFtraceEnabled() {
  return control_process_ftrace_enabled.load(std::memory_order_acquire);
}

bool StartControlProcessorWaitFtrace() {
  return IsControlProcessFtraceEnabled() && thread_ftrace_registered &&
         GetThreadFtraceApi().start() == 0;
}

void StopControlProcessorWaitFtrace() {
  if (thread_ftrace_registered) {
    (void)GetThreadFtraceApi().stop();
  }
}

void EnablePredictionProcessFtrace() {
  prediction_process_ftrace_enabled.store(true, std::memory_order_release);
}

bool IsPredictionNotifyFtraceEnabled() {
  return prediction_process_ftrace_enabled.load(std::memory_order_acquire);
}

bool StartPredictionProcessorWaitFtrace() {
  return IsPredictionNotifyFtraceEnabled() && thread_ftrace_registered &&
         GetThreadFtraceApi().start() == 0;
}

void StopPredictionProcessorWaitFtrace() {
  StopControlProcessorWaitFtrace();
}

int ShutdownThreadFtraceCurrentThread() {
  if (!thread_ftrace_registered) {
    return -ENOENT;
  }
  const int result = GetThreadFtraceApi().unregister_thread();
  if (result == 0 || result == -ENOENT) {
    thread_ftrace_registered = false;
    notify_processor_ftrace_enabled = false;
  }
  return result;
}

void SetNotifyProcessorFtraceEnabled(bool enabled) {
  notify_processor_ftrace_enabled = enabled;
}

bool StartNotifyProcessorFtrace() {
  return notify_processor_ftrace_enabled && thread_ftrace_registered &&
         GetThreadFtraceApi().start() == 0;
}

void StopNotifyProcessorFtrace() {
  (void)GetThreadFtraceApi().stop();
}

}  // namespace scheduler
}  // namespace cyber
}  // namespace apollo
