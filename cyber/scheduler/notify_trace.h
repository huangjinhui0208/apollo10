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

#ifndef CYBER_SCHEDULER_NOTIFY_TRACE_H_
#define CYBER_SCHEDULER_NOTIFY_TRACE_H_

#include <cstdint>

namespace apollo {
namespace cyber {
namespace scheduler {

struct NotifyRuntimeMetrics {
  uint64_t mutex_lock_wall_ns = 0;
  uint64_t cv_notify_ns = 0;
};

// These hooks are thread-local and active only while the instrumented
// TaskManager caller synchronously executes one NotifyTask().
void BeginNotifyRuntimeTrace();
NotifyRuntimeMetrics EndNotifyRuntimeTrace();
uint64_t NotifyRuntimeTraceNowNs();
void AddNotifyMutexLockWallNs(uint64_t duration_ns);
void AddNotifyCvNotifyNs(uint64_t duration_ns);

// Optional thread_ftrace integration. Registration is performed once by the
// TimingWheel thread outside its hot loop, or by a Prediction Processor thread.
// TaskManager selects notifications; SchedulerClassic starts/stops one capture
// around each NotifyProcessor() invocation.
int InitializeThreadFtraceCurrentThread(const char* name);
int ShutdownThreadFtraceCurrentThread();
// A process becomes eligible for Control-only capture only after its
// TimingWheel receives a TimerTask explicitly marked as the Control timer.
void EnableControlProcessFtrace();
bool IsControlProcessFtraceEnabled();
// Processor OS threads register lazily after the Control-process gate opens.
// Their measured cycles cover only ProcessorContext::Wait().
bool StartControlProcessorWaitFtrace();
void StopControlProcessorWaitFtrace();
// SemanticMap initialization enables capture; Processor owns thread registration.
void EnablePredictionProcessFtrace();
bool IsPredictionNotifyFtraceEnabled();
bool StartPredictionProcessorWaitFtrace();
void StopPredictionProcessorWaitFtrace();
void SetNotifyProcessorFtraceEnabled(bool enabled);
bool StartNotifyProcessorFtrace();
void StopNotifyProcessorFtrace();

}  // namespace scheduler
}  // namespace cyber
}  // namespace apollo

#endif  // CYBER_SCHEDULER_NOTIFY_TRACE_H_
