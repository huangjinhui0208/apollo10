#pragma once

#include <cerrno>
#include <cstdint>

namespace apollo {
namespace prediction {

// Public thread_ftrace API, dynamically resolved without its header dependency.
struct PredictionFtraceApi {
  int (*start)() = nullptr;
  int (*stop)() = nullptr;
  // Prediction-owned preparation, not an additional thread_ftrace API.
  int (*prepare_hook_space)() = nullptr;
  bool enabled = false;
};

struct PredictionFtraceState {
  bool registered = false;
  bool active = false;
  bool disabled = false;
  bool recover = false;
  uint64_t starts = 0;
  uint64_t stops = 0;
  uint64_t busy = 0;
  uint64_t failures = 0;
  int last_start = 0;
  int last_stop = 0;
};

extern PredictionFtraceApi prediction_ftrace_api;
extern thread_local PredictionFtraceState prediction_ftrace_state;

void InitializePredictionFtrace();
// Only at callback/worker boundaries, before the original measured task body.
void PreparePredictionFtraceThread();

// One start call site selects the four direct callees even when the Worker
// reaches CruiseMLP through an evaluator virtual call.
enum class CruiseFtracePoint {
  kInput,
  kForward,
  kProbability,
  kFinishTime,
  kWorker
};
struct CruiseFtraceArguments;
extern "C" void PredictionCruiseFtraceRun(
    CruiseFtracePoint point, CruiseFtraceArguments* args,
    void (*worker)(void*) = nullptr, void* worker_context = nullptr);

inline bool PredictionFtraceActive() {
  const auto& state = prediction_ftrace_state;
  return prediction_ftrace_api.enabled && state.registered && !state.disabled &&
         !state.recover && state.active;
}

inline bool PredictionFtraceReady() {
  const auto& state = prediction_ftrace_state;
  return prediction_ftrace_api.enabled && state.registered && !state.disabled &&
         !state.recover && !state.active;
}

class PredictionFtraceCycle {
 public:
  __attribute__((always_inline)) explicit PredictionFtraceCycle(int result)
      : owned_(result == 0) {
    auto& state = prediction_ftrace_state;
    state.last_start = result;
    if (owned_) {
      state.active = true;
      ++state.starts;
    } else if (result == -EBUSY || result == -EALREADY) {
      ++state.busy;
    } else {
      ++state.failures;
      state.recover = result == -ESTALE || result == -ENOTCONN;
      state.disabled = !state.recover;
    }
  }
  __attribute__((always_inline)) ~PredictionFtraceCycle() {
    if (!owned_) { return; }
    auto& state = prediction_ftrace_state;
    state.last_stop = prediction_ftrace_api.stop();
    if (state.last_stop == 0) {
      state.active = false;
      ++state.stops;
    } else {
      ++state.failures;
      state.disabled = true;
    }
  }
  PredictionFtraceCycle(const PredictionFtraceCycle&) = delete;
  PredictionFtraceCycle& operator=(const PredictionFtraceCycle&) = delete;

 private:
  bool owned_;
};

}  // namespace prediction
}  // namespace apollo
