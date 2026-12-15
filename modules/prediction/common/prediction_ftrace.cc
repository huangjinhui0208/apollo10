#include "modules/prediction/common/prediction_ftrace.h"

#include <dlfcn.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace apollo {
namespace prediction {

PredictionFtraceApi prediction_ftrace_api;
thread_local PredictionFtraceState prediction_ftrace_state;

extern "C" void PredictionCruiseInputToDevice(CruiseFtraceArguments*) noexcept;
extern "C" void PredictionCruiseForward(CruiseFtraceArguments*) noexcept;
extern "C" void PredictionCruiseProbabilityToCpu(CruiseFtraceArguments*) noexcept;
extern "C" void PredictionCruiseFinishTimeToCpu(CruiseFtraceArguments*) noexcept;

namespace {
// These bytes have no application data and must never be read or written.
// Release only their interior pages once: the tool then owns any trampolines
// mapped into the hole, so repeating munmap would destroy live Hook code.
alignas(65536) unsigned char hook_space_reserve[1024U * 1024U]
    __attribute__((section(".bss.prediction_ftrace_hook_reserve"), used)) = {};
std::once_flag hook_space_once;
int hook_space_result = 0;

int PrepareHookSpace() {
  std::call_once(hook_space_once, [] {
    uintptr_t begin = 0;
    uintptr_t bytes = 0;
    const auto release = [&]() -> int {
      const long page_result = sysconf(_SC_PAGESIZE);
      if (page_result <= 0) { return -EINVAL; }
      const uintptr_t page = static_cast<uintptr_t>(page_result);
      if ((page & (page - 1U)) != 0U ||
          page > sizeof(hook_space_reserve) / 4U) {
        return -EOPNOTSUPP;
      }
      const uintptr_t raw = reinterpret_cast<uintptr_t>(hook_space_reserve);
      begin = (raw + page - 1U) & ~(page - 1U);
      const uintptr_t end = (raw + sizeof(hook_space_reserve)) & ~(page - 1U);
      if (end <= begin || end - begin < 4U * page) { return -ENOSPC; }
      bytes = end - begin;
      const uintptr_t targets[] = {
          reinterpret_cast<uintptr_t>(&PredictionCruiseInputToDevice),
          reinterpret_cast<uintptr_t>(&PredictionCruiseForward),
          reinterpret_cast<uintptr_t>(&PredictionCruiseProbabilityToCpu),
          reinterpret_cast<uintptr_t>(&PredictionCruiseFinishTimeToCpu)};
      const uintptr_t range = 128U * 1024U * 1024U - page;
      for (const uintptr_t target : targets) {
        const uintptr_t near_distance =
            begin > target ? begin - target : target - begin;
        const uintptr_t far_distance =
            end > target ? end - target : target - end;
        if (near_distance > range || far_distance > range) { return -ERANGE; }
      }
      return munmap(reinterpret_cast<void*>(begin), bytes) == 0 ? 0 : -errno;
    };
    hook_space_result = release();
    std::fprintf(stderr,
        "[prediction_ftrace] hook_space_begin=%p bytes=%llu result=%d\n",
        reinterpret_cast<void*>(begin),
        static_cast<unsigned long long>(bytes), hook_space_result);
  });
  return hook_space_result;
}

std::once_flag initialize_once;
int (*register_thread)(const char*) = nullptr;
int (*ensure_thread)(const char*) = nullptr;
int (*unregister_thread)() = nullptr;
// Retain the handle: worker TLS cleanup and installed Hooks may still use it.
void* library_handle = nullptr;
constexpr char kThreadName[] = "prediction_cruise_worker";
// Retain the Cruise adapter code, but use shared notification capture by default.
constexpr bool kCruiseFtraceEnabled = false;

uint64_t NowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

void Initialize() {
  if (!kCruiseFtraceEnabled) { return; }
  const char* enabled = std::getenv("PREDICTION_FTRACE_ENABLE");
  if (enabled && std::strcmp(enabled, "0") == 0) { return; }
  const char* library = std::getenv("PREDICTION_FTRACE_LIBRARY");
  if (!library || !*library) {
    library = "/media/ssd/ftrace-thread/build/libthread_ftrace.so";
  }
  const char* output = std::getenv("PREDICTION_FTRACE_OUTPUT_DIR");
  if (!output || !*output) {
    output = "/media/ssd/hjh/prediction_cruise_fourpoints_20261022/captures";
  }
  struct stat directory = {};
  if (library[0] != '/' || output[0] != '/' || stat(output, &directory) != 0 ||
      !S_ISDIR(directory.st_mode) || access(output, W_OK | X_OK) != 0) {
    std::fprintf(stderr, "[prediction_ftrace] invalid library/output; disabled\n");
    return;
  }
  library_handle = dlopen(library, RTLD_NOW | RTLD_LOCAL);
  if (!library_handle) {
    std::fprintf(stderr, "[prediction_ftrace] dlopen failed: %s\n", dlerror());
    return;
  }
  const auto set_output = reinterpret_cast<int (*)(const char*)>(
      dlsym(library_handle, "thread_ftrace_set_output_dir"));
  register_thread = reinterpret_cast<int (*)(const char*)>(
      dlsym(library_handle, "thread_ftrace_register"));
  ensure_thread = reinterpret_cast<int (*)(const char*)>(
      dlsym(library_handle, "thread_ftrace_ensure_registered"));
  unregister_thread = reinterpret_cast<int (*)()>(
      dlsym(library_handle, "thread_ftrace_unregister"));
  prediction_ftrace_api.start = reinterpret_cast<int (*)()>(
      dlsym(library_handle, "thread_ftrace_start"));
  prediction_ftrace_api.stop = reinterpret_cast<int (*)()>(
      dlsym(library_handle, "thread_ftrace_stop"));
  if (!set_output || !register_thread || !ensure_thread || !unregister_thread ||
      !prediction_ftrace_api.start || !prediction_ftrace_api.stop) {
    std::fprintf(stderr, "[prediction_ftrace] missing public API; disabled\n");
    return;
  }
  const int result = set_output(output);
  if (result != 0) {
    std::fprintf(stderr, "[prediction_ftrace] set_output_dir=%d; disabled\n", result);
    return;
  }
  prediction_ftrace_api.prepare_hook_space = PrepareHookSpace;
  prediction_ftrace_api.enabled = true;
  std::fprintf(stderr, "[prediction_ftrace] four CruiseMLP points enabled output=%s\n", output);
}

struct ThreadLifetime {
  uint64_t retry_at_ns = 0;
  int last_registration = 0;
  bool reported_failure = false;
  ~ThreadLifetime() {
    auto& state = prediction_ftrace_state;
    if (!state.registered) { return; }
    if (state.active) {
      state.last_stop = prediction_ftrace_api.stop();
      if (state.last_stop == 0) { state.active = false; ++state.stops; }
      // A stale session may have cleared the tool's cycle despite a failed
      // boundary write. EINVAL/ENOENT confirms no owned cycle remains.
      else if (state.last_stop == -EINVAL || state.last_stop == -ENOENT) {
        state.active = false;
      }
    }
    const int result = state.active ? -EBUSY : unregister_thread();
    std::fprintf(stderr,
        "[prediction_ftrace] tid=%ld starts=%llu stops=%llu busy=%llu failures=%llu last_start=%d last_stop=%d unregister=%d\n",
        syscall(SYS_gettid), static_cast<unsigned long long>(state.starts),
        static_cast<unsigned long long>(state.stops),
        static_cast<unsigned long long>(state.busy),
        static_cast<unsigned long long>(state.failures),
        state.last_start, state.last_stop, result);
  }
};
thread_local ThreadLifetime lifetime;
}  // namespace

void InitializePredictionFtrace() {
  std::call_once(initialize_once, Initialize);
}

void PreparePredictionFtraceThread() {
  // Initialization is normally completed by PredictionComponent::Init().
  InitializePredictionFtrace();
  if (!prediction_ftrace_api.enabled) { return; }
  auto& state = prediction_ftrace_state;
  if (state.disabled) {
    if (!lifetime.reported_failure) {
      std::fprintf(stderr, "[prediction_ftrace] tid=%ld disabled last_start=%d last_stop=%d\n",
                   syscall(SYS_gettid), state.last_start, state.last_stop);
      lifetime.reported_failure = true;
    }
    return;
  }
  if (state.active || (state.registered && !state.recover)) { return; }
  const uint64_t now = NowNs();
  if (now < lifetime.retry_at_ns) { return; }
  lifetime.retry_at_ns = now + 1000000000ULL;
  const int result = state.recover ? ensure_thread(kThreadName)
                                   : register_thread(kThreadName);
  if (result == 0) {
    state.registered = true;
    state.recover = false;
  } else if (result == -EALREADY || result == -ENAMETOOLONG ||
             result == -ESHUTDOWN) {
    state.disabled = true;
  }
  if (result != lifetime.last_registration || result == 0) {
    std::fprintf(stderr, "[prediction_ftrace] tid=%ld register=%d maintenance_us=%llu\n",
        syscall(SYS_gettid), result,
        static_cast<unsigned long long>((NowNs() - now) / 1000));
  }
  lifetime.last_registration = result;
}

}  // namespace prediction
}  // namespace apollo
