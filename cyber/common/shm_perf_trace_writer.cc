#include <fcntl.h>
#include <inttypes.h>
#include "cyber/common/shm_perf_trace_writer.h"

#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <cctype>
#include <mutex>
#include <sstream>
#include <string>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#include <sched.h>

#include "cyber/common/log.h"

namespace apollo {
namespace cyber {
namespace common {

namespace {

constexpr bool ShmPerfTraceActive() { return kShmPerfTraceEnabled; }

int GetTraceMarkerFd() {
  static const int fd =
      ::open("/sys/kernel/tracing/trace_marker", O_WRONLY | O_CLOEXEC);
  return fd;
}

void WriteSlowMarker(const std::string& channel, const std::string& write_id,
                     uint64_t wall_ns, uint64_t cpu_ns,
                     const std::string& reason, uint64_t mono_ns) {
  const int fd = GetTraceMarkerFd();
  if (fd < 0) {
    return;
  }

  std::string r = reason;
  for (char& c : r) {
    if (c == '\n' || c == '\r') {
      c = ' ';
    }
  }
  if (r.size() > 240) {
    r.resize(240);
  }

  char buf[768];
  const int n = std::snprintf(
      buf, sizeof(buf),
      "SHM_SLOW_WRITE channel=%s write_id=%s wall_ns=%" PRIu64
      " cpu_ns=%" PRIu64 " marker_mono_ns=%" PRIu64 " reason=%s\n",
      channel.c_str(), write_id.c_str(), wall_ns, cpu_ns, mono_ns,
      r.c_str());
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
    (void)::write(fd, buf, static_cast<size_t>(n));
  }
}

}  // namespace

uint64_t ShmPerfMonoNowNs();
uint64_t ShmPerfThreadCpuNowNs();
int ShmPerfCpuId();

namespace detail {

constexpr const char* kCollectActiveFile = "/apollo/data/scb_data/.collect_active";
constexpr const char* kScbDataRoot = "/apollo/data/scb_data";
constexpr int kMaxShmPhases = 32;

inline void TrimRight(std::string* s) {
  while (!s->empty() && (s->back() == '\n' || s->back() == '\r' ||
                         s->back() == ' ' || s->back() == '\t')) {
    s->pop_back();
  }
}

inline bool ReadCollectActiveRunIdFromFile(std::string* run_id) {
  if (run_id == nullptr) {
    return false;
  }
  if (access(kCollectActiveFile, F_OK) != 0) {
    return false;
  }

  std::ifstream f(kCollectActiveFile);
  if (!f.is_open()) {
    return false;
  }
  std::getline(f, *run_id);
  TrimRight(run_id);
  return !run_id->empty();
}

inline uint32_t GetTidU32() {
  return static_cast<uint32_t>(syscall(SYS_gettid));
}

struct ChannelThresholdNs {
  uint64_t writer_total = UINT64_MAX;
  uint64_t writer_copy = UINT64_MAX;
  uint64_t writer_transmit = UINT64_MAX;
  uint64_t shm_bytesize = UINT64_MAX;
  uint64_t shm_acquire_block = UINT64_MAX;
  uint64_t shm_serialize = UINT64_MAX;
  uint64_t shm_msg_info = UINT64_MAX;
  uint64_t shm_release_block = UINT64_MAX;
  uint64_t shm_notify = UINT64_MAX;
};

const ChannelThresholdNs* LookupChannelThresholds(const std::string& channel) {
  // Thresholds = 2 * phase p99 (ns); see cyber/docs/shm_write_observability_cn.md §6.
  static const ChannelThresholdNs kControl = {
      203400,
      57800,
      UINT64_MAX,
      57800,
      59800,
      73400,
      UINT64_MAX,
      UINT64_MAX,
      12400,
  };
  static const ChannelThresholdNs kPlanning = {
      1304200,
      541800,
      UINT64_MAX,
      541800,
      57400,
      692600,
      UINT64_MAX,
      UINT64_MAX,
      12400,
  };
  // Same scale as control until a baseline 2×p99 is measured for prediction.
  static const ChannelThresholdNs kPrediction = {
      203400,
      57800,
      UINT64_MAX,
      57800,
      59800,
      73400,
      UINT64_MAX,
      UINT64_MAX,
      12400,
  };
  if (channel == "/apollo/control") {
    return &kControl;
  }
  if (channel == "/apollo/control/interactive") {
    return &kControl;
  }
  if (channel == "/apollo/planning") {
    return &kPlanning;
  }
  if (channel == "/apollo/prediction") {
    return &kPrediction;
  }
  return nullptr;
}

uint64_t ThresholdForPhase(const ChannelThresholdNs* lim, const char* phase) {
  if (lim == nullptr) {
    return UINT64_MAX;
  }
  if (std::strcmp(phase, "writer_copy") == 0) {
    return lim->writer_copy;
  }
  if (std::strcmp(phase, "writer_transmit") == 0) {
    return lim->writer_transmit;
  }
  if (std::strcmp(phase, "shm_bytesize") == 0) {
    return lim->shm_bytesize;
  }
  if (std::strcmp(phase, "shm_acquire_block") == 0) {
    return lim->shm_acquire_block;
  }
  if (std::strcmp(phase, "shm_serialize") == 0) {
    return lim->shm_serialize;
  }
  if (std::strcmp(phase, "shm_msg_info") == 0) {
    return lim->shm_msg_info;
  }
  if (std::strcmp(phase, "shm_release_block") == 0) {
    return lim->shm_release_block;
  }
  if (std::strcmp(phase, "shm_notify") == 0) {
    return lim->shm_notify;
  }
  return UINT64_MAX;
}

struct PublishTls {
  bool in_publish = false;
  std::string write_id;
  uint64_t wall_start_ns = 0;
  bool has_writer_body = false;
  uint64_t writer_body_wall_b = 0;
  uint64_t writer_body_wall_e = 0;
  uint64_t writer_body_cpu_b = 0;
  uint64_t writer_body_cpu_e = 0;
  bool has_copy = false;
  uint64_t copy_wall_ns = 0;
  uint64_t copy_cpu_ns = 0;
  uint64_t copy_mono_end_ns = 0;
  int32_t copy_cpu_id_begin = -1;
  int32_t copy_cpu_id_end = -1;
  bool has_transmit = false;
  uint64_t transmit_wall_ns = 0;
  uint64_t transmit_cpu_ns = 0;
  uint64_t transmit_mono_end_ns = 0;
  int32_t transmit_cpu_id_begin = -1;
  int32_t transmit_cpu_id_end = -1;
  std::array<ShmPerPhaseSample, kMaxShmPhases> shm_phases{};
  int shm_phase_count = 0;
};

thread_local PublishTls g_pub_tls;

std::string MakeWriteIdString() {
  static thread_local uint32_t seq = 0;
  ++seq;
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%d_%u_%u", static_cast<int>(getpid()),
                static_cast<unsigned>(GetTidU32()),
                static_cast<unsigned>(seq));
  return std::string(buf);
}

inline void TrimBoth(std::string* s) {
  if (s == nullptr) {
    return;
  }
  while (!s->empty() && (s->front() == ' ' || s->front() == '\t')) {
    s->erase(s->begin());
  }
  TrimRight(s);
}

bool AccountingModeFromEnv() {
  const char* m = std::getenv("SHM_TRACE_MODE");
  if (m == nullptr) {
    return false;
  }
  std::string v(m);
  for (auto& c : v) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return v == "accounting";
}

int AccountingDurationSecFromEnv() {
  const char* v = std::getenv("SHM_TRACE_DURATION_SEC");
  if (v == nullptr || v[0] == '\0') {
    return 60;
  }
  int n = std::atoi(v);
  return n > 0 ? n : 60;
}

bool AccountingChannelListed(const std::string& channel) {
  const char* raw = std::getenv("SHM_TRACE_CHANNELS");
  if (raw == nullptr || raw[0] == '\0') {
    return false;
  }
  std::stringstream ss(raw);
  std::string item;
  while (std::getline(ss, item, ',')) {
    TrimBoth(&item);
    if (!item.empty() && item == channel) {
      return true;
    }
  }
  return false;
}

bool ShouldForceAccountingFlush(const std::string& channel) {
  if (!AccountingModeFromEnv() || !AccountingChannelListed(channel)) {
    return false;
  }
  static std::mutex mu;
  static bool deadline_inited = false;
  static std::chrono::steady_clock::time_point deadline;
  std::lock_guard<std::mutex> lk(mu);
  if (!deadline_inited) {
    deadline_inited = true;
    deadline = std::chrono::steady_clock::now() +
               std::chrono::seconds(AccountingDurationSecFromEnv());
  }
  return std::chrono::steady_clock::now() < deadline;
}

inline std::string SanitizeReasonField(const std::string& in) {
  std::string o = in;
  for (char& c : o) {
    if (c == ',' || c == '\n' || c == '\r') {
      c = ';';
    }
  }
  return o;
}

uint32_t MakeRowFlags(bool accounting_row, bool threshold_row) {
  uint32_t f = 0;
  if (accounting_row) {
    f |= 1u;
  }
  if (threshold_row) {
    f |= 2u;
  }
  return f;
}

constexpr auto kRunIdCacheInterval = std::chrono::milliseconds(200);

class ShmPerfTraceWriter {
 public:
  static ShmPerfTraceWriter& Instance() {
    static ShmPerfTraceWriter writer;
    return writer;
  }

  void Write(const ShmTraceRow& row) {
    std::lock_guard<std::mutex> lock(mu_);

    if (!PrimeRunIdLocked()) {
      CloseLocked();
      return;
    }
    const std::string& run_id = cached_run_id_;
    if (!EnsureStreamLocked(run_id)) {
      return;
    }

    const std::string reason = SanitizeReasonField(row.reason);
    file_ << run_id << "," << row.write_id << "," << row.phase << ","
          << row.phase_level << "," << row.channel << "," << getpid() << ","
          << GetTidU32() << "," << row.begin_ns << "," << row.end_ns << ","
          << row.wall_ns << "," << row.cpu_ns << "," << row.msg_size << ","
          << row.block_index << "," << reason << "," << row.flags << "\n";
  }

  void WriteContention(const ShmContentionTraceRow& row) {
    std::lock_guard<std::mutex> lock(mu_);

    if (!PrimeRunIdLocked()) {
      CloseLocked();
      return;
    }
    const std::string& run_id = cached_run_id_;
    if (!EnsureStreamLocked(run_id)) {
      return;
    }

    const uint64_t mono_ns = row.mono_ns == 0 ? ShmPerfMonoNowNs() : row.mono_ns;
    contention_file_ << run_id << "," << row.write_id << "," << mono_ns << ","
                       << row.channel << "," << row.channel_id << ","
                       << row.block_index << "," << row.waiter_pid << ","
                       << row.waiter_tid << "," << row.wait_wall_ns << ","
                       << row.wait_cpu_ns << "," << row.observed_lock << ","
                       << row.try_count << "," << row.fail_read_count << ","
                       << row.fail_write_count << "," << row.fail_other_count << ","
                       << row.reader_count << "," << row.writer_pid << ","
                       << row.writer_tid << "," << row.reader_holders << "\n";
  }

 private:
  bool PrimeRunIdLocked() {
    const auto now = std::chrono::steady_clock::now();
    if (run_id_check_time_.time_since_epoch().count() == 0 ||
        (now - run_id_check_time_) >= kRunIdCacheInterval) {
      run_id_check_time_ = now;
      std::string fresh;
      if (!ReadCollectActiveRunIdFromFile(&fresh)) {
        cached_run_id_.clear();
      } else {
        cached_run_id_ = std::move(fresh);
      }
    }
    return !cached_run_id_.empty();
  }

  bool EnsureStreamLocked(const std::string& run_id) {
    if (run_id == current_run_id_ && file_.is_open()) {
      return true;
    }

    CloseLocked();
    current_run_id_ = run_id;
    const std::string run_write_dir =
        std::string(kScbDataRoot) + "/" + run_id + "/trace/write";
    const std::string pid_str = std::to_string(getpid());
    current_file_path_ =
        run_write_dir + "/cyber_shm_write_abnormal_" + pid_str + ".csv";
    current_contention_file_path_ =
        run_write_dir + "/cyber_shm_contention_" + pid_str + ".csv";

    std::error_code ec;
    std::filesystem::create_directories(run_write_dir, ec);
    if (ec) {
      AWARN << "[ShmPerfTraceWriter] create dir failed: " << ec.message();
      current_run_id_.clear();
      current_file_path_.clear();
      return false;
    }

    const bool exists = std::filesystem::exists(current_file_path_);
    file_.open(current_file_path_, std::ios::app);
    if (!file_.is_open()) {
      AWARN << "[ShmPerfTraceWriter] cannot open " << current_file_path_;
      current_run_id_.clear();
      current_file_path_.clear();
      return false;
    }

    std::error_code size_ec;
    const bool need_header =
        !exists || std::filesystem::file_size(current_file_path_, size_ec) == 0;
    if (!size_ec && need_header) {
      file_ << "run_id,write_id,phase,phase_level,channel,pid,tid,"
            << "begin_ns,end_ns,wall_ns,cpu_ns,msg_size,block_index,reason,"
            << "flags\n";
    }

    const bool contention_exists =
        std::filesystem::exists(current_contention_file_path_);
    contention_file_.open(current_contention_file_path_, std::ios::app);
    if (!contention_file_.is_open()) {
      AWARN << "[ShmPerfTraceWriter] cannot open " << current_contention_file_path_;
      CloseLocked();
      return false;
    }
    std::error_code csize_ec;
    const bool need_contention_header =
        !contention_exists ||
        std::filesystem::file_size(current_contention_file_path_, csize_ec) == 0;
    if (!csize_ec && need_contention_header) {
      contention_file_ << "run_id,write_id,mono_ns,channel,channel_id,block_index,"
                       << "waiter_pid,waiter_tid,wait_wall_ns,wait_cpu_ns,"
                       << "observed_lock,try_count,fail_read_count,fail_write_count,"
                       << "fail_other_count,reader_count,writer_pid,writer_tid,"
                       << "reader_holders\n";
    }
    return true;
  }

  void CloseLocked() {
    if (file_.is_open()) {
      file_.flush();
      file_.close();
    }
    if (contention_file_.is_open()) {
      contention_file_.flush();
      contention_file_.close();
    }
    current_run_id_.clear();
    current_file_path_.clear();
    current_contention_file_path_.clear();
  }

  ~ShmPerfTraceWriter() {
    std::lock_guard<std::mutex> lock(mu_);
    CloseLocked();
  }

  std::ofstream file_;
  std::ofstream contention_file_;
  std::mutex mu_;
  std::string current_run_id_;
  std::string current_file_path_;
  std::string current_contention_file_path_;
  std::string cached_run_id_;
  std::chrono::steady_clock::time_point run_id_check_time_{};
};

void DetailWriteShmTrace(const ShmTraceRow& row) {
  if (!ShmPerfTraceActive()) {
    return;
  }
  ShmPerfTraceWriter::Instance().Write(row);
}

void DetailWriteContentionTrace(const ShmContentionTraceRow& row) {
  if (!ShmPerfTraceActive()) {
    return;
  }
  ShmPerfTraceWriter::Instance().WriteContention(row);
}

void AppendExceed(std::string* out, const char* label) {
  if (out == nullptr || label == nullptr) {
    return;
  }
  if (!out->empty()) {
    out->append(";");
  }
  out->append(label);
}

void ShmWriteTlsBeginValuePublish() {
  if (!ShmPerfTraceActive()) {
    return;
  }
  g_pub_tls = PublishTls{};
  g_pub_tls.in_publish = true;
  const uint64_t w = ShmPerfMonoNowNs();
  g_pub_tls.wall_start_ns = w;
  g_pub_tls.writer_body_wall_b = w;
  g_pub_tls.writer_body_cpu_b = ShmPerfThreadCpuNowNs();
  g_pub_tls.write_id = MakeWriteIdString();
}

void ShmWriteTlsEnsurePtrPublish() {
  if (!ShmPerfTraceActive()) {
    return;
  }
  if (!g_pub_tls.in_publish) {
    g_pub_tls = PublishTls{};
    g_pub_tls.in_publish = true;
    const uint64_t w = ShmPerfMonoNowNs();
    g_pub_tls.wall_start_ns = w;
    g_pub_tls.writer_body_wall_b = w;
    g_pub_tls.writer_body_cpu_b = ShmPerfThreadCpuNowNs();
    g_pub_tls.write_id = MakeWriteIdString();
  }
}

void ShmWriteTlsSetWriterBodyEnd() {
  if (!g_pub_tls.in_publish) {
    return;
  }
  g_pub_tls.writer_body_wall_e = ShmPerfMonoNowNs();
  g_pub_tls.writer_body_cpu_e = ShmPerfThreadCpuNowNs();
  g_pub_tls.has_writer_body = true;
}

void ShmWriteTlsSetValueCopy(uint64_t wall_begin_ns, uint64_t wall_end_ns,
                             uint64_t cpu_begin_ns, uint64_t cpu_end_ns,
                             int32_t cpu_id_begin, int32_t cpu_id_end,
                             uint64_t mono_end_ns) {
  if (!g_pub_tls.in_publish) {
    return;
  }
  g_pub_tls.has_copy = true;
  g_pub_tls.copy_wall_ns = wall_end_ns - wall_begin_ns;
  g_pub_tls.copy_cpu_ns = cpu_end_ns - cpu_begin_ns;
  g_pub_tls.copy_mono_end_ns = mono_end_ns;
  g_pub_tls.copy_cpu_id_begin = cpu_id_begin;
  g_pub_tls.copy_cpu_id_end = cpu_id_end;
}

void ShmWriteTlsSetTransmit(uint64_t wall_begin_ns, uint64_t wall_end_ns,
                            uint64_t cpu_begin_ns, uint64_t cpu_end_ns,
                            int32_t cpu_id_begin, int32_t cpu_id_end,
                            uint64_t mono_end_ns) {
  if (!g_pub_tls.in_publish) {
    return;
  }
  g_pub_tls.has_transmit = true;
  g_pub_tls.transmit_wall_ns = wall_end_ns - wall_begin_ns;
  g_pub_tls.transmit_cpu_ns = cpu_end_ns - cpu_begin_ns;
  g_pub_tls.transmit_mono_end_ns = mono_end_ns;
  g_pub_tls.transmit_cpu_id_begin = cpu_id_begin;
  g_pub_tls.transmit_cpu_id_end = cpu_id_end;
}

void ShmWriteTlsClearShmPhasesOnly() {
  g_pub_tls.shm_phase_count = 0;
}

void ShmWriteTlsPushShmPhase(const ShmPerPhaseSample& sample) {
  if (!ShmPerfTraceActive()) {
    return;
  }
  if (!g_pub_tls.in_publish) {
    return;
  }
  if (g_pub_tls.shm_phase_count >= kMaxShmPhases) {
    return;
  }
  g_pub_tls.shm_phases[static_cast<size_t>(g_pub_tls.shm_phase_count)] = sample;
  ++g_pub_tls.shm_phase_count;
}

uint32_t ShmWriteTlsFinalizePublish(const std::string& channel, uint64_t channel_id) {
  (void)channel_id;
  if (!ShmPerfTraceActive()) {
    return 0;
  }
  if (!g_pub_tls.in_publish) {
    return 0;
  }

  const ChannelThresholdNs* lim = LookupChannelThresholds(channel);
  if (lim == nullptr) {
    g_pub_tls = PublishTls{};
    return 0;
  }

  const uint64_t span_end_ns = ShmPerfMonoNowNs();
  const uint64_t writer_total_ns = span_end_ns - g_pub_tls.wall_start_ns;

  const bool force_accounting = ShouldForceAccountingFlush(channel);

  std::string reason;
  if (force_accounting) {
    reason = "accounting";
  } else {
    if (writer_total_ns > lim->writer_total) {
      AppendExceed(&reason, "writer_total");
    }
    if (g_pub_tls.has_copy && g_pub_tls.copy_wall_ns > lim->writer_copy) {
      AppendExceed(&reason, "writer_copy");
    }
    if (g_pub_tls.has_transmit &&
        g_pub_tls.transmit_wall_ns > lim->writer_transmit) {
      AppendExceed(&reason, "writer_transmit");
    }
    for (int i = 0; i < g_pub_tls.shm_phase_count; ++i) {
      const ShmPerPhaseSample& s = g_pub_tls.shm_phases[static_cast<size_t>(i)];
      if (s.phase == nullptr) {
        continue;
      }
      const uint64_t th = ThresholdForPhase(lim, s.phase);
      if (s.wall_ns > th) {
        AppendExceed(&reason, s.phase);
      }
    }
  }

  if (reason.empty()) {
    g_pub_tls = PublishTls{};
    return 0;
  }

  const bool threshold_flush = !force_accounting && !reason.empty();
  const uint32_t row_flags =
      MakeRowFlags(force_accounting, threshold_flush);

  const std::string wid = g_pub_tls.write_id;

  if (g_pub_tls.has_writer_body) {
    const uint64_t wb = g_pub_tls.writer_body_wall_b;
    const uint64_t we = g_pub_tls.writer_body_wall_e;
    const uint64_t cb = g_pub_tls.writer_body_cpu_b;
    const uint64_t ce = g_pub_tls.writer_body_cpu_e;
    DetailWriteShmTrace({wid,
                   "writer_body",
                   "writer",
                   channel,
                   wb,
                   we,
                   we - wb,
                   ce - cb,
                   0,
                   -1,
                   reason,
                   row_flags});
  }

  if (g_pub_tls.has_copy) {
    const uint64_t end_ns = g_pub_tls.copy_mono_end_ns;
    const uint64_t begin_ns = end_ns - g_pub_tls.copy_wall_ns;
    DetailWriteShmTrace({wid,
                   "writer_copy",
                   "writer",
                   channel,
                   begin_ns,
                   end_ns,
                   g_pub_tls.copy_wall_ns,
                   g_pub_tls.copy_cpu_ns,
                   0,
                   -1,
                   reason,
                   row_flags});
  }

  if (g_pub_tls.has_transmit) {
    const uint64_t end_ns = g_pub_tls.transmit_mono_end_ns;
    const uint64_t begin_ns = end_ns - g_pub_tls.transmit_wall_ns;
    DetailWriteShmTrace({wid,
                   "writer_transmit",
                   "writer",
                   channel,
                   begin_ns,
                   end_ns,
                   g_pub_tls.transmit_wall_ns,
                   g_pub_tls.transmit_cpu_ns,
                   0,
                   -1,
                   reason,
                   row_flags});
  }

  for (int i = 0; i < g_pub_tls.shm_phase_count; ++i) {
    const ShmPerPhaseSample& s = g_pub_tls.shm_phases[static_cast<size_t>(i)];
    if (s.phase == nullptr) {
      continue;
    }
    DetailWriteShmTrace({wid,
                   s.phase,
                   "leaf",
                   channel,
                   s.mono_ns_begin,
                   s.mono_ns_end,
                   s.wall_ns,
                   s.cpu_ns,
                   s.msg_size,
                   s.block_index,
                   reason,
                   row_flags});
  }

  uint64_t publish_cpu_ns = 0;
  if (g_pub_tls.has_writer_body) {
    publish_cpu_ns = (g_pub_tls.writer_body_cpu_e >= g_pub_tls.writer_body_cpu_b)
                         ? (g_pub_tls.writer_body_cpu_e - g_pub_tls.writer_body_cpu_b)
                         : 0;
  } else {
    if (g_pub_tls.has_copy) {
      publish_cpu_ns += g_pub_tls.copy_cpu_ns;
    }
    if (g_pub_tls.has_transmit) {
      publish_cpu_ns += g_pub_tls.transmit_cpu_ns;
    }
  }
  WriteSlowMarker(channel, wid, writer_total_ns, publish_cpu_ns, reason,
                  span_end_ns);

  g_pub_tls = PublishTls{};
  return row_flags;
}

const std::string& ShmWriteTlsPeekWriteId() {
  return g_pub_tls.write_id;
}

}  // namespace detail

uint64_t ShmPerfMonoNowNs() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + ts.tv_nsec;
}

uint64_t ShmPerfThreadCpuNowNs() {
  struct timespec ts;
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + ts.tv_nsec;
}

int ShmPerfCpuId() { return sched_getcpu(); }

void WriteShmTrace(const ShmTraceRow& row) {
  detail::DetailWriteShmTrace(row);
}

void WriteShmTraceDirect(const ShmTraceRow& row) {
  detail::DetailWriteShmTrace(row);
}

void WriteShmTraceTraceFinalizeRow(const std::string& write_id,
                                   const std::string& channel,
                                   uint64_t wall_b,
                                   uint64_t wall_e,
                                   uint64_t cpu_b,
                                   uint64_t cpu_e,
                                   uint32_t flags) {
  ShmTraceRow row;
  row.write_id = write_id;
  row.phase = "trace_finalize";
  row.phase_level = "trace";
  row.channel = channel;
  row.begin_ns = wall_b;
  row.end_ns = wall_e;
  row.wall_ns = wall_e - wall_b;
  row.cpu_ns = cpu_e - cpu_b;
  row.reason.clear();
  row.flags = flags;
  detail::DetailWriteShmTrace(row);
}

void WriteShmContentionTrace(const ShmContentionTraceRow& row) {
  detail::DetailWriteContentionTrace(row);
}

void ShmWriteTlsBeginValuePublish() {
  detail::ShmWriteTlsBeginValuePublish();
}

void ShmWriteTlsEnsurePtrPublish() {
  detail::ShmWriteTlsEnsurePtrPublish();
}

void ShmWriteTlsSetWriterBodyEnd() {
  detail::ShmWriteTlsSetWriterBodyEnd();
}

void ShmWriteTlsSetValueCopy(uint64_t wall_begin_ns, uint64_t wall_end_ns,
                             uint64_t cpu_begin_ns, uint64_t cpu_end_ns,
                             int32_t cpu_id_begin, int32_t cpu_id_end,
                             uint64_t mono_end_ns) {
  detail::ShmWriteTlsSetValueCopy(wall_begin_ns, wall_end_ns, cpu_begin_ns,
                                  cpu_end_ns, cpu_id_begin, cpu_id_end,
                                  mono_end_ns);
}

void ShmWriteTlsSetTransmit(uint64_t wall_begin_ns, uint64_t wall_end_ns,
                            uint64_t cpu_begin_ns, uint64_t cpu_end_ns,
                            int32_t cpu_id_begin, int32_t cpu_id_end,
                            uint64_t mono_end_ns) {
  detail::ShmWriteTlsSetTransmit(wall_begin_ns, wall_end_ns, cpu_begin_ns,
                                 cpu_end_ns, cpu_id_begin, cpu_id_end,
                                 mono_end_ns);
}

void ShmWriteTlsClearShmPhasesOnly() {
  detail::ShmWriteTlsClearShmPhasesOnly();
}

void ShmWriteTlsPushShmPhase(const ShmPerPhaseSample& sample) {
  detail::ShmWriteTlsPushShmPhase(sample);
}

uint32_t ShmWriteTlsFinalizePublish(const std::string& channel, uint64_t channel_id) {
  return detail::ShmWriteTlsFinalizePublish(channel, channel_id);
}

const std::string& ShmWriteTlsPeekWriteId() {
  return detail::ShmWriteTlsPeekWriteId();
}

}  // namespace common
}  // namespace cyber
}  // namespace apollo
