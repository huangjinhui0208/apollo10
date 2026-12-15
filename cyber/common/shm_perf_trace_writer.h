#ifndef CYBER_COMMON_SHM_PERF_TRACE_WRITER_H_
#define CYBER_COMMON_SHM_PERF_TRACE_WRITER_H_

#include <cstdint>
#include <string>

namespace apollo {
namespace cyber {
namespace common {

// Cyber Writer/SHM publish path trace (cyber_shm_write_abnormal_*.csv).
// Default off; independent of modules/common APOLLO_TRACE_* / PerfTraceWriter.
constexpr bool kShmPerfTraceEnabled = false;

// Cyber Writer Accounting Trace V1 row (CSV columns match ShmPerfTraceWriter).
struct ShmTraceRow {
  std::string write_id;
  std::string phase;
  std::string phase_level;  // writer | leaf | trace
  std::string channel;
  uint64_t begin_ns = 0;
  uint64_t end_ns = 0;
  uint64_t wall_ns = 0;
  uint64_t cpu_ns = 0;
  uint64_t msg_size = 0;
  int64_t block_index = -1;
  std::string reason;
  uint32_t flags = 0;
};

struct ShmContentionTraceRow {
  std::string write_id;
  uint64_t mono_ns = 0;
  std::string channel;
  uint64_t channel_id = 0;
  uint64_t block_index = 0;
  int32_t waiter_pid = 0;
  int32_t waiter_tid = 0;
  uint64_t wait_wall_ns = 0;
  uint64_t wait_cpu_ns = 0;
  int32_t observed_lock = 0;
  uint64_t try_count = 0;
  uint64_t fail_read_count = 0;
  uint64_t fail_write_count = 0;
  uint64_t fail_other_count = 0;
  int32_t reader_count = 0;
  int32_t writer_pid = 0;
  int32_t writer_tid = 0;
  std::string reader_holders;
};

struct ShmPerPhaseSample {
  const char* phase = nullptr;
  uint64_t mono_ns_begin = 0;
  uint64_t mono_ns_end = 0;
  uint64_t wall_ns = 0;
  uint64_t cpu_ns = 0;
  int32_t cpu_id_begin = -1;
  int32_t cpu_id_end = -1;
  uint64_t msg_size = 0;
  int64_t block_index = -1;
};

uint64_t ShmPerfMonoNowNs();
uint64_t ShmPerfThreadCpuNowNs();
int ShmPerfCpuId();

void WriteShmTrace(const ShmTraceRow& row);
// Same sink as WriteShmTrace; use after TLS cleared (e.g. trace_finalize).
void WriteShmTraceDirect(const ShmTraceRow& row);
// FinalizePublish wall/cpu only; flags must match the flushed phase rows.
void WriteShmTraceTraceFinalizeRow(const std::string& write_id,
                                   const std::string& channel,
                                   uint64_t wall_b,
                                   uint64_t wall_e,
                                   uint64_t cpu_b,
                                   uint64_t cpu_e,
                                   uint32_t flags);

void WriteShmContentionTrace(const ShmContentionTraceRow& row);

// Thread-local publish context: Writer sets body/copy/transmit; ShmTransmitter pushes SHM phases.
void ShmWriteTlsBeginValuePublish();
void ShmWriteTlsEnsurePtrPublish();
void ShmWriteTlsSetWriterBodyEnd();
void ShmWriteTlsSetValueCopy(uint64_t wall_begin_ns, uint64_t wall_end_ns,
                             uint64_t cpu_begin_ns, uint64_t cpu_end_ns,
                             int32_t cpu_id_begin, int32_t cpu_id_end,
                             uint64_t mono_end_ns);
void ShmWriteTlsSetTransmit(uint64_t wall_begin_ns, uint64_t wall_end_ns,
                            uint64_t cpu_begin_ns, uint64_t cpu_end_ns,
                            int32_t cpu_id_begin, int32_t cpu_id_end,
                            uint64_t mono_end_ns);
void ShmWriteTlsClearShmPhasesOnly();
void ShmWriteTlsPushShmPhase(const ShmPerPhaseSample& sample);
// Returns row flags written by Finalize (threshold/accounting), or 0 if no CSV rows.
uint32_t ShmWriteTlsFinalizePublish(const std::string& channel,
                                   uint64_t channel_id);
const std::string& ShmWriteTlsPeekWriteId();

}  // namespace common
}  // namespace cyber
}  // namespace apollo

#endif  // CYBER_COMMON_SHM_PERF_TRACE_WRITER_H_
